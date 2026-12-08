"""Hardware-free tests. Run python -m unittest discover -s tests -v."""
import ctypes as C
import json
from pathlib import Path
import queue
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'host'))
import g474_scope as scope
import signal_tools as st
import device as dev

class SignalTests(unittest.TestCase):
    def test_waveforms(self):
        for name in ('Sine','Triangle','Sawtooth','Rectangle'):
            a,r=st.waveform(name,100,2,1.65,25,256,3.3)
            self.assertEqual(len(a),256);self.assertEqual(r,25600)
            self.assertTrue(np.all(a<=4095)); self.assertGreater(a.min(),0)
        self.assertEqual(np.count_nonzero(a>2048),64)
        for args in [('Sine',100,4,1.65,50,256,3.3),('Sine',4000,2,1.65,50,256,3.3)]:
            with self.assertRaises(ValueError):st.waveform(*args)
    def test_rate(self):
        for r in (1,2,10,100,1000,100000,449735,500000,1000000):self.assertLess(abs(st.CLOCK/st.rate_divider(r)/r-1),.001)
        with self.assertRaises(ValueError):st.rate_divider(1000001)
        self.assertEqual(st.rate_divider(1000000),170)
        a,r=st.waveform('Sine',3906.25,2,1.65,50,256,3.3)
        self.assertEqual(r,1000000)
    def test_fft_amplitude(self):
        n=8192;fs=8192; t=np.arange(n)/fs
        a=st.quantize(1.65+.8*np.sin(2*np.pi*123*t),3.3)
        for w in st.WINDOWS:
            f,v=st.spectrum(a,fs,3.3,w)
            self.assertEqual(f[np.argmax(v)],123); self.assertAlmostEqual(v[123],.8,places=3)
            self.assertAlmostEqual(st.scale_amplitude(v,n,'Vrms',3.3)[123],.8/np.sqrt(2),places=3)
        _,v=st.spectrum(a,fs,3.3,'Rectangular',False);self.assertAlmostEqual(v[0],1.65,places=3)
    def test_nyquist(self):
        a=st.quantize(1.65+.5*(-1.)**np.arange(1024),3.3)
        _,v=st.spectrum(a,1024,3.3,'Rectangular');self.assertAlmostEqual(v[-1],.5,places=3)
        self.assertAlmostEqual(st.scale_amplitude(v,1024,'Vrms',3.3)[-1],.5,places=3)
    def test_replay_interval(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'a.g474';a=np.arange(1024,dtype='<u2');
            from capture import save_samples
            save_samples(p,a,'analog',100000,3.3);x,r,clean=st.replay_samples(p,123,17,.5,1,0,3.3)
            np.testing.assert_array_equal(x,a[123:140]);self.assertEqual(r,50000);self.assertTrue(clean)
            bits=np.unpackbits(np.array([0b10100110]*2048,dtype=np.uint8),bitorder='little')
            save_samples(p,bits,'digital',100000,3.3);x,r,_=st.replay_samples(p,3,11,.5,1,0,3.3)
            bits=bits[3:14]
            np.testing.assert_array_equal(x,bits.astype(np.uint16)*4095)

@unittest.skipUnless(shutil.which('cc'),'Native C compiler unavailable')
class CodecTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory(); p=Path(cls.tmp.name); src=p/'codec.c'; lib=p/'codec.so'
        src.write_text('#include "adc_for.h"\nsize_t enc(uint8_t*d,size_t n,const uint8_t*s){return adc_for_encode(d,n,s);}\nint dec(uint16_t*d,const uint8_t*s,size_t n){return adc_for_decode(d,s,n);}\n')
        subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-shared','-fPIC','-O2','-I'+str(ROOT/'firmware/Core/Inc'),str(src),'-o',str(lib)],check=True)
        cls.c=C.CDLL(str(lib)); cls.c.enc.argtypes=[C.c_void_p,C.c_size_t,C.c_void_p];cls.c.enc.restype=C.c_size_t;cls.c.dec.argtypes=[C.c_void_p,C.c_void_p,C.c_size_t];cls.c.dec.restype=C.c_int
    @classmethod
    def tearDownClass(cls):cls.tmp.cleanup()
    def compare(self,a):
        a=np.asarray(a,dtype='<u2'); padded=np.pad(a,(0,1024-len(a)),mode='edge'); p=st.encode_for(a)
        out=C.create_string_buffer(1584);n=self.c.enc(out,len(out),padded.tobytes());self.assertEqual(p,out.raw[:n]);self.assertEqual(scope.decode_for(p),padded.tobytes())
        result=(C.c_uint16*1024)();self.assertEqual(self.c.dec(result,p,len(p)),1);np.testing.assert_array_equal(np.ctypeslib.as_array(result),padded)
    def test_patterns_and_random(self):
        rng=np.random.default_rng(474)
        for a in (np.zeros(1024),np.full(1024,4095),np.arange(1024),np.arange(1024)[::-1],np.tile([0,4095],512),np.rint(2048+1800*np.sin(np.arange(1024)/20)),[1],[2,4]): self.compare(a)
        for _ in range(100):
            n=int(rng.integers(1,1025));base=int(rng.integers(0,2000));hi=int(rng.integers(base+1,4096)); self.compare(rng.integers(base,hi,n))
    def test_malformed_parity(self):
        rng=random.Random(474);p=st.encode_for(np.arange(1024,dtype=np.uint16));result=(C.c_uint16*1024)()
        for _ in range(500):
            q=bytearray(p);i=rng.randrange(len(q));q[i]^=1<<rng.randrange(8);q=bytes(q)
            try:scope.decode_for(q);valid=True
            except ValueError:valid=False
            self.assertEqual(bool(self.c.dec(result,q,len(q))),valid)
        for q in (p[:-1],p+b'\x00',b'',struct.pack('<HB',4096,0)*16):self.assertFalse(self.c.dec(result,q,len(q)))

class FakePort:
    """Fragments device->host frames; captures host output uploads and interleaves RX."""
    def __init__(self):self.buf=bytearray();self.lock=threading.Lock();self.closed=False;self.calls=[];self.samples=[];self.running=False;self.seq=0;self.arg=0;self.state=0
    @property
    def in_waiting(self):return min(23,len(self.buf))
    def read(self,n):
        with self.lock:
            b=bytes(self.buf[:n]);del self.buf[:n]
        if not b:time.sleep(.001)
        return b
    def reply(self,k,seq,arg,p=b''):
        self.buf.extend(dev.HEADER.pack(b'G4S1',k,seq,arg,len(p))+p)
    def write(self,b):
        magic,k,seq,arg,n=dev.HEADER.unpack_from(b);p=b[20:];assert magic==b'G4S1' and n==len(p)
        with self.lock:
            self.calls.append(k)
            if k==dev.CMD_INFO:self.reply(dev.INFO,seq,4096|(16384<<16))
            elif k==dev.CMD_RUN:self.running=True;self.arg=arg;self.seq=0;self.reply(dev.START,0,arg)
            elif k==dev.CMD_STOP or k==dev.STOP_ALL:
                self.reply(dev.ACK,seq,0)
                if self.running:self.reply(dev.END,self.seq,0);self.running=False
                if k==dev.STOP_ALL:self.state=0
            elif k==dev.CONFIG:
                rate,count,flags=struct.unpack('<III',p);self.tid=seq;self.samples=[];self.state=1;self.reply(dev.ACK,seq,st.rate_divider(rate))
            elif k==dev.OUT_DATA:
                tid,off,count=struct.unpack_from('<III',p);assert tid==self.tid and off==len(self.samples)
                self.samples.extend(np.frombuffer(scope.decode_for(p[12:]),'<u2')[:count].tolist());self.reply(dev.ACK,seq,len(self.samples))
                if self.running:self.reply(dev.DATA,self.seq,self.arg,b'\x55'*2048);self.seq+=1
            elif k==dev.OUT_START:self.state=3;self.reply(dev.ACK,seq,0)
            elif k==dev.OUT_STOP:self.state=2;self.reply(dev.ACK,seq,0)
            elif k==dev.OUT_RATE:self.reply(dev.ACK,seq,st.rate_divider(arg))
            elif k==dev.STATUS:self.reply(dev.STATUS_REPLY,seq,self.state)
            else:self.reply(dev.NACK,seq,2)
        return len(b)
    def close(self):self.closed=True

class ProtocolTests(unittest.TestCase):
    def test_demux_and_upload(self):
        p=FakePort();d=dev.Device('fake',p)
        try:
            self.assertEqual(d.request(dev.CMD_RUN,28)[:3],(dev.START,0,28))
            a=np.arange(1100,dtype=np.uint16);div,tid=d.upload(a,25600,True)
            self.assertEqual(div,st.rate_divider(25600));self.assertEqual(p.samples,a.tolist());self.assertEqual(p.calls.count(dev.OUT_DATA),2)
            self.assertEqual(d.receive()[:3],(dev.DATA,0,28));self.assertEqual(d.receive()[:3],(dev.DATA,1,28))
            d.request(dev.OUT_STOP);self.assertEqual(d.request(dev.OUT_RATE,12345)[2],st.rate_divider(12345));d.request(dev.OUT_START,tid);self.assertEqual(p.calls.count(dev.OUT_DATA),2);self.assertTrue(p.running);d.request(dev.CMD_STOP);self.assertEqual(d.receive()[:3],(dev.END,2,0));self.assertFalse(p.running)
            with self.assertRaises(dev.Rejected):d.request(999)
            self.assertFalse(d.dead.is_set())
        finally:d.close()

if __name__=='__main__':unittest.main()
