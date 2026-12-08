"""Stream host/firmware logic, no physical USB or DAC."""
import json
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import threading
import unittest
import numpy as np
from test_signal_protocol import FakePort, ROOT, dev, st, scope

class StreamPort(FakePort):
    """Deterministic fake: frees half a ring on successive credit polls."""
    def __init__(self):
        super().__init__();self.streamed=False;self.count=0;self.flags=0;self.consumed=0
        self.waits=0;self.force_no_credit=True;self.fault_after_start=False;self.stop_after_start=False
        self.cancel=None;self.cancel_at=0;self.acks=0;self.offsets=[];self.stream_config=None
    def write(self,b):
        _,k,seq,arg,n=dev.HEADER.unpack_from(b);p=b[20:]
        if k not in (dev.CMD_RUN,dev.CMD_STOP,dev.STOP_ALL,dev.CONFIG,dev.OUT_DATA,dev.OUT_START,dev.OUT_STOP,dev.STATUS,dev.CREDIT,dev.ABORT):
            return super().write(b)
        with self.lock:
            self.calls.append(k)
            if k==dev.STATUS:
                if self.streamed and self.state==3 and self.count and len(self.samples)==self.count:self.state=4
                self.reply(dev.STATUS_REPLY,seq,self.state|(int(self.running)<<8)|(int(self.streamed and self.state in (1,2,3))<<17)|((4 if self.state==5 else 0)<<24))
            elif k==dev.CMD_RUN:
                if self.streamed and self.state in (1,2,3):self.reply(dev.NACK,seq,3)
                else:self.running=True;self.arg=arg;self.seq=0;self.reply(dev.START,0,arg)
            elif k in (dev.CMD_STOP,dev.STOP_ALL,dev.OUT_STOP,dev.ABORT):
                if k in (dev.STOP_ALL,dev.OUT_STOP,dev.ABORT):self.state=0;self.streamed=False
                self.reply(dev.ACK,seq,0)
                if k in (dev.CMD_STOP,dev.STOP_ALL) and self.running:self.reply(dev.END,self.seq,0);self.running=False
            elif k==dev.CONFIG:
                rate,count,flags=struct.unpack('<III',p)
                if flags&2 and self.running:self.reply(dev.NACK,seq,3)
                else:
                    self.streamed=bool(flags&2);self.count=count;self.flags=flags;self.tid=seq;self.samples=[];self.consumed=0;self.state=1;self.stream_config=(rate,count,flags)
                    self.reply(dev.ACK,seq,st.rate_divider(rate))
            elif k==dev.CREDIT:
                if self.state==3 and self.fault_after_start:self.state=5
                if self.state==3 and self.stop_after_start:self.state=0
                credit=16384-(len(self.samples)-self.consumed) if self.streamed and self.state in (1,2,3) else 0
                if self.state==3 and credit<1024:
                    self.waits+=1
                    if self.waits%2==0:self.consumed+=8192;credit+=8192
                self.reply(dev.ACK,seq,credit|(self.state<<16)|((4 if self.state==5 else 0)<<24))
            elif k==dev.OUT_DATA:
                tid,off,count=struct.unpack_from('<III',p)
                assert tid==self.tid and off==len(self.samples)
                if self.state==3 and self.force_no_credit:self.force_no_credit=False;self.reply(dev.NACK,seq,8)
                else:
                    assert 16384-(len(self.samples)-self.consumed)>=count
                    self.samples.extend(np.frombuffer(scope.decode_for(p[12:]),'<u2')[:count].tolist());self.offsets.append(off);self.acks+=1
                    self.reply(dev.ACK,seq,len(self.samples))
                    if self.cancel and len(self.samples)>=self.cancel_at:self.cancel.set()
            elif k==dev.OUT_START:
                assert len(self.samples)>=16384 or len(self.samples)==self.count
                self.state=3;self.reply(dev.ACK,seq,0)
        return len(b)

class StreamTests(unittest.TestCase):
    def test_long_file_reads(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'a.g474';a=(np.arange(8192)%4096).astype('<u2');
            from capture import save_samples
            save_samples(p,a,'analog',100000,3.3);src=st.ReplaySource(p,17,0,.5,1,0,3.3)
            self.assertEqual(len(src),len(a)-17);self.assertEqual(src.rate,50000)
            np.testing.assert_array_equal(src.read(4000,1024),a[4017:5041]);np.testing.assert_array_equal(src.read(len(src)-5,5),a[-5:])
            with self.assertRaises(ValueError):src.read(len(src)-1,2)
            with self.assertRaises(ValueError):st.replay_samples(p,17,0,.5,1,0,3.3)
            port=StreamPort();d=dev.Device('fake',port)
            try:
                d.stream(src,src.rate,False);self.assertEqual(port.samples,a[17:].tolist())
            finally:d.close()
    def test_finite_stream(self):
        for n in (1,2047,4096,4097,12345,16384,16385,39977):
            with self.subTest(n=n):
                p=StreamPort();d=dev.Device('fake',p);a=(np.arange(n)*13%4096).astype(np.uint16)
                try:
                    div,tid=d.stream(a,1000000,False);self.assertEqual(div,st.rate_divider(1000000));self.assertEqual(p.samples,a.tolist());self.assertEqual(p.state,4)
                    self.assertEqual(p.offsets,list(range(0,n,1024)));self.assertEqual(p.stream_config,(1000000,n,2))
                    if n>16384:self.assertGreater(p.waits,0);self.assertFalse(p.force_no_credit)
                finally:d.close()
    def test_loop_cancel(self):
        for n in (17,5001):
            p=StreamPort();d=dev.Device('fake',p);cancel=threading.Event();p.cancel=cancel;p.cancel_at=24576
            a=(np.arange(n)%4096).astype(np.uint16)
            try:
                with self.assertRaises(InterruptedError):d.stream(a,50000,True,cancel)
                self.assertEqual(p.samples,a[np.arange(len(p.samples))%n].tolist());self.assertEqual(p.stream_config,(50000,0,3));self.assertEqual(p.state,0);self.assertIn(dev.ABORT,p.calls)
            finally:d.close()
    def test_interlock(self):
        p=StreamPort();d=dev.Device('fake',p)
        try:
            d.request(dev.CMD_RUN,28)
            with self.assertRaises(dev.Rejected):d.stream(np.arange(5000)%4096,10000,False)
            with self.assertRaises(dev.Rejected):d.request(dev.CONFIG,payload=struct.pack('<III',10000,5000,2))
            d.request(dev.CMD_STOP);d.receive()
            d.request(dev.CONFIG,payload=struct.pack('<III',10000,5000,2))
            with self.assertRaises(dev.Rejected):d.request(dev.CMD_RUN,28)
            d.request(dev.OUT_STOP);d.request(dev.CMD_RUN,28)
        finally:d.close()
    def test_fault_and_physical_stop(self):
        for flag,exc in [('fault_after_start',RuntimeError),('stop_after_start',InterruptedError)]:
            p=StreamPort();setattr(p,flag,True);d=dev.Device('fake',p)
            try:
                with self.assertRaises(exc) as caught:d.stream(np.arange(24000,dtype=np.uint16)%4096,10000,False)
                if flag=='fault_after_start':self.assertIn('Stream underrun',str(caught.exception))
                self.assertEqual(p.state,5 if flag=='fault_after_start' else 0)
            finally:d.close()
    @unittest.skipUnless(shutil.which('cc'),'Native C compiler unavailable')
    def test_firmware_model(self):
        with tempfile.TemporaryDirectory() as td:
            exe=Path(td)/'model'
            subprocess.run(['cc','-std=c11','-O2','-Wall','-Wextra','-Werror','-I'+str(ROOT/'tests/stubs'),'-I'+str(ROOT/'firmware/Core/Inc'),'-I'+str(ROOT/'firmware/Core/Src'),str(ROOT/'tests/output_stream_model.c'),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__=='__main__':unittest.main()
