"""Replay decimation: FIR, rate/count, boundaries, and actual protocol payload."""
import tempfile
import threading
import unittest
from pathlib import Path
import numpy as np
from test_signal_protocol import st, dev
from test_stream import StreamPort
from capture import save_samples


class DownsampleTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.path=Path(self.tmp.name)/'capture.g474'

    def source(self,a,rate=450000,mode='analog',**kwargs):
        save_samples(self.path,a,mode,rate,3.3)
        params=dict(start=0,count=0,speed=1,gain=1,offset=0,vref=3.3,downsample=1)
        params.update(kwargs)
        return st.ReplaySource(self.path,**params)

    def test_count_rate_and_speed(self):
        a=np.full(39977,2048,dtype='<u2')
        src=self.source(a,170000000/378,downsample=10)
        self.assertEqual(len(src),3998); self.assertEqual(src.rate,44974)
        self.assertLessEqual(len(src),st.OUT_CAP)
        np.testing.assert_array_equal(src.read(0,len(src)),2048)
        self.assertLess(abs(len(src)/src.rate-len(a)/src.capture.rate),1/src.rate)
        b,r,_=st.replay_samples(self.path,0,0,.5,1,0,3.3,10)
        self.assertEqual(r,22487);np.testing.assert_array_equal(b,2048)

    def test_identity_validation_and_limit(self):
        a=np.arange(4096,dtype='<u2');src=self.source(a,start=3,count=100)
        np.testing.assert_array_equal(src.read(0,100),a[3:103])
        for d in (0,-1,1.5,4097,101):
            with self.assertRaises(ValueError):st.ReplaySource(self.path,3,100,1,1,0,3.3,d)
        src=self.source(a,rate=6000000,downsample=8)
        self.assertEqual(src.rate,750000)
        with self.assertRaises(ValueError):st.ReplaySource(self.path,0,0,1,1,0,3.3,1)

    def test_filter_passband_and_alias_rejection(self):
        fs=100000; t=np.arange(20000)/fs
        for f,expected in [(1000,600),(23000,0)]:
            src=self.source(np.rint(2048+600*np.sin(2*np.pi*f*t)).astype('<u2'),fs,downsample=10)
            x=src.read(0,len(src)).astype(float)[30:-30]
            amplitude=np.std(x)*np.sqrt(2)
            self.assertLess(abs(amplitude-expected),2)

    def test_chunk_boundaries_and_selected_interval(self):
        rng=np.random.default_rng(42);a=rng.integers(0,4096,25019,dtype=np.uint16)
        src=self.source(a,start=113,count=22111,downsample=7)
        raw=a[113:113+22111].astype(float)
        expected=np.clip(np.convolve(np.pad(raw,src.radius,mode='edge'),src.kernel,mode='valid')[::7],0,4095)
        expected=np.rint(expected).astype('<u2')
        actual=src.read(0,len(src));np.testing.assert_array_equal(actual,expected)
        np.testing.assert_array_equal(np.concatenate([src.read(i,min(1024,len(src)-i)) for i in range(0,len(src),1024)]),actual)
        np.testing.assert_array_equal(src.read(207,3),actual[207:210])
        with src.prepared() as p:
            np.testing.assert_array_equal(p.read(0,len(p)),actual)
            np.testing.assert_array_equal(p.read(100,31),actual[100:131])
        cancel=threading.Event();cancel.set()
        with self.assertRaises(InterruptedError):
            with src.prepared(cancel):self.fail('Cancelled preparation must not start')

    def test_digital_and_short_interval(self):
        src=self.source(np.ones(100,dtype=np.uint8),mode='digital',downsample=10)
        np.testing.assert_array_equal(src.read(0,len(src)),4095)
        src=self.source(np.array([300,400,500],dtype='<u2'),downsample=3)
        self.assertEqual(len(src),1);self.assertEqual(src.read(0,1).shape,(1,))

    def test_prepared_stream_payload(self):
        a=(np.arange(45001)%4096).astype('<u2');src=self.source(a,downsample=2)
        expected=src.read(0,len(src));port=StreamPort();d=dev.Device('fake',port)
        try:
            with src.prepared() as prepared:d.stream(prepared,src.rate,False)
            np.testing.assert_array_equal(port.samples,expected)
            self.assertEqual(port.stream_config,(225000,len(src),2))
        finally:d.close()

if __name__=='__main__':unittest.main()
