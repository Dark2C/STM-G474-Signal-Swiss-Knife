import sys, tempfile, unittest, zipfile, json
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'host'))
from capture import Capture, save_samples, metadata, write_archive
from signal_tools import ReplaySource

class CaptureTests(unittest.TestCase):
    def test_short_and_non_aligned_analog(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474';a=np.array([0,31,4095,1,7],dtype=np.uint16)
            save_samples(p,a,'analog',12345.6,3.3,source='visible_export',first_sample=13)
            c=Capture(p);c.verify();self.assertEqual(c.meta['version'],1);self.assertEqual(c.count,5);self.assertEqual(c.rate,12345.6)
            np.testing.assert_array_equal(c.read(1,3),a[1:4]);self.assertEqual(c.meta['first_sample'],13)
            with zipfile.ZipFile(p) as z:self.assertEqual(set(z.namelist()),{'samples','metadata.json'})
            self.assertEqual(len(list(Path(td).iterdir())),1)
    def test_digital_tail_and_offset(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474';a=np.arange(19)%3==0
            save_samples(p,a,'digital',10000,3.3);c=Capture(p)
            np.testing.assert_array_equal(c.read(3,13),a[3:16]);np.testing.assert_array_equal(c.read(18,1),a[18:]);self.assertEqual(c.count,19)
            self.assertEqual(len(c.read(19,0)),0)
    def test_average_not_rounded_on_disk(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474';a=np.array([0.5,1024.25,3000.75],dtype=np.float32)
            save_samples(p,a,'analog',1000,3.3,averages=4);c=Capture(p)
            np.testing.assert_array_equal(c.read(0,3),a);self.assertEqual(c.encoding,'float32_le')
            np.testing.assert_array_equal(ReplaySource(p,0,0,1,1,0,3.3).read(0,3),np.rint(a).astype(np.uint16))
    def test_invalid_archive_and_size_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474';p.write_bytes(b'\x00'*32)
            with self.assertRaises(zipfile.BadZipFile):Capture(p)
            with self.assertRaises(ValueError):write_archive(p,metadata('analog',1000,3,3.3),data=b'\x00')
            self.assertEqual(p.stat().st_size,32)
    def test_format_version(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'wrong.g474'
            for version in (0,2,True,'1.0'):
                m=metadata('analog',1000,1,3.3);m['version']=version
                with zipfile.ZipFile(p,'w') as z:
                    z.writestr('metadata.json',json.dumps(m));z.writestr('samples',b'\x00\x00')
                with self.assertRaises(ValueError):Capture(p)
    def test_long_random_reads_and_wrap(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474';a=(np.arange(100003)%4096).astype(np.uint16)
            save_samples(p,a,'analog',10000,3.3);c=Capture(p);r=ReplaySource(p,0,0,1,1,0,3.3)
            for start,n in ((99990,13),(0,1024),(3073,1024),(99900,103),(0,3)):
                np.testing.assert_array_equal(c.read(start,n),a[start:start+n]);np.testing.assert_array_equal(r.read(start,n),a[start:start+n])
    def test_invalid_values(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'x.g474'
            for a,mode in (([4096],'analog'),([float('nan')],'analog'),([2],'digital')):
                with self.assertRaises(ValueError):save_samples(p,a,mode,1000,3.3)
            self.assertFalse(p.exists())
