"""Create a deterministic synthetic G474 v1 archive for DAC testing (10.24 s at 10 kS/s by default)."""
import argparse
import tempfile
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'host'))
from capture import metadata, write_archive

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('path',type=Path);p.add_argument('--blocks',type=int,default=100)
    p.add_argument('--rate',type=int,default=10000,choices=(10000,25000,50000,100000,450000,500000,1000000))
    p.add_argument('--pattern',choices=('tone','random'),default='tone');a=p.parse_args()
    if a.blocks<1:p.error('blocks must be positive')
    if a.path.exists():p.error('refusing to overwrite recording')
    n=a.blocks*1024;rng=np.random.default_rng(474)
    with tempfile.TemporaryDirectory() as td:
        raw=Path(td)/'samples'
        with raw.open('wb') as f:
            for i in range(a.blocks):
                k=np.arange(1024)+i*1024
                y=np.rint(2048+1100*np.sin(2*np.pi*137*k/a.rate)+350*np.sin(2*np.pi*19*k/a.rate)) if a.pattern=='tone' else rng.integers(256,3840,1024)
                f.write(y.astype('<u2').tobytes())
        write_archive(a.path,metadata('analog',a.rate,n,3.3,source='synthetic_fixture'),raw_path=raw,overwrite=False)
    print(f'{a.path}: synthetic {n} samples, {n/a.rate:g} s at {a.rate} S/s')
if __name__=='__main__':main()
