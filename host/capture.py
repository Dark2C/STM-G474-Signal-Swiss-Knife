"""G474 v1 single-file signal container. ZIP_STORED enables bounded random reads."""
import json
import math
import os
from pathlib import Path
import shutil
import struct
import tempfile
import zipfile
import numpy as np

ENCODINGS={'analog':('uint16_le','float32_le'), 'digital':('packed_lsb',)}

def metadata(mode,rate,count,vref,**extra):
    return dict(format='G474',version=1,mode=mode,encoding=ENCODINGS[mode][0],
                resolution_bits=12 if mode=='analog' else 1,sample_rate_hz=float(rate),
                sample_count=int(count),vref=float(vref),clean=True,**extra)

def validate(m):
    if m.get('format')!='G474' or type(m.get('version')) is not int or m.get('version')!=1 or m.get('mode') not in ENCODINGS:
        raise ValueError('Expected G474 v1 ZIP capture')
    mode=m['mode']; enc=m.get('encoding'); n=m.get('sample_count')
    if enc not in ENCODINGS[mode] or type(n)!=int or n<0 or m.get('resolution_bits')!=(12 if mode=='analog' else 1):
        raise ValueError('Invalid sample metadata')
    if not math.isfinite(float(m['sample_rate_hz'])) or float(m['sample_rate_hz'])<=0 or not 0<float(m['vref'])<=3.6:
        raise ValueError('Invalid rate or VREF')
    return (n+7)//8 if mode=='digital' else n*(4 if enc=='float32_le' else 2)

def write_archive(path,meta,raw_path=None,data=None,overwrite=True):
    """Publish atomically after close and CRC verification; source retained on failure."""
    path=Path(path); size=validate(meta)
    if (raw_path is None)==(data is None): raise ValueError('Exactly one sample source required')
    if (Path(raw_path).stat().st_size if raw_path is not None else len(data))!=size: raise ValueError('Sample byte count mismatch')
    fd,tmp=tempfile.mkstemp(prefix='.'+path.name+'.',suffix='.tmp',dir=path.parent);os.close(fd)
    try:
        with zipfile.ZipFile(tmp,'w',compression=zipfile.ZIP_STORED,allowZip64=True) as z:
            if raw_path is not None:
                with open(raw_path,'rb') as src,z.open('samples','w',force_zip64=True) as dst: shutil.copyfileobj(src,dst,1024*1024)
            else:z.writestr('samples',data)
            z.writestr('metadata.json',json.dumps(meta,indent=2,allow_nan=False))
        with zipfile.ZipFile(tmp) as z:
            if z.testzip() is not None: raise ValueError('Archive CRC failure')
        if overwrite: os.replace(tmp,path)
        else: os.link(tmp,path);os.unlink(tmp)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def save_samples(path,y,mode,rate,vref,**extra):
    y=np.asarray(y);m=metadata(mode,rate,len(y),vref,**extra)
    if y.ndim!=1 or not np.all(np.isfinite(y)):raise ValueError('Invalid samples')
    if mode=='digital':
        if np.any((y!=0)&(y!=1)):raise ValueError('Invalid logic samples')
        raw=np.packbits(y.astype(np.uint8),bitorder='little').tobytes()
    else:
        if np.any(y<0) or np.any(y>4095):raise ValueError('Invalid ADC samples')
        if y.dtype.kind=='f':m['encoding']='float32_le';raw=y.astype('<f4').tobytes()
        else:raw=y.astype('<u2').tobytes()
    write_archive(path,m,data=raw)

class Capture:
    """Only new format. Stored ZIP member is read directly using its local-header offset.
    CRC is checked by verify() or on write, not on every partial read.
    """
    def __init__(self,path):
        self.path=Path(path)
        with zipfile.ZipFile(self.path) as z:
            if sorted(z.namelist())!=['metadata.json','samples']:raise ValueError('Expected samples and metadata.json')
            info=z.getinfo('samples');mi=z.getinfo('metadata.json')
            if mi.file_size>65536:raise ValueError('Metadata too large')
            self.meta=m=json.loads(z.read(mi));size=validate(m)
            if info.compress_type!=zipfile.ZIP_STORED or info.flag_bits&1 or info.file_size!=size or info.compress_size!=size:raise ValueError('Invalid stored sample member')
            with self.path.open('rb') as f:
                f.seek(info.header_offset);h=f.read(30)
                if len(h)!=30 or h[:4]!=b'PK\x03\x04':raise ValueError('Invalid ZIP local header')
                nl,xl=struct.unpack_from('<HH',h,26)
                if f.read(nl)!=b'samples':raise ValueError('Invalid sample member name')
                self.offset=info.header_offset+30+nl+xl
            if self.offset+size>z.start_dir:raise ValueError('Invalid sample member bounds')
        self.mode=m['mode'];self.encoding=m['encoding'];self.rate=float(m['sample_rate_hz']);self.vref=float(m['vref']);self.count=m['sample_count']
    def verify(self):
        with zipfile.ZipFile(self.path) as z:
            if z.testzip() is not None:raise ValueError('Capture CRC failure')
    def read(self,start,count):
        if not 0<=start<=self.count or not 0<=count<=self.count-start:raise ValueError('Invalid capture interval')
        with self.path.open('rb') as f:
            if self.mode=='digital':
                f.seek(self.offset+start//8);raw=f.read((start%8+count+7)//8)
                a=np.unpackbits(np.frombuffer(raw,np.uint8),bitorder='little')[start%8:start%8+count]
            else:
                dtype='<f4' if self.encoding=='float32_le' else '<u2';n=np.dtype(dtype).itemsize
                f.seek(self.offset+start*n);a=np.frombuffer(f.read(count*n),dtype)
                if not np.all(np.isfinite(a)) or np.any(a<0) or np.any(a>4095):raise ValueError('Invalid ADC samples')
        if len(a)!=count:raise ValueError('Truncated capture')
        return a
