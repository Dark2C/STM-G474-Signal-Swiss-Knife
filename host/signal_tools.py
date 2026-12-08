"""Pure signal processing for STM-G474 Signal Swiss Knife: wire-compatible codec, waveforms and FFT."""
import math
import struct
import tempfile
from contextlib import contextmanager
import numpy as np
from capture import Capture

CLOCK = 170_000_000
OUT_CAP = 4096
OUT_MAX_RATE = 1_000_000
BLOCK_SAMPLES = 1024
MAX_DOWNSAMPLE = 4096
WINDOWS = ('Rectangular', 'Hann', 'Hamming', 'Blackman', 'Flat Top')
FFT_SIZES = (1024, 2048, 4096, 8192, 16384, 32768)


def encode_for(samples):
    """Canonical V1 FOR/Delta encoding; pad a short final block with its last value."""
    a = np.asarray(samples)
    if a.ndim != 1 or not 1 <= a.size <= 1024 or a.dtype.kind not in 'ui' or np.any(a < 0) or np.any(a > 4095):
        raise ValueError('Expected 1..1024 integer DAC12 samples')
    a = np.pad(a.astype(np.int32), (0, 1024-a.size), mode='edge')
    out = bytearray()
    for group in a.reshape(16, 64):
        v = group.tolist(); lo = min(v); width = (max(v)-lo).bit_length()
        base = lo; tag = width; codes = [x-lo for x in v]
        if width >= 2:
            delta = [2*d if d >= 0 else -2*d-1 for d in (v[i]-v[i-1] for i in range(1,64))]
            dw = max(delta).bit_length()
            if 0 < dw < width:
                width = dw; tag = 128|dw; base = v[0]; codes = delta
        out.extend(struct.pack('<HB', base, tag))
        out.extend(sum(x << (i*width) for i,x in enumerate(codes)).to_bytes(8*width,'little'))
    return bytes(out)


def rate_divider(rate):
    if not isinstance(rate, (int, np.integer)) or not 1 <= rate <= OUT_MAX_RATE:
        raise ValueError(f'Output sample rate must be integer 1..{OUT_MAX_RATE} S/s')
    d=(CLOCK+rate//2)//rate; p=(d+65535)//65536; a=(d+p//2)//p
    return p*a


def quantize(volts, vref):
    a=np.asarray(volts, dtype=float)
    if not math.isfinite(vref) or not 0 < vref <= 3.6 or not np.all(np.isfinite(a)) or np.any(a < -1e-10) or np.any(a > vref+1e-10):
        raise ValueError('Output voltage must lie within 0..VREF; no automatic clipping')
    return np.rint(np.clip(a/vref,0,1)*4095).astype('<u2')


def waveform(shape, frequency, vpp, offset, duty, n, vref):
    if not all(math.isfinite(x) for x in (frequency,vpp,offset,duty)) or frequency <= 0 or vpp < 0 or not 0 < duty < 100:
        raise ValueError('Invalid waveform parameters')
    if not 2 <= n <= OUT_CAP or offset-vpp/2 < -1e-10 or offset+vpp/2 > vref+1e-10:
        raise ValueError('Check sample count and amplitude/offset against VREF')
    rate=round(n*frequency); rate_divider(rate)
    p=np.arange(n)/n
    if shape=='Sine': y=np.sin(2*np.pi*p)
    elif shape=='Triangle': y=1-4*np.abs(p-.5)
    elif shape=='Sawtooth': y=2*p-1
    elif shape=='Rectangle':
        high=round(n*duty/100)
        if not 1<=high<n: raise ValueError('Duty cycle cannot be represented with this sample count')
        y=np.where(np.arange(n)<high,1.,-1.)
    else: raise ValueError('Unknown waveform')
    return quantize(offset+vpp/2*y,vref),rate


class ReplaySource:
    """Validated interval; optional zero-phase FIR decimation with bounded reads.

    All public read offsets/counts are in *output* samples. The selected interval
    and factor are fixed before playback, so block boundaries and loops are stable.
    """
    def __init__(self,path,start,count,speed,gain,offset,vref,downsample=1):
        self.capture=Capture(path); meta=self.capture.meta; total=self.capture.count
        self.mode=self.capture.mode
        if count==0: count=total-start
        if not 0<=start<total or not 1<=count<=total-start:
            raise ValueError('Invalid recording interval (0 count = to end)')
        if not all(math.isfinite(x) for x in (speed,gain,offset,vref)) or speed<=0 or not 0<vref<=3.6: raise ValueError('Invalid replay scaling')
        if not isinstance(downsample,(int,np.integer)) or not 1<=downsample<=min(MAX_DOWNSAMPLE,count):
            raise ValueError(f'Downsample factor must be integer 1..{min(MAX_DOWNSAMPLE,count)}')
        self.factor=int(downsample); self.input_count=count
        self.rate=round(self.capture.rate*speed/self.factor); rate_divider(self.rate)
        self.recorded_vref=float(meta['vref'])
        if not 0<self.recorded_vref<=3.6: raise ValueError('Invalid recorded VREF')
        self.start=start; self.count=(count+self.factor-1)//self.factor
        self.gain=gain; self.offset=offset; self.vref=vref
        self.clean=bool(meta.get('clean'))
        if self.factor>1:
            # Kaiser-windowed low-pass, cutoff 80% of the new Nyquist frequency.
            # Symmetric centered FIR, with constant extension at selected edges.
            self.radius=16*self.factor
            k=np.arange(-self.radius,self.radius+1,dtype=float)
            h=np.sinc(.8*k/self.factor)*np.kaiser(len(k),8.6)
            self.kernel=h/h.sum()

    def __len__(self): return self.count

    def _filtered(self,index,count):
        d=self.factor; r=self.radius
        first=index*d-r; last=(index+count-1)*d+r+1
        lo=max(0,first); hi=min(self.input_count,last)
        raw=self.capture.read(self.start+lo,hi-lo).astype(float)
        raw=np.pad(raw,(lo-first,last-hi),mode='edge')
        windows=np.lib.stride_tricks.sliding_window_view(raw,len(self.kernel))[::d]
        # Do not materialize the window matrix (which can be very large).
        values=np.einsum('ij,j->i',windows,self.kernel,optimize=False)
        # Limit only FIR ringing outside the recorded ADC rails. Gain and offset
        # are still validated by quantize(), as in unfiltered playback.
        return np.clip(values,0,4095 if self.mode=='analog' else 1)

    def read(self,index,count):
        if not 0<=index<self.count or not 1<=count<=self.count-index: raise ValueError('Invalid replay read')
        if self.factor==1:
            a=self.capture.read(self.start+index,count)
        else:
            # Bound raw input and intermediate RAM even for very large factors.
            batch=max(1,262144//self.factor)
            a=np.empty(count,dtype=float)
            for i in range(0,count,batch):
                n=min(batch,count-i); a[i:i+n]=self._filtered(index+i,n)
        volts=a.astype(float)*self.recorded_vref/(4095 if self.mode=='analog' else 1)
        return quantize(volts*self.gain+self.offset,self.vref)

    @contextmanager
    def prepared(self,cancel=None,progress=None):
        """For filtered streaming, finish FIR work before starting the DAC.

        Temporary disk storage is bounded in RAM, supports looping, and is
        removed on normal completion, cancellation or error.
        """
        if self.factor==1:
            yield self
            return
        with tempfile.TemporaryFile() as f:
            for pos in range(0,len(self),4096):
                if cancel is not None and cancel.is_set():raise InterruptedError('Output stopped')
                n=min(4096,len(self)-pos)
                f.write(self.read(pos,n).tobytes())
                if progress:progress(f'Preparing downsample · {pos+n:,} / {len(self):,} samples')
            if cancel is not None and cancel.is_set():raise InterruptedError('Output stopped')
            f.flush()
            yield _PreparedReplay(f,len(self))


class _PreparedReplay:
    def __init__(self,file,count): self.file=file; self.count=count
    def __len__(self): return self.count
    def read(self,index,count):
        if not 0<=index<self.count or not 1<=count<=self.count-index:raise ValueError('Invalid replay read')
        self.file.seek(index*2); raw=self.file.read(count*2)
        if len(raw)!=count*2:raise ValueError('Truncated prepared replay')
        return np.frombuffer(raw,'<u2')


def replay_samples(path,start,count,speed,gain,offset,vref,downsample=1):
    source=ReplaySource(path,start,count,speed,gain,offset,vref,downsample)
    if len(source)>OUT_CAP: raise ValueError('Recording exceeds resident output capacity')
    return source.read(0,len(source)),source.rate,source.clean


def spectrum(codes, fs, vref=3.3, window='Hann', remove_dc=True):
    """One-sided coherent-gain-normalized amplitude (V peak), unpadded actual N."""
    x=np.asarray(codes,dtype=float)*vref/4095
    n=len(x)
    if n<4 or not math.isfinite(fs) or fs<=0 or not np.all(np.isfinite(x)): raise ValueError('Invalid FFT input')
    if remove_dc: x=x-x.mean()
    if window=='Rectangular': w=np.ones(n)
    elif window=='Hann': w=np.hanning(n)
    elif window=='Hamming': w=np.hamming(n)
    elif window=='Blackman': w=np.blackman(n)
    elif window=='Flat Top':
        p=2*np.pi*np.arange(n)/(n-1)
        w=.21557895-.41663158*np.cos(p)+.277263158*np.cos(2*p)-.083578947*np.cos(3*p)+.006947368*np.cos(4*p)
    else: raise ValueError('Unknown window')
    a=np.abs(np.fft.rfft(x*w))/w.sum()
    if n%2==0: a[1:-1]*=2
    else: a[1:]*=2
    return np.fft.rfftfreq(n,1/fs),a


def scale_amplitude(a,n,scale,vref):
    a=np.asarray(a,dtype=float).copy()
    if scale=='Vpk': return a
    if scale=='dBFS': return 20*np.log10(np.maximum(a/(vref/2),1e-15))
    a[1:-1 if n%2==0 else None]/=np.sqrt(2)
    if scale=='Vrms': return a
    if scale=='dBV': return 20*np.log10(np.maximum(a,1e-15))
    raise ValueError('Unknown amplitude scale')
