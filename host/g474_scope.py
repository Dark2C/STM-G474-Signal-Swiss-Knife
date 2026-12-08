#!/usr/bin/env python3
"""STM-G474 Signal Swiss Knife 1.0 — standalone desktop frontend.

Python 3.10+; pip install numpy pyserial. On Debian/Ubuntu: python3-tk.
Run: python g474_scope.py [--port /dev/ttyACM1] [--self-test]
G4S1 firmware required for live USB; recordings use G474 v1 ZIP. A5 input, A2 DAC output.
Recording is lossless: digital packed LSB first, ADC12 uint16 little endian.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime as dt
import tempfile
import math
import queue
import struct
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
import device as dev
from capture import Capture, metadata, write_archive, save_samples
from signal_tools import (waveform, ReplaySource, spectrum, scale_amplitude, WINDOWS, FFT_SIZES, OUT_CAP, rate_divider)

APP_NAME = "STM-G474 Signal Swiss Knife"
VERSION = "1.0"

CLOCK = 170_000_000
BLOCK = 2048
HEADER = struct.Struct('<4sIIII')
START, DATA, END, REJECT, INFO, DATA_RLE, DATA_FOR = range(1, 8)
ANALOG_FLAG = 1 << 31
FOR_MIN, FOR_CAP, RLE_CAP = 48, 1584, 1536
REASONS = {0:'Normal stop', 1:'DMA transfer error', 2:'Raw DMA overrun',
           3:'USB queue overrun', 4:'DMA progress timeout', 5:'Command overflow',
           6:'USB error or suspend', 7:'Reserved END code', 8:'ADC overrun',
           9:'ADC start failure', 10:'ADC format error'}
MAX_WINDOW = 2_000_000
FPS = 25


def divider(rate, mode):
    minimum = 85 if mode == 'analog' else 10
    if not math.isfinite(rate) or not 10_000 <= rate <= CLOCK/minimum:
        raise ValueError(f'{mode}: rate must be 10 kS/s to {CLOCK/minimum/1e6:g} MS/s')
    return max(minimum, min(17000, int(CLOCK/rate + .5)))


def decode_rle(payload):
    if not 3 <= len(payload) <= RLE_CAP or len(payload) % 3:
        raise ValueError('Invalid RLE length')
    result = bytearray()
    for i in range(0, len(payload), 3):
        n = payload[i] | payload[i+1] << 8
        if n == 0 or len(result)+n > BLOCK:
            raise ValueError('Invalid RLE count')
        result.extend(payload[i+2:i+3]*n)
    if len(result) != BLOCK:
        raise ValueError('Incomplete RLE block')
    return bytes(result)


def decode_for(payload):
    """Strict FOR/Delta decoder; 16 groups of 64, padded to width*8 bytes."""
    if not FOR_MIN <= len(payload) <= FOR_CAP or (len(payload)-FOR_MIN)%8:
        raise ValueError('Invalid FOR length')
    out = bytearray(); pos = 0
    for _ in range(16):
        if pos+3 > len(payload):
            raise ValueError('Truncated FOR header')
        base, tag = struct.unpack_from('<HB', payload, pos); pos += 3
        delta, width = bool(tag & 128), tag & 127
        if base > 4095 or width > 12 or pos+width*8 > len(payload) or (delta and not 1 <= width < 12):
            raise ValueError('Invalid FOR group')
        if not width:
            out.extend(struct.pack('<H', base)*64); continue
        acc = int.from_bytes(payload[pos:pos+width*8], 'little'); pos += width*8
        mask = (1 << width)-1
        if delta:
            v = [base]; largest = 0
            for _ in range(63):
                z = acc & mask; acc >>= width; largest |= z
                value = v[-1] + ((z >> 1) ^ -(z & 1))
                if not 0 <= value <= 4095:
                    raise ValueError('Delta sample out of range')
                v.append(value)
            if acc or largest.bit_length()!=width or (max(v)-min(v)).bit_length()<=width:
                raise ValueError('Invalid Delta offsets/padding')
        else:
            v = []
            for _ in range(64):
                v.append(base+(acc & mask)); acc >>= width
            if max(v)>4095 or min(v)!=base or (max(v)-base).bit_length()!=width:
                raise ValueError('Invalid FOR offsets')
        out.extend(struct.pack('<64H', *v))
    if pos != len(payload):
        raise ValueError('Trailing FOR data')
    return bytes(out)


def unpack_samples(raw, mode):
    if mode == 'digital':
        return np.unpackbits(np.frombuffer(raw, dtype=np.uint8), bitorder='little')
    return np.frombuffer(raw, dtype='<u2')


@dataclasses.dataclass(frozen=True)
class Settings:
    span: float = .002            # total horizontal span, 10 divisions
    trigger: str = 'Auto'         # Auto, Normal, Single, Free
    slope: str = 'Rising'
    level: float = 1.65           # volts at physical ADC input
    vref: float = 3.3
    pre: float = .30
    average: int = 1
    holdoff: float = 0.0


@dataclasses.dataclass(frozen=True)
class Trace:
    y: np.ndarray                 # independent immutable copy, ADC codes or logic bits
    rate: float
    mode: str
    anchor: int                   # t=0 sample index within trace
    triggered: bool
    averages: int
    span_limited: bool
    first: int                    # absolute index of first sample (latest sweep if averaged)
    settings: Settings


class Ring:
    def __init__(self, capacity, dtype):
        self.a = np.empty(capacity, dtype=dtype); self.total = 0

    def append(self, a):
        n = len(a); cap = len(self.a)
        if n > cap:
            self.total += n-cap; a = a[-cap:]; n = cap
        p = self.total%cap; k = min(n, cap-p)
        self.a[p:p+k] = a[:k]; self.a[:n-k] = a[k:]; self.total += n

    def read(self, start, end):
        cap = len(self.a)
        if not max(0,self.total-cap) <= start <= end <= self.total:
            raise ValueError('Requested samples outside ring')
        n = end-start; p = start%cap; k = min(n,cap-p)
        out = np.empty(n, dtype=self.a.dtype)
        out[:k] = self.a[p:p+k]; out[k:] = self.a[:n-k]
        return out


def crossings(a, previous, level, slope):
    high = a >= level
    if slope == 'Rising':
        idx = np.flatnonzero(~high[:-1] & high[1:])+1
        first = previous is not None and previous < level <= a[0]
    else:
        idx = np.flatnonzero(high[:-1] & ~high[1:])+1
        first = previous is not None and previous >= level > a[0]
    return np.r_[0,idx] if first else idx


class ScopeEngine:
    """Every incoming block is scanned when armed; GUI rendering never drives trigger.

    Continuous sweeps are deliberately limited to FPS to bound display/average work.
    Single captures the first eligible crossing, including across block boundaries.
    """
    def __init__(self, mode, rate, publish, now=time.monotonic):
        self.mode, self.rate, self.publish, self.now = mode, rate, publish, now
        self.ring = Ring(MAX_WINDOW+32768, np.uint16 if mode=='analog' else np.uint8)
        self.config = None; self.prev = None; self.pending = None
        self.sum = None; self.avg_n = 0; self.frozen = False
        self.last_publish = -math.inf; self.last_edge = -math.inf
        self.wait_since = now(); self.trace = None; self.waiting = True

    def reset_settings(self, cfg):
        self.config = cfg; self.pending = None; self.sum = None; self.avg_n = 0
        self.frozen = False; self.last_edge = -math.inf; self.last_publish = -math.inf
        self.wait_since = self.now(); self.waiting = True; self.trace = None
        self.publish(None)

    def emit(self, start, n, pre, trig, cfg, limited):
        y = self.ring.read(start, start+n)
        count = 1
        if trig and self.mode=='analog' and cfg.trigger!='Single' and cfg.average>1:
            # Non-overlapping batches of distinct triggered sweeps; show running mean
            # within the batch, then start a fresh batch after N sweeps.
            if self.sum is None or self.avg_n >= cfg.average:
                self.sum = y.astype(np.float64); self.avg_n = 1
            else:
                self.sum += y; self.avg_n += 1
            count = self.avg_n; y = (self.sum/count).astype(np.float32)
        elif not trig:
            self.sum = None; self.avg_n = 0
        y.setflags(write=False)
        self.trace = Trace(y,self.rate,self.mode,pre,trig,count,limited,start,cfg)
        self.publish(self.trace); self.last_publish = self.now(); self.waiting = not trig
        if trig: self.wait_since = self.last_publish

    def feed(self, a, cfg):
        if self.config != cfg: self.reset_settings(cfg)
        begin = self.ring.total; previous = self.prev
        self.ring.append(a); end = self.ring.total; self.prev = int(a[-1])
        if self.frozen: return True
        wanted = max(2, round(self.rate*cfg.span)+1)
        n = min(MAX_WINDOW,wanted); pre = min(n-1,max(0,round((n-1)*cfg.pre)))
        limited = wanted>MAX_WINDOW; now = self.now()
        if cfg.trigger != 'Free':
            if self.pending is None and (cfg.trigger=='Single' or now-self.last_publish>=1/FPS or self.waiting):
                level = cfg.level/cfg.vref*4095 if self.mode=='analog' else .5
                edges = crossings(a,previous,level,cfg.slope)+begin
                threshold = max(pre, end-len(self.ring.a)+pre,
                                self.last_edge+max(n, round(cfg.holdoff*self.rate)))
                edges = edges[edges>=threshold]
                if edges.size:
                    self.pending = int(edges[0]); self.last_edge = self.pending
            if self.pending is not None and end>=self.pending-pre+n:
                self.emit(self.pending-pre,n,pre,True,cfg,limited); self.pending = None
                if cfg.trigger=='Single': self.frozen=True; return True
        fallback = cfg.trigger=='Free' or (cfg.trigger=='Auto' and now-self.wait_since>=.35)
        if fallback and self.pending is None and now-self.last_publish>=1/FPS and end>=n:
            self.emit(end-n,n,pre,False,cfg,limited)
        if cfg.trigger in ('Normal','Auto') and now-self.wait_since>=.35:
            self.waiting = True
        return False


class Shared:
    def __init__(self):
        self.lock = threading.Lock(); self.cfg = Settings(); self.trace = None
        self.state = 'READY'; self.detail = 'Connect Nucleo and press RUN'; self.mode = None
        self.rate = 0.; self.samples = 0; self.wire = 0; self.started = 0.; self.elapsed = 0.
        self.waiting = True; self.rec_request = None; self.rec_state = 'OFF'; self.rec_detail = ''
        self.generation = 0
        self.fft_data = None; self.fft_enabled = False

    def update(self, **kw):
        with self.lock:
            for k,v in kw.items(): setattr(self,k,v)

    def get(self):
        with self.lock:
            return {k:v for k,v in vars(self).items() if k!='lock'}

    def publish(self, trace): self.update(trace=trace)

    def record_request(self, path):
        self.update(rec_request=path, rec_state='ARMED' if path else 'FINISHING', rec_detail='')


class Recorder:
    """Bounded disk queue. If storage cannot keep up, retain a marked prefix.
    The USB reader never waits for disk writes. Finalizes a single stored ZIP archive.
    """
    def __init__(self, path, mode, d, vref, first, notify):
        self.path = Path(path); self.notify = notify
        self.q = queue.Queue(maxsize=4096); self.done = threading.Event(); self.closed = threading.Event()
        self.reason = 'Recording interrupted'; self.clean = False; self.error = None
        self.meta=metadata(mode,CLOCK/d,0,vref,source='recording',clock_hz=CLOCK,divider=d,first_sample=first,created_utc=dt.datetime.now(dt.timezone.utc).isoformat())
        self.factor=.5 if mode=='analog' else 8
        if self.path.exists():raise FileExistsError(self.path)
        self.file=tempfile.NamedTemporaryFile(mode='w+b',prefix=self.path.name+'.',suffix='.partial',dir=self.path.parent,delete=False,buffering=0)
        self.raw_path=Path(self.file.name)
        self.thread = threading.Thread(target=self.write, name='record-writer', daemon=True)
        self.thread.start()

    def offer(self, raw):
        if self.done.is_set() or self.closed.is_set(): return False
        try: self.q.put_nowait(raw); return True
        except queue.Full:
            self.finish(False,'Disk queue overrun: recording prefix only'); return False

    def finish(self, clean, reason):
        if not self.done.is_set():
            self.clean,self.reason = clean,reason; self.done.set()

    def write(self):
        size = 0
        try:
            while not self.done.is_set() or not self.q.empty():
                try: raw = self.q.get(timeout=.1)
                except queue.Empty: continue
                if self.file.write(raw)!=len(raw): raise OSError('Short disk write')
                size += len(raw)
            self.file.flush()
        except Exception as e:
            self.error = str(e); self.clean=False; self.reason='Disk error: '+str(e); self.done.set()
        finally:
            try:
                self.file.truncate(size); self.file.close()
            except Exception as e:
                self.clean=False; self.reason='Disk finalization error: '+str(e)
            self.meta.update(sample_count=int(size*self.factor),clean=self.clean,reason=self.reason)
            try:
                write_archive(self.path,self.meta,raw_path=self.raw_path,overwrite=False)
                self.raw_path.unlink()
            except Exception as e:
                self.clean=False; self.reason=f'Archive finalization error: {e}; raw retained at {self.raw_path}'
            self.notify(rec_state='OFF' if self.clean else 'ERROR',rec_detail=self.reason+' • '+self.path.name,rec_request=None)
            self.closed.set()


class Acquisition:
    def __init__(self, shared, port, digital_rate, analog_rate, stop, device_get=None, input_mode="analog"):
        self.s = shared; self.port = port; self.rates = {'digital':digital_rate,'analog':analog_rate}
        self.stop = stop
        self.rec = None; self.mode = None; self.d = None; self.engine = None
        self.count = self.wire = 0; self.started = 0.; self.single = False
        self.device_get=device_get; self.input_mode=input_mode; self.fft_last=0.

    def begin(self, mode, d):
        self.mode,self.d = mode,d; self.started=time.monotonic()
        self.engine = ScopeEngine(mode,CLOCK/d,self.s.publish)
        self.s.update(state='RUNNING',detail='Acquiring',mode=mode,rate=CLOCK/d,samples=0,wire=0,
                      started=self.started,elapsed=0.,trace=None,waiting=True,fft_data=None)

    def handle(self, raw, wire):
        if self.rec and self.rec.closed.is_set(): self.rec=None
        state = self.s.get(); cfg = state['cfg']; req = state['rec_request']
        if not self.rec and not req and state['rec_state']=='FINISHING':
            self.s.update(rec_state='OFF',rec_detail='Recording cancelled')
        if self.rec and not req and not self.rec.done.is_set(): self.rec.finish(True,'Recording stopped by user')
        if self.rec is None and req:
            try:
                self.rec = Recorder(req,self.mode,self.d,cfg.vref,self.count,self.s.update)
                self.s.update(rec_state='RECORDING',rec_detail=Path(req).name)
            except Exception as e:
                self.s.update(rec_request=None,rec_state='ERROR',rec_detail=str(e))
        if self.rec and not self.rec.done.is_set() and req:
            if not self.rec.offer(raw): self.s.update(rec_state='FINISHING',rec_request=None)
        a = unpack_samples(raw,self.mode)
        self.count+=len(a); self.wire+=wire
        if not self.single and not self.stop.is_set():
            self.single = self.engine.feed(a,cfg)
            ring=self.engine.ring
            now=time.monotonic()
            if self.mode=="analog" and now-self.fft_last>=.10:
                y=ring.read(max(0,ring.total-32768),ring.total); y.setflags(write=False)
                self.s.update(fft_data=(y,CLOCK/self.d)); self.fft_last=now
        self.s.update(samples=self.count,wire=self.wire,elapsed=time.monotonic()-self.started,waiting=self.engine.waiting)
        if self.single: self.stop.set()

    def live(self):
        if self.device_get is None: raise RuntimeError('No shared device configured')
        device=self.device_get(); mode=self.input_mode; d=divider(self.rates[mode],mode)
        expected=d|(ANALOG_FLAG if mode=='analog' else 0)
        if self.stop.is_set(): return 0
        if not device.rx.empty(): raise ValueError('Previous RX session not drained; reconnect/reset')
        k,seq,arg,raw=device.request(dev.CMD_RUN,expected)
        if (k,seq,arg)!=(START,0,expected): raise ValueError('Invalid START reply')
        self.begin(mode,d); seq_expected=0; stopping=False; ended=False
        try:
            while True:
                if self.stop.is_set() and not stopping:
                    device.request(dev.CMD_STOP); stopping=True
                    self.s.update(state='STOPPING',detail='Draining USB frames')
                frame=device.receive(wake=None if stopping else self.stop)
                if frame is None:continue  # STOP requested while waiting for USB
                k,seq,arg,p=frame
                if seq!=seq_expected: raise ValueError(f'Frame sequence gap: expected {seq_expected}, received {seq}')
                if k==END: ended=True; return arg
                if arg!=expected: raise ValueError('Unexpected frame mode/rate')
                if mode=='analog' and k==DATA_FOR: raw=decode_for(p)
                elif mode=='digital' and k==DATA_RLE: raw=decode_rle(p)
                elif mode=='digital' and k==DATA: raw=p
                else: raise ValueError('Unexpected data frame type')
                seq_expected=(seq_expected+1)&0xffffffff
                self.handle(raw,len(p)+HEADER.size)
        finally:
            if not ended:
                try: device.request(dev.STOP_ALL)
                except Exception: pass
                device.close()  # uncertain RX framing: never reuse this connection

    def run(self):
        code=None; reason='Stopped'; clean=False
        try:
            self.s.update(state='CONNECTING',detail='Opening USB / preparing session',trace=None,fft_data=None,samples=0,wire=0,elapsed=0.)
            code = self.live()
            reason = REASONS.get(code,f'END code {code}')
            clean = code == 0
        except Exception as e: reason=str(e)
        finally:
            if self.rec and not self.rec.done.is_set():
                self.s.update(rec_state='FINISHING',rec_request=None)
                self.rec.finish(clean,reason)
            elif not self.rec and self.s.get()['rec_request']:
                self.s.update(rec_request=None,rec_state='OFF',rec_detail='Recording not started')
            if code in (2,3,8):
                self.s.update(state='OVERRUN',detail=reason+' — lower rate or retry RUN')
            elif self.single and code==0: self.s.update(state='SINGLE',detail='Single acquisition complete')
            elif code==0: self.s.update(state='STOPPED',detail='Acquisition stopped')
            else: self.s.update(state='ERROR',detail=reason+' — retry RUN; reset board if needed')
            if self.rec: self.rec.thread.join()  # worker only; GUI remains responsive

# ---- Scope display and desktop controls -------------------------------------
BG='#0b1019'; PANEL='#111a28'; INPUT='#182536'; GRID='#243449'; FG='#e4edf7'
MUTED='#91a5bd'; CYAN='#54dfcd'; AMBER='#ffc46b'; RED='#ff777e'; BLUE='#7daaff'
TIMEBASES=[1e-6,2e-6,5e-6,10e-6,20e-6,50e-6,100e-6,200e-6,500e-6,
           .001,.002,.005,.01,.02,.05,.1]
DIG_RATES=['10000','100000','500000','1000000','2000000','4000000','6000000','6800000','8000000','10000000','17000000']
ANA_RATES=['10000','50000','100000','250000','350000','450000','480000','500000','750000','1000000','1250000','1500000','1750000','2000000']


def eng(v,unit='s',digits=4):
    if not math.isfinite(v): return '—'
    if abs(v)<1e-15: return f'0 {unit}'.rstrip()
    for scale,prefix in ((1e9,'G'),(1e6,'M'),(1e3,'k'),(1,''),(1e-3,'m'),(1e-6,'µ'),(1e-9,'n')):
        if abs(v)>=scale or scale==1e-9: return f'{v/scale:.{digits}g} {prefix}{unit}' if v else f'0 {unit}'
    return '—'


def time_label(v): return eng(v,'s',3)
TIME_LABELS=[time_label(x) for x in TIMEBASES]


def measurement(y,rate,mode,vref):
    """Derived from the actual displayed sweep, never from decimated pixels."""
    if len(y)<2: return {}
    lo=float(y.min()); hi=float(y.max()); factor=vref/4095 if mode=='analog' else 1
    result={'min':lo*factor,'max':hi*factor,'pp':(hi-lo)*factor,
            'mean':float(np.mean(y,dtype=np.float64))*factor,
            'rms':float(np.sqrt(np.mean(np.square(y,dtype=np.float64))))*factor,
            'freq':math.nan,'duty':math.nan,'period':math.nan}
    # Reject flat signals and tiny ADC noise. Frequency is a threshold-crossing
    # estimate, not a guarantee of periodicity or a way to resolve aliasing.
    if hi-lo >= (16 if mode=='analog' else 1):
        high=y>=(lo+hi)/2
        e=np.flatnonzero(~high[:-1]&high[1:])+1
        if len(e)>=2:
            periods=np.diff(e); p=float(np.mean(periods))
            if p>=4 and float(np.std(periods))/p<=.25:
                result.update(freq=rate/p,period=p/rate,duty=float(np.mean(high[e[0]:e[-1]]))*100)
    return result


def envelope(y, columns):
    """Return bin centres/min/max without dropping narrow peaks."""
    n=len(y); k=max(1,math.ceil(n/max(1,columns)))
    if k==1:
        x=np.arange(n); return x,y,y
    starts=np.arange(0,n,k)
    lo=np.minimum.reduceat(y,starts); hi=np.maximum.reduceat(y,starts)
    return (starts+np.minimum(starts+k-1,n-1))/2,lo,hi


class ScopeApp:
    def __init__(self,root,args):
        self.root=root; self.args=args; self.s=Shared(); self.worker=None; self.stop=None
        self.closing=False; self.last_trace=None; self.last_key=None; self.validation_error=''
        self.last_draw=None; self.view_range=None; self.offline=None; self.pan_drag=None; self.fft_range=None; self.fft_drag=None; self.fft_visible=None; self.export_target='time'; self.cursor=[.25,.75]; self.drag=None; self.last_meas=None
        self.port=tk.StringVar(value=args.port or '/dev/ttyACM1')
        self.device=None; self.device_lock=threading.Lock(); self.out_worker=None; self.out_cancel=threading.Event(); self.stream_active=False
        self.out_messages=queue.Queue(); self.out_path=None; self.closer=None; self.last_output=None
        self.out_new_rate=tk.StringVar(value='25600')
        self.input_mode=tk.StringVar(value='analog'); self.out_source=tk.StringVar(value='Generator'); self.out_transport=tk.StringVar(value='Auto')
        self.out_shape=tk.StringVar(value='Sine'); self.out_freq=tk.StringVar(value='100'); self.out_n=tk.StringVar(value='256')
        self.out_vpp=tk.StringVar(value='2'); self.out_offset=tk.StringVar(value='1.65'); self.out_duty=tk.StringVar(value='50')
        self.out_loop=tk.BooleanVar(value=True); self.out_start_idx=tk.StringVar(value='0'); self.out_count=tk.StringVar(value='0')
        self.out_downsample=tk.StringVar(value='1'); self.out_plan=tk.StringVar(value=''); self.out_speed=tk.StringVar(value='1.0'); self.out_gain=tk.StringVar(value='1'); self.out_shift=tk.StringVar(value='0')
        self.out_file_label=tk.StringVar(value='No capture selected'); self.out_info=tk.StringVar(value='Output idle · A2 / PA4')
        self.fft_view=tk.StringVar(value='Time'); self.fft_size=tk.StringVar(value='8192'); self.fft_window=tk.StringVar(value='Hann')
        self.fft_scale=tk.StringVar(value='Vpk'); self.fft_dc=tk.BooleanVar(value=True); self.fft_log=tk.BooleanVar(value=False)
        self.fft_key=None; self.fft_history=[]
        self.dr=tk.StringVar(value=str(int(args.digital_rate))); self.ar=tk.StringVar(value=str(int(args.analog_rate)))
        self.tb=tk.StringVar(value='200 µs'); self.trigger=tk.StringVar(value='Auto'); self.slope=tk.StringVar(value='Rising')
        self.level=tk.StringVar(value='1.65'); self.pre=tk.StringVar(value='30'); self.avg=tk.StringVar(value='1')
        self.hold=tk.StringVar(value='0'); self.vref=tk.StringVar(value='3.3')
        self.vdiv=tk.StringVar(value='0.5'); self.center=tk.StringVar(value='1.65'); self.cursors=tk.BooleanVar(value=False)
        self.state=tk.StringVar(value='READY'); self.detail=tk.StringVar(value='Connect board and press RUN')
        self.mode_label=tk.StringVar(value='INPUT  ·  A5 / PC0'); self.rate_label=tk.StringVar(value='— S/s')
        self.count_label=tk.StringVar(value='0 samples'); self.wire_label=tk.StringVar(value='— USB')
        self.rec_label=tk.StringVar(value='REC  ·  OFF'); self.trig_label=tk.StringVar(value='TRIGGER  ·  READY')
        self.metrics={k:tk.StringVar(value='—') for k in ('min','max','pp','mean','rms','freq','period','duty')}
        self.cursor_label=tk.StringVar(value='Cursors off')
        self.setup(); self.scan_ports(); self.apply_settings(); self.tick()

    def setup(self):
        r=self.root; r.title(f'{APP_NAME} | {VERSION}'); r.geometry('1420x900'); r.minsize(1000,680); r.configure(bg=BG)
        style=ttk.Style(r); style.theme_use('clam')
        style.configure('.',background=PANEL,foreground=FG,fieldbackground=INPUT,bordercolor=GRID,
                        darkcolor=PANEL,lightcolor=PANEL,troughcolor=BG,font=('DejaVu Sans',10))
        style.configure('TFrame',background=PANEL); style.configure('TLabel',background=PANEL,foreground=FG)
        style.configure('Muted.TLabel',foreground=MUTED,font=('DejaVu Sans',9))
        style.configure('TButton',background=INPUT,foreground=FG,padding=(10,7),relief='flat')
        style.map('TButton',background=[('active','#274159'),('disabled',PANEL)],foreground=[('disabled','#59697c')])
        style.configure('Run.TButton',background='#17675d',foreground='#ffffff',font=('DejaVu Sans',10,'bold'))
        style.map('Run.TButton',background=[('active','#23877a'),('disabled',PANEL)])
        style.configure('Stop.TButton',background='#56303b',foreground='#ffd3d6',font=('DejaVu Sans',10,'bold'))
        style.configure('Record.TButton',background='#632d40',foreground='#fff0f2')
        style.configure('TEntry',fieldbackground=INPUT,insertcolor=FG,padding=5)
        style.configure('TCombobox',fieldbackground=INPUT,selectbackground=INPUT,selectforeground=FG,padding=4,arrowcolor=MUTED)
        style.map('TCombobox',fieldbackground=[('readonly',INPUT)],foreground=[('readonly',FG)])
        style.configure('TCheckbutton',background=PANEL,foreground=FG)
        style.configure('Vertical.TScrollbar',background=INPUT,arrowcolor=MUTED)
        r.option_add('*TCombobox*Listbox.background',INPUT); r.option_add('*TCombobox*Listbox.foreground',FG)
        r.option_add('*TCombobox*Listbox.selectBackground','#28586a')
        header=tk.Frame(r,bg=BG); header.pack(fill='x',padx=20,pady=(15,10))
        brand=tk.Frame(header,bg=BG); brand.pack(side='left')
        tk.Label(brand,text='STM-G474',font=('DejaVu Sans',22,'bold'),bg=BG,fg=CYAN).pack(side='left')
        tk.Label(brand,text='  SIGNAL SWISS KNIFE',font=('DejaVu Sans',16,'bold'),bg=BG,fg=FG).pack(side='left')
        tk.Label(header,text=f'V{VERSION}',font=('DejaVu Sans Mono',10),bg=BG,fg=MUTED).pack(side='right')
        top=tk.Frame(r,bg=PANEL,padx=12,pady=9); top.pack(fill='x',padx=20,pady=(0,12))
        self.run_btn=ttk.Button(top,text='▶  RUN',style='Run.TButton',command=self.run); self.run_btn.pack(side='left',padx=(0,6))
        self.stop_btn=ttk.Button(top,text='■  STOP',style='Stop.TButton',command=self.request_stop); self.stop_btn.pack(side='left',padx=(0,6))
        self.rec_btn=ttk.Button(top,text='●  RECORD',style='Record.TButton',command=self.record); self.rec_btn.pack(side='left',padx=(0,12))
        self.state_widget=tk.Label(top,textvariable=self.state,bg=PANEL,fg=CYAN,font=('DejaVu Sans Mono',11,'bold')); self.state_widget.pack(side='left',padx=8)
        tk.Label(top,textvariable=self.detail,bg=PANEL,fg=MUTED,font=('DejaVu Sans',10),anchor='w').pack(side='left',fill='x',expand=True)
        self.open_btn=ttk.Button(top,text='Open capture',command=self.open_capture); self.open_btn.pack(side='right',padx=(6,0))
        self.export_g474_btn=ttk.Button(top,text='G474 Time',command=self.export_g474); self.export_g474_btn.pack(side='right',padx=(6,0))
        self.export_csv_btn=ttk.Button(top,text='Export CSV',command=self.export_csv); self.export_csv_btn.pack(side='right',padx=(6,0))
        self.save_svg_btn=ttk.Button(top,text='Save SVG',command=self.save_svg);self.save_svg_btn.pack(side='right',padx=(6,0))
        main=tk.Frame(r,bg=BG); main.pack(fill='both',expand=True,padx=20)
        view=tk.Frame(main,bg=BG); view.pack(side='left',fill='both',expand=True)
        summary=tk.Frame(view,bg=PANEL,padx=12,pady=9); summary.pack(fill='x',pady=(0,8))
        for var,fg in [(self.mode_label,CYAN),(self.rate_label,FG),(self.count_label,MUTED),(self.wire_label,MUTED)]:
            tk.Label(summary,textvariable=var,bg=PANEL,fg=fg,font=('DejaVu Sans Mono',10,'bold' if fg==CYAN else 'normal')).pack(side='left',padx=(0,18))
        self.plot=tk.Canvas(view,bg='#080e17',highlightthickness=1,highlightbackground=GRID,bd=0); self.plot.pack(fill='both',expand=True)
        self.plot.bind('<Configure>',lambda e:self.invalidate()); self.plot.bind('<Button-1>',self.plot_press)
        self.plot.bind('<B1-Motion>',self.plot_move); self.plot.bind('<ButtonRelease-1>',self.end_drag)
        self.plot.bind('<Button-2>',self.pan_press); self.plot.bind('<B2-Motion>',self.plot_move); self.plot.bind('<ButtonRelease-2>',self.end_drag)
        self.plot.bind('<Button-3>',self.pan_press); self.plot.bind('<B3-Motion>',self.plot_move); self.plot.bind('<ButtonRelease-3>',self.end_drag)
        self.plot.bind('<MouseWheel>',self.wheel_zoom); self.plot.bind('<Button-4>',self.wheel_zoom); self.plot.bind('<Button-5>',self.wheel_zoom)
        self.plot.bind('<Double-Button-1>',lambda e:self.fit_time())
        self.fft_plot=tk.Canvas(view,bg='#080e17',highlightthickness=1,highlightbackground=GRID,bd=0); self.fft_plot.bind('<Configure>',lambda e:setattr(self,'fft_key',None))
        self.fft_plot.bind('<MouseWheel>',self.fft_zoom);self.fft_plot.bind('<Button-4>',self.fft_zoom);self.fft_plot.bind('<Button-5>',self.fft_zoom)
        self.fft_plot.bind('<Button-1>',self.fft_press);self.fft_plot.bind('<B1-Motion>',self.fft_move);self.fft_plot.bind('<ButtonRelease-1>',lambda e:setattr(self,'fft_drag',None));self.fft_plot.bind('<Double-Button-1>',lambda e:self.fit_fft())
        nav=tk.Frame(view,bg=PANEL);self.nav=nav;nav.pack(fill='x',pady=(4,0))
        for label,action in [('−',lambda:self.zoom(1)),('+',lambda:self.zoom(-1)),('←',lambda:self.pan_step(-1)),('→',lambda:self.pan_step(1)),('Fit',self.fit_view),('Follow',self.follow_time)]:
            ttk.Button(nav,text=label,command=action,width=5).pack(side='left',padx=2)
        self.nav_target=tk.StringVar(value='TIME');tk.Label(nav,textvariable=self.nav_target,bg=PANEL,fg=CYAN,font=('DejaVu Sans Mono',9,'bold')).pack(side='left',padx=6)
        tk.Label(nav,text='Wheel: zoom · Drag: pan · Ctrl+wheel / Shift+drag: V',bg=PANEL,fg=MUTED,font=('DejaVu Sans',9)).pack(side='left',padx=5)
        bar=tk.Frame(view,bg=PANEL,padx=9,pady=7); self.view_bar=bar; bar.pack(fill='x',pady=(7,8))
        tk.Label(bar,textvariable=self.trig_label,bg=PANEL,fg=AMBER,font=('DejaVu Sans Mono',10)).pack(side='left')
        tk.Label(bar,textvariable=self.cursor_label,bg=PANEL,fg=BLUE,font=('DejaVu Sans Mono',9)).pack(side='right')
        measures=tk.Frame(view,bg=BG); measures.pack(fill='x',pady=(0,3))
        for i,(key,label) in enumerate([('min','MIN'),('max','MAX'),('pp','PK–PK'),('mean','MEAN'),('rms','RMS'),('freq','FREQ*'),('period','PERIOD*'),('duty','DUTY*')]):
            f=tk.Frame(measures,bg=PANEL,padx=9,pady=8); f.grid(row=i//4,column=i%4,sticky='nsew',padx=2,pady=2)
            measures.grid_columnconfigure(i%4,weight=1,uniform='m')
            tk.Label(f,text=label,bg=PANEL,fg=MUTED,font=('DejaVu Sans',9,'bold')).pack(anchor='w')
            tk.Label(f,textvariable=self.metrics[key],bg=PANEL,fg=FG,font=('DejaVu Sans Mono',14,'bold')).pack(anchor='w')
        tk.Label(view,text='* Threshold estimates from displayed sweep; aliasing / insufficient samples may invalidate frequency and duty.',bg=BG,fg=MUTED,font=('DejaVu Sans',9),anchor='w').pack(fill='x',pady=(3,0))
        # Scrollable sidebar: usable on laptop screens as well as large monitors.
        side=tk.Frame(main,bg=PANEL,width=322); side.pack(side='right',fill='y',padx=(12,0)); side.pack_propagate(False)
        style.configure('TNotebook',background=PANEL,borderwidth=0)
        style.configure('TNotebook.Tab',background=INPUT,foreground=MUTED,padding=(13,7))
        style.map('TNotebook.Tab',background=[('selected',PANEL)],foreground=[('selected',CYAN)])
        tabs=ttk.Notebook(side); tabs.pack(fill='both',expand=True)
        def page(title):
            pane=ttk.Frame(tabs); tabs.add(pane,text=title)
            sc=tk.Canvas(pane,bg=PANEL,highlightthickness=0,bd=0); sb=ttk.Scrollbar(pane,orient='vertical',command=sc.yview)
            sc.configure(yscrollcommand=sb.set); sb.pack(side='right',fill='y'); sc.pack(side='left',fill='both',expand=True)
            body=ttk.Frame(sc,padding=(12,5)); item=sc.create_window(0,0,window=body,anchor='nw')
            body.bind('<Configure>',lambda e:sc.configure(scrollregion=sc.bbox('all'))); sc.bind('<Configure>',lambda e:sc.itemconfigure(item,width=e.width))
            def wheel(e): sc.yview_scroll(-1 if getattr(e,'delta',0)>0 or getattr(e,'num',0)==4 else 1,'units')
            sc.bind('<MouseWheel>',wheel); sc.bind('<Button-4>',wheel); sc.bind('<Button-5>',wheel)
            body.bind('<MouseWheel>',wheel); body.bind('<Button-4>',wheel); body.bind('<Button-5>',wheel)
            return body
        body=page('SCOPE')
        self.section(body,'01  HORIZONTAL')
        self.row(body,'Time / div',self.tb,TIME_LABELS,self.apply_settings,readonly=True)
        ttk.Label(body,text='10 divisions · acquisition sweep size',style='Muted.TLabel').pack(anchor='w',pady=2)
        self.section(body,'02  TRIGGER')
        self.row(body,'Mode',self.trigger,['Auto','Normal','Single','Free'],self.apply_settings,readonly=True)
        self.row(body,'Edge',self.slope,['Rising','Falling'],self.apply_settings,readonly=True)
        self.row(body,'Level (V)',self.level,None,self.apply_settings)
        self.row(body,'Pretrigger %',self.pre,['0','10','20','30','50','70','90'],self.apply_settings)
        self.row(body,'Holdoff (ms)',self.hold,['0','0.1','1','5','10','50','100'],self.apply_settings)
        self.row(body,'Average sweeps',self.avg,['1','2','4','8','16','32','64'],self.apply_settings,readonly=True)
        ttk.Label(body,text='Analog averaging: triggered sweeps only.\nSingle: one sweep, then STOP.',style='Muted.TLabel').pack(anchor='w',pady=2)
        self.section(body,'03  VERTICAL')
        self.row(body,'V / div',self.vdiv,['0.01','0.02','0.05','0.1','0.2','0.5','1','2'],self.invalidate)
        self.row(body,'Center (V)',self.center,None,self.invalidate)
        ttk.Button(body,text='Auto fit vertical',command=self.autofit).pack(fill='x',pady=(3,2))
        ttk.Checkbutton(body,text='Time cursors A / B',variable=self.cursors,command=self.invalidate).pack(anchor='w',pady=3)
        ttk.Button(body,text='Reset display',command=self.reset_view).pack(fill='x',pady=3)
        device=page('DEVICE')
        self.section(device,'01  LIVE USB')
        self.modebox=self.row(device,'Input A5',self.input_mode,['analog','digital'],None,readonly=True)
        ttk.Label(device,text='Input mode is selected by Python. USER stops both engines.',style='Muted.TLabel',wraplength=270).pack(anchor='w',pady=3)
        self.portbox=self.row(device,'USB port',self.port,[],None)
        ttk.Button(device,text='↻  Scan serial ports',command=self.scan_ports).pack(fill='x',pady=(3,6))
        self.row(device,'Digital S/s',self.dr,DIG_RATES,None); self.row(device,'Analog S/s',self.ar,ANA_RATES,None)
        ttk.Label(device,text='Rate changes apply on next RUN.\nNominal: 6 MS/s · 450 kS/s.\nHigher rates depend on compression.',style='Muted.TLabel',justify='left').pack(anchor='w',pady=(4,6))
        self.row(device,'VREF (V)',self.vref,None,self.apply_settings)
        ttk.Label(device,text='ADC input 0…VREF only.\nDigital display uses logic 0 / 1.',style='Muted.TLabel').pack(anchor='w',pady=3)
        ttk.Button(device,text='Return to live USB',command=self.live_source).pack(fill='x',pady=4)
        self.section(device,'02  WORKFLOW')
        ttk.Label(device,text='RUN / STOP: capture control.\nRECORD: continuous single G474.\nOpen capture: browse from disk.\nG474 / CSV: visible sweep (may be averaged).\nSVG: plot image.\nUp to 2 million samples per sweep.\n\nSpace: Run / Stop\nR: Record / Stop recording\nCtrl+S: Export displayed sweep',style='Muted.TLabel',justify='left').pack(anchor='w',pady=(5,8))
        out=page('OUTPUT')
        self.section(out,'A2 / PA4  ·  DAC12')
        self.row(out,'Source',self.out_source,['Generator','Replay'],self.preview_output,readonly=True)
        self.row(out,'Shape',self.out_shape,['Sine','Triangle','Sawtooth','Rectangle'],self.preview_output,readonly=True)
        for name,var in [('Frequency (Hz)',self.out_freq),('Samples / period',self.out_n),('Amplitude (Vpp)',self.out_vpp),('DC offset (V)',self.out_offset),('Duty (%)',self.out_duty)]:
            self.row(out,name,var,None,self.preview_output)
        self.section(out,'REPLAY INTERVAL')
        self.row(out,'Replay transport',self.out_transport,['Auto','Buffered','Streamed'],self.preview_output,readonly=True)
        ttk.Button(out,text='Choose G474 recording',command=self.choose_output_file).pack(fill='x')
        ttk.Label(out,textvariable=self.out_file_label,wraplength=270).pack(anchor='w')
        for name,var in [('Start sample',self.out_start_idx),('Count (0 = all)',self.out_count),('Speed ×',self.out_speed),('Gain ×',self.out_gain),('Offset (V)',self.out_shift)]:
            self.row(out,name,var,None,self.preview_output)
        self.row(out,'Downsample ÷',self.out_downsample,['1','2','3','4','5','8','10','16','20','32','64','128'],self.preview_output)
        ttk.Label(out,text='1 = original · FIR anti-aliasing; speed unchanged.',style='Muted.TLabel',wraplength=270).pack(anchor='w',pady=2)
        ttk.Label(out,textvariable=self.out_plan,wraplength=270,style='Muted.TLabel').pack(anchor='w',pady=2)
        ttk.Checkbutton(out,text='Loop playback',variable=self.out_loop).pack(anchor='w',pady=4)
        self.out_preview=tk.Canvas(out,height=100,bg='#080e17',highlightthickness=0); self.out_preview.pack(fill='x')
        self.out_preview.bind('<Configure>',lambda e:self.preview_output())
        ttk.Button(out,text='Export visible output (.g474)',command=self.export_output_preview).pack(fill='x',pady=3)
        self.out_start_btn=ttk.Button(out,text='START OUTPUT',style='Run.TButton',command=self.start_output); self.out_start_btn.pack(fill='x',pady=3)
        ttk.Button(out,text='STOP OUTPUT',command=self.stop_output).pack(fill='x',pady=3)
        self.row(out,'New rate (S/s)',self.out_new_rate,None,None)
        ttk.Button(out,text='RETIME + RESTART (no upload)',command=self.retime_output).pack(fill='x',pady=3)
        ttk.Button(out,text='STOP ALL / Disconnect',command=self.disconnect).pack(fill='x',pady=3)
        ttk.Label(out,textvariable=self.out_info,wraplength=270).pack(anchor='w',pady=4)
        ttk.Label(out,text='Buffered ≤4096 samples; Streamed exclusive with live RX. 1 S/s–1 MS/s; streaming throughput not guaranteed. High impedance load, common GND, no negative voltage.',wraplength=270,style='Muted.TLabel').pack(anchor='w')
        fft=page('FFT')
        self.section(fft,'SPECTRUM ANALYZER')
        self.row(fft,'View',self.fft_view,['Time','FFT','Time + FFT','Waterfall'],self.change_fft,readonly=True)
        self.row(fft,'FFT size',self.fft_size,[str(x) for x in FFT_SIZES],self.change_fft,readonly=True)
        self.row(fft,'Window',self.fft_window,list(WINDOWS),self.change_fft,readonly=True)
        self.row(fft,'Amplitude',self.fft_scale,['Vpk','Vrms','dBV','dBFS'],self.change_fft,readonly=True)
        ttk.Checkbutton(fft,text='Remove DC',variable=self.fft_dc,command=self.change_fft).pack(anchor='w')
        ttk.Checkbutton(fft,text='Log frequency',variable=self.fft_log,command=self.change_fft).pack(anchor='w')
        ttk.Label(fft,text='Live FFT: raw contiguous ADC samples. Offline FFT: stored samples at right edge of view (may be averaged). Waterfall: display snapshots, not gap-free STFT.',wraplength=270,style='Muted.TLabel').pack(anchor='w',pady=5)
        foot=tk.Frame(r,bg=PANEL,padx=13,pady=8); foot.pack(fill='x',padx=20,pady=(10,12))
        self.rec_widget=tk.Label(foot,textvariable=self.rec_label,bg=PANEL,fg=AMBER,font=('DejaVu Sans Mono',10),anchor='w'); self.rec_widget.pack(side='left',fill='x',expand=True)
        r.protocol('WM_DELETE_WINDOW',self.close)
        r.bind('<space>',lambda e:self.shortcut(e,self.toggle_run)); r.bind('<Key-r>',lambda e:self.shortcut(e,self.record))
        r.bind('<Control-s>',lambda e:self.shortcut(e,self.export_csv))

    @staticmethod
    def section(parent,text):
        ttk.Separator(parent).pack(fill='x',pady=(8,7))
        tk.Label(parent,text=text,bg=PANEL,fg=CYAN,font=('DejaVu Sans Mono',10,'bold')).pack(anchor='w',pady=(0,6))

    def row(self,parent,label,var,values,callback,readonly=False):
        f=ttk.Frame(parent); f.pack(fill='x',pady=2)
        ttk.Label(f,text=label).pack(side='left')
        if values is None: w=ttk.Entry(f,textvariable=var,width=12)
        else: w=ttk.Combobox(f,textvariable=var,values=values,width=12,state='readonly' if readonly else 'normal')
        w.pack(side='right',fill='x')
        if callback:
            w.bind('<<ComboboxSelected>>',lambda e:callback()); w.bind('<Return>',lambda e:callback()); w.bind('<FocusOut>',lambda e:callback())
        return w

    def shortcut(self,event,action):
        if isinstance(event.widget,(ttk.Entry,ttk.Combobox,tk.Entry)): return
        action(); return 'break'

    def scan_ports(self):
        try:
            from serial.tools import list_ports
            ports=list(list_ports.comports()); self.portbox.configure(values=[p.device for p in ports])
            if not self.args.port and not self.running() and self.device is None:
                matches=[p.device for p in ports if (p.vid,p.pid)==(0x0483,0x5740)]
                if len(matches)==1: self.port.set(matches[0])
        except ImportError: pass  # opening saved captures does not require serial

    def running(self): return self.worker is not None and self.worker.is_alive()

    def live_source(self):
        if self.running() or self.offline is None: return
        self.offline=None; self.view_range=None
        self.s.update(state='READY',detail='Live USB — press RUN',trace=None,fft_data=None,mode=None,rate=0,samples=0,wire=0,elapsed=0,waiting=True,generation=self.s.get()['generation']+1)
        self.invalidate()

    def apply_settings(self,show_error=False):
        try:
            vref=float(self.vref.get()); level=float(self.level.get()); pre=float(self.pre.get())/100
            hold=float(self.hold.get())/1000; avg=int(self.avg.get()); span=TIMEBASES[TIME_LABELS.index(self.tb.get())]*10
            if not (0<vref<=3.6 and 0<=level<=vref and 0<=pre<=.9 and 0<=hold<=10 and avg in (1,2,4,8,16,32,64)):
                raise ValueError('Check VREF, trigger level, pretrigger and holdoff ranges')
            cfg=Settings(span,self.trigger.get(),self.slope.get(),level,vref,pre,avg,hold)
            self.validation_error=''; old=self.s.get()['cfg']; self.s.update(cfg=cfg)
            if old.span!=cfg.span or old.pre!=cfg.pre:
                if self.offline is None:self.view_range=None
            self.invalidate(); return True
        except (ValueError,TypeError) as e:
            if show_error: messagebox.showerror('Invalid scope settings',str(e),parent=self.root)
            else: self.validation_error='Invalid setting — last valid settings retained'
            return False

    def run(self):
        if self.running() or (self.closer and self.closer.is_alive()): return
        if self.offline is not None:return
        if self.live_rx_blocked(): return
        if not self.apply_settings(True): return
        try:
            dr=float(self.dr.get()); ar=float(self.ar.get()); divider(dr,'digital'); divider(ar,'analog')
        except ValueError as e: messagebox.showerror('Invalid rate',str(e),parent=self.root); return
        self.view_range=None; self.stop=threading.Event(); self.s.update(generation=self.s.get()['generation']+1)
        port=self.port.get()
        acq=Acquisition(self.s,port,dr,ar,self.stop,device_get=lambda:self.get_device(port),input_mode=self.input_mode.get())
        self.worker=threading.Thread(target=acq.run,name='usb-acquisition',daemon=True); self.worker.start(); self.invalidate()

    def request_stop(self):
        if self.running(): self.stop.set()

    def toggle_run(self): self.request_stop() if self.running() else self.run()

    def record(self):
        state=self.s.get()['rec_state']
        if state in ('ARMED','RECORDING'):
            self.s.record_request(None)
            if not self.running(): self.s.update(rec_state='OFF',rec_detail='Recording cancelled')
            return
        if state=='FINISHING' or self.offline is not None: return
        name=filedialog.asksaveasfilename(parent=self.root,title='Record all decoded samples',defaultextension='.g474',
            filetypes=[('G474 lossless recording','*.g474'),('All files','*')],initialfile=dt.datetime.now().strftime('capture_%Y%m%d_%H%M%S.g474'))
        if not name: return
        if Path(name).exists():
            messagebox.showerror('File exists','Choose a new name. Recordings are never overwritten.',parent=self.root); return
        self.s.record_request(name)

    def open_capture(self):
        if self.running(): return
        if self.s.get()['rec_state']=='ARMED': self.s.update(rec_request=None,rec_state='OFF',rec_detail='Recording cancelled for playback')
        path=filedialog.askopenfilename(parent=self.root,title='Open G474 v1 recording',filetypes=[('G474 recordings','*.g474')])
        if not path:return
        try:self.open_offline(path)
        except Exception as e:messagebox.showerror('Open capture',str(e),parent=self.root)

    def open_offline(self,path):
        cap=Capture(path)
        if not cap.count:raise ValueError('Empty capture')
        self.offline=cap;self.vref.set(str(cap.vref));self.level.set(str(cap.vref/2));self.apply_settings()
        self.s.update(state='OFFLINE',detail='Browse: '+Path(path).name+(' · incomplete' if not cap.meta.get('clean') else ''),mode=cap.mode,rate=cap.rate,samples=cap.count,wire=0,elapsed=0,waiting=False,generation=self.s.get()['generation']+1)
        self.fit_time()

    def time_extent(self):
        if self.offline is not None:return 0.,max(1,self.offline.count-1)/self.offline.rate,self.offline.rate
        tr=self.s.get()['trace']
        if tr is None:return None
        return -tr.anchor/tr.rate,(max(1,len(tr.y)-1)-tr.anchor)/tr.rate,tr.rate

    def time_range(self,tr,cfg):
        if self.view_range is not None:return self.view_range
        span=cfg.span
        if tr and tr.span_limited and cfg.span==tr.settings.span:span=(len(tr.y)-1)/tr.rate
        return -span*cfg.pre,span*(1-cfg.pre)

    def set_time_range(self,lo,hi):
        ext=self.time_extent()
        if ext is None:return
        a,b,rate=ext;span=min(b-a,(MAX_WINDOW-2)/rate,max(1/rate,hi-lo));lo=max(a,min(b-span,lo));self.view_range=(lo,lo+span)
        if self.offline is not None:
            cap=self.offline;i0=max(0,math.floor(lo*rate));i1=min(cap.count,math.ceil((lo+span)*rate)+1)
            y=cap.read(i0,i1-i0);y.setflags(write=False);cfg=self.s.get()['cfg'];tr=Trace(y,rate,cap.mode,-i0,False,int(cap.meta.get('averages',1)),False,int(cap.meta.get('first_sample',0))+i0,cfg)
            # FFT is computed from a contiguous window at the displayed right edge.
            n=min(i1,32768);raw=cap.read(i1-n,n) if cap.mode=='analog' else None
            self.s.update(trace=tr,fft_data=(raw,rate) if raw is not None else None)
        self.invalidate()

    def fit_view(self):
        if self.export_target=='fft' and self.fft_view.get()!='Time':self.fit_fft()
        else:self.fit_time()

    def fit_time(self):
        ext=self.time_extent()
        if ext:self.set_time_range(ext[0],ext[1])

    def follow_time(self):
        self.export_target='time' if self.plot.winfo_manager() else 'fft'
        if self.export_target=='fft':self.fit_fft();return
        if self.offline is not None:self.fit_time()
        else:self.view_range=None;self.invalidate()

    def reset_view(self):
        self.tb.set('200 µs');self.vdiv.set('0.5');self.center.set(str(self.s.get()['cfg'].vref/2));self.cursor=[.25,.75];self.apply_settings();self.follow_time()

    def zoom(self,d,f=.5):
        if self.export_target=='fft' and self.fft_view.get()!='Time':
            self.zoom_fft(d,f);return
        st=self.s.get();lo,hi=self.time_range(st['trace'],st['cfg']);span=(hi-lo)*(1.5**d);x=lo+f*(hi-lo)
        self.set_time_range(x-f*span,x+(1-f)*span)

    def wheel_zoom(self,e):
        self.export_target='time'
        if not hasattr(self,'bounds'):return
        l,r,t,b=self.bounds;d=-1 if getattr(e,'delta',0)>0 or getattr(e,'num',0)==4 else 1
        if e.state&4:
            try:v=float(self.vdiv.get());center=float(self.center.get());f=max(0,min(1,(b-e.y)/max(1,b-t)));at=center+(f-.5)*8*v;v=max(.00001,min(10,v*1.5**d));self.vdiv.set(str(v));self.center.set(str(at-(f-.5)*8*v));self.invalidate()
            except ValueError:pass
        else:self.zoom(d,max(0,min(1,(e.x-l)/max(1,r-l))))
        return 'break'

    def pan_step(self,d):
        if self.export_target=='fft' and self.fft_view.get()!='Time':
            if getattr(self,'fft_bounds',None):
                lo,hi=self.fft_bounds[-2:];self.set_fft_range(lo+d*(hi-lo)*.5,hi+d*(hi-lo)*.5)
            return
        st=self.s.get();lo,hi=self.time_range(st['trace'],st['cfg']);delta=d*(hi-lo)*.5;self.set_time_range(lo+delta,hi+delta)

    def pan_press(self,e):
        self.export_target='time'
        if not hasattr(self,'bounds'):return
        st=self.s.get();lo,hi=self.time_range(st['trace'],st['cfg'])
        try:center=float(self.center.get())
        except ValueError:center=st['cfg'].vref/2
        self.pan_drag=(e.x,e.y,lo,hi,center,bool(e.state&1));self.drag=None

    def plot_press(self,e):
        self.export_target='time'
        if self.cursors.get() and not e.state&1 and hasattr(self,'bounds'):
            l,r,*_=self.bounds
            if min(abs(e.x-(l+f*(r-l))) for f in self.cursor)<=10:self.cursor_press(e);return
        self.pan_press(e)

    def plot_move(self,e):
        if self.drag is not None:self.cursor_move(e);return
        if self.pan_drag is None:return
        x,y,lo,hi,center,vert=self.pan_drag;l,r,t,b=self.bounds
        if vert:
            try:self.center.set(str(center+(e.y-y)*8*float(self.vdiv.get())/max(1,b-t)));self.invalidate()
            except ValueError:pass
        else:
            d=(x-e.x)*(hi-lo)/max(1,r-l);self.set_time_range(lo+d,hi+d)

    def end_drag(self,e):self.drag=None;self.pan_drag=None

    def autofit(self):
        tr=self.s.get()['trace']
        if tr is None or tr.mode!='analog': return
        scale=self.s.get()['cfg'].vref/4095; lo=float(tr.y.min())*scale; hi=float(tr.y.max())*scale
        div=max(.002,(hi-lo)/6); self.vdiv.set(f'{div:.5g}'); self.center.set(f'{(lo+hi)/2:.5g}'); self.invalidate()

    def invalidate(self): self.last_key=None

    def tick(self):
        st=self.s.get(); active=self.running(); tr=st['trace']; cfg=st['cfg']
        self.state.set(st['state']); self.detail.set(st['detail'] if st['state'] in ('ERROR','OVERRUN') else self.validation_error or st['detail']); self.state_widget.configure(fg=RED if st['state'] in ('OVERRUN','ERROR') else AMBER if st['state'] in ('CONNECTING','STOPPING') else CYAN)
        self.run_btn.configure(state='disabled' if active or self.offline is not None or self.live_rx_blocked() else 'normal',text='↻  RETRY' if st['state'] in ('OVERRUN','ERROR','MODE CHANGED') else '▶  RUN'); self.stop_btn.configure(state='normal' if active else 'disabled')
        connected=self.device is not None and not self.device.dead.is_set()
        out_busy=self.out_worker is not None and self.out_worker.is_alive()
        self.open_btn.configure(state='disabled' if active else 'normal'); self.portbox.configure(state='disabled' if active or connected or out_busy else 'normal')
        self.modebox.configure(state='disabled' if active else 'readonly'); self.out_start_btn.configure(state='disabled' if out_busy or (self.closer is not None and self.closer.is_alive()) else 'normal')
        while not self.out_messages.empty(): self.out_info.set(self.out_messages.get_nowait())
        if connected: self.out_state_text={0:'Empty',1:'Loading',2:'Ready',3:'Playing',4:'Done',5:'Fault'}.get(self.device.status&255,'Unknown')
        else: self.out_state_text='Disconnected'
        self.out_start_btn.configure(text='START OUTPUT · '+self.out_state_text)
        if connected and self.device.status&255==5: self.out_info.set(dev.fault_text(self.device.status))
        self.rec_btn.configure(text='■  STOP REC' if st['rec_state'] in ('ARMED','RECORDING') else '●  RECORD',state='disabled' if st['rec_state']=='FINISHING' or self.offline is not None or (st['state']=='STOPPING' and st['rec_state'] not in ('ARMED','RECORDING')) else 'normal')
        self.rec_label.set('REC  ·  '+st['rec_state']+('  /  '+st['rec_detail'] if st['rec_detail'] else ''))
        self.rec_widget.configure(fg=RED if st['rec_state'] in ('ERROR','RECORDING') else AMBER if st['rec_state'] in ('ARMED','FINISHING') else MUTED)
        self.mode_label.set('CH1  ·  '+(st['mode'].upper() if st['mode'] else 'A5 / PC0')+'  ·  '+('12 BIT' if st['mode']=='analog' else '1 BIT' if st['mode']=='digital' else ''))
        self.rate_label.set(eng(st['rate'],'S/s')+' nominal' if st['rate'] else '— S/s')
        self.count_label.set(f"{st['samples']:,} samples")
        self.wire_label.set(eng(st['wire']/st['elapsed'],'B/s')+' USB avg' if st['elapsed'] and st['wire'] else '— USB')
        if tr:
            text='TRIGGERED' if tr.triggered else 'AUTO / FREE'
            if active and st['waiting'] and tr.triggered: text='WAITING · LAST SWEEP'
            if tr.averages>1 or (tr.mode=='analog' and tr.triggered and tr.settings.average>1 and tr.settings.trigger!='Single'):
                text+=f'  ·  AVG {tr.averages}/{tr.settings.average}'
            if tr.span_limited: text+='  ·  WINDOW CAPPED'
            self.trig_label.set(text)
        else: self.trig_label.set('WAITING FOR TRIGGER' if active and cfg.trigger!='Free' else 'NO SWEEP')
        key=(id(tr),cfg,self.view_range,self.vdiv.get(),self.center.get(),self.cursors.get(),tuple(self.cursor),self.plot.winfo_width(),self.plot.winfo_height(),st['state'])
        if key!=self.last_key:
            self.last_key=key; self.last_trace=tr; self.draw(tr,cfg)
        self.draw_fft(st)
        self.export_g474_btn.configure(state='normal' if self.last_draw and self.plot.winfo_manager() else 'disabled')
        fft_selected=self.export_target=='fft' and self.fft_plot.winfo_manager()
        self.nav_target.set('FFT' if fft_selected else 'TIME');self.save_svg_btn.configure(text='SVG FFT' if fft_selected else 'Save SVG')
        self.export_csv_btn.configure(text='CSV FFT' if fft_selected else 'Export CSV',state='normal' if (self.fft_visible is not None if fft_selected else self.last_draw and self.plot.winfo_manager()) else 'disabled')
        if self.closing and not active and self.closer is not None and not self.closer.is_alive(): self.root.destroy(); return
        self.root.after(round(1000/FPS),self.tick)

    def draw(self,tr,cfg):
        c=self.plot; c.delete('all'); w=max(100,c.winfo_width()); h=max(100,c.winfo_height())
        l,r,t,b=70,w-18,27,h-42; self.bounds=(l,r,t,b)
        mode=tr.mode if tr else self.s.get()['mode']; digital=mode=='digital'
        try: vdiv=float(self.vdiv.get()); center=float(self.center.get()); assert math.isfinite(center) and math.isfinite(vdiv) and vdiv>0
        except (ValueError,AssertionError): vdiv=.5; center=cfg.vref/2
        lo,hi=(-.25,1.25) if digital else (center-4*vdiv,center+4*vdiv)
        xmin,xmax=self.time_range(tr,cfg);span=xmax-xmin
        def px(x): return l+(x-xmin)/(xmax-xmin)*(r-l)
        def py(y): return b-(y-lo)/(hi-lo)*(b-t)
        for i in range(11):
            x=l+(r-l)*i/10; c.create_line(x,t,x,b,fill=GRID,dash=(2,4))
            c.create_text(x,b+15,text=eng(xmin+span*i/10,'s',3),fill=MUTED,anchor='w' if i==0 else 'e' if i==10 else 'center',font=('DejaVu Sans Mono',9))
        for j in range(9):
            y=t+(b-t)*j/8; c.create_line(l,y,r,y,fill=GRID,dash=(2,4))
            if not digital: c.create_text(l-8,y,text=f'{hi-(hi-lo)*j/8:.3g}',fill=MUTED,anchor='e',font=('DejaVu Sans Mono',10))
        c.create_rectangle(l,t,r,b,outline=GRID)
        if digital:
            for v in (0,1): c.create_text(l-8,py(v),text=str(v),fill=MUTED,anchor='e',font=('DejaVu Sans Mono',10))
        c.create_text(13,12,text='LOGIC' if digital else 'VOLTAGE (V)',fill=MUTED,anchor='w',font=('DejaVu Sans Mono',9))
        c.create_text(r,12,text=eng(span/10,'s')+'/div  ·  '+('LOGIC' if digital else eng(vdiv,'V')+'/div'),fill=MUTED,anchor='e',font=('DejaVu Sans Mono',9))
        tx=px(0)
        if l<=tx<=r:c.create_line(tx,t,tx,b,fill='#6e5838',dash=(4,4)); c.create_polygon(tx-5,t-5,tx+5,t-5,tx,t+3,fill=AMBER)
        if cfg.trigger!='Free' and self.offline is None:
            lev=.5 if digital else cfg.level; ly=py(lev)
            if t<=ly<=b: c.create_line(l,ly,r,ly,fill='#705936',dash=(5,5)); c.create_text(r-3,ly-8,text='T',fill=AMBER,anchor='e',font=('DejaVu Sans Mono',9,'bold'))
        visible=None
        if tr is not None:
            i0=max(0,math.ceil(xmin*tr.rate+tr.anchor-1e-7)); i1=min(len(tr.y),math.floor(xmax*tr.rate+tr.anchor+1e-7)+1)
            if i1>i0:
                visible=tr.y[i0:i1]; factor=1 if digital else cfg.vref/4095
                if len(visible)<=max(2,2*(r-l)):
                    xx=px((np.arange(i0,i1)-tr.anchor)/tr.rate); yy=np.clip(py(visible.astype(float)*factor),t,b)
                    if digital and len(xx)>1:
                        xx=np.repeat(xx,2)[1:]; yy=np.repeat(yy,2)[:-1]
                    if len(xx)>1: c.create_line(*np.column_stack((xx,yy)).ravel().tolist(),fill=CYAN,width=1.6)
                    else: c.create_oval(xx[0]-2,yy[0]-2,xx[0]+2,yy[0]+2,fill=CYAN,outline='')
                    if len(visible)<=80 and not digital:
                        for x,y in zip(xx,yy): c.create_oval(x-2,y-2,x+2,y+2,fill=CYAN,outline='')
                else:
                    xx,mn,mx=envelope(visible,int(r-l)); xx=px((xx+i0-tr.anchor)/tr.rate)
                    ym=np.clip(py(mn.astype(float)*factor),t,b); yM=np.clip(py(mx.astype(float)*factor),t,b)
                    # vertical min/max envelope, plus a centre trace between bins
                    for x,a,z in zip(xx,ym,yM): c.create_line(x,a,x,z if z!=a else z-1,fill=CYAN)
                    c.create_line(*np.column_stack((xx,(ym+yM)/2)).ravel().tolist(),fill=CYAN,width=1)
                if float(visible.min())*factor<lo or float(visible.max())*factor>hi:
                    c.create_text(r-5,t+7,text='DISPLAY CLIPPED',fill=AMBER,anchor='ne',font=('DejaVu Sans Mono',9))
                self.last_draw=(tr,i0,i1,cfg.vref)
                mkey=(id(tr),i0,i1,cfg.vref)
                if mkey!=self.last_meas:
                    self.last_meas=mkey; m=measurement(visible,tr.rate,tr.mode,cfg.vref)
                    for k,v in self.metrics.items():
                        a=m.get(k,math.nan)
                        if k=='freq': text=eng(a,'Hz')
                        elif k=='period': text=eng(a,'s')
                        elif k=='duty': text=f'{a:.1f}%' if math.isfinite(a) else '—'
                        elif digital: text=f'{a:.3f}' if math.isfinite(a) else '—'
                        else: text=eng(a,'V')
                        v.set(text)
        if visible is None:
            self.last_draw=None; self.last_meas=None
            for v in self.metrics.values(): v.set('—')
            c.create_text((l+r)/2,(t+b)/2-12,text='Waiting for waveform',fill=FG,font=('DejaVu Sans',17,'bold'))
            c.create_text((l+r)/2,(t+b)/2+18,text='Connect A5 / PC0 • RUN or open a recording',fill=MUTED,font=('DejaVu Sans',11))
        if tr and (xmin<(0-tr.anchor)/tr.rate-1/tr.rate or xmax>(len(tr.y)-1-tr.anchor)/tr.rate+1/tr.rate):
            c.create_text(l+5,b-8,text='Outside captured span: no data',fill=AMBER,anchor='sw',font=('DejaVu Sans',9))
        if self.cursors.get():
            times=[xmin+span*f for f in self.cursor]; vals=[]
            for i,(f,x) in enumerate(zip(self.cursor,times)):
                sx=px(x); c.create_line(sx,t,sx,b,fill=BLUE,dash=(6,3),width=1.3)
                c.create_text(sx,t+10,text='AB'[i],fill=BLUE,font=('DejaVu Sans Mono',10,'bold'))
                j=round(x*tr.rate+tr.anchor) if tr else -1
                vals.append(float(tr.y[j])*(1 if digital else cfg.vref/4095) if tr and 0<=j<len(tr.y) else math.nan)
            delta=abs(times[1]-times[0]); dv=vals[1]-vals[0]
            self.cursor_label.set('Δt '+eng(delta,'s')+'  |  1/Δt '+eng(1/delta if delta else math.nan,'Hz')+'  |  Δ'+('logic ' if digital else 'V ')+eng(dv,'' if digital else 'V'))
        else: self.cursor_label.set('Cursors off')

    def cursor_press(self,e):
        if not self.cursors.get() or not hasattr(self,'bounds'): return
        l,r,*_=self.bounds; f=max(0,min(1,(e.x-l)/max(1,r-l)))
        self.drag=min(range(2),key=lambda i:abs(self.cursor[i]-f)); self.cursor[self.drag]=f; self.invalidate()

    def cursor_move(self,e):
        if self.drag is None: return
        l,r,*_=self.bounds; self.cursor[self.drag]=max(0,min(1,(e.x-l)/max(1,r-l))); self.invalidate()

    def export_g474(self):
        if not self.last_draw or not self.plot.winfo_manager():return
        tr,i0,i1,vref=self.last_draw
        name=filedialog.asksaveasfilename(parent=self.root,title='Export visible time interval',defaultextension='.g474',filetypes=[('G474','*.g474')])
        if not name:return
        try:
            save_samples(name,tr.y[i0:i1],tr.mode,tr.rate,vref,source='visible_export',first_sample=tr.first+i0,time_origin_s=(i0-tr.anchor)/tr.rate,averages=tr.averages)
            self.s.update(rec_detail='Visible G474 saved: '+Path(name).name)
        except Exception as e:messagebox.showerror('G474 export',str(e),parent=self.root)

    def export_csv(self):
        if self.export_target=='fft' and self.fft_plot.winfo_manager():
            if self.fft_visible is None:return
            f,a,scale=self.fft_visible
            name=filedialog.asksaveasfilename(parent=self.root,title='Export visible FFT bins',defaultextension='.csv',filetypes=[('CSV','*.csv')])
            if name:
                try:np.savetxt(name,np.column_stack((f,a)),delimiter=',',header='frequency_Hz,amplitude_'+scale,comments='')
                except Exception as e:messagebox.showerror('FFT CSV',str(e),parent=self.root)
            return
        if not self.last_draw or not self.plot.winfo_manager(): return
        tr,i0,i1,vref=self.last_draw
        name=filedialog.asksaveasfilename(parent=self.root,title='Export visible sweep (not continuous recording)',defaultextension='.csv',filetypes=[('CSV','*.csv')])
        if not name: return
        def write():
            try:
                with open(name,'w') as f:
                    f.write('time_s,'+('logic' if tr.mode=='digital' else 'voltage_V,adc_code_mean' if tr.averages>1 else 'voltage_V,adc_code')+'\n')
                    for start in range(i0,i1,65536):
                        end=min(i1,start+65536); x=(np.arange(start,end)-tr.anchor)/tr.rate; y=tr.y[start:end]
                        a=np.column_stack((x,y)) if tr.mode=='digital' else np.column_stack((x,y*vref/4095,y))
                        np.savetxt(f,a,delimiter=',',fmt='%.12g')
                self.s.update(rec_detail='Sweep CSV saved: '+Path(name).name)
            except Exception as e: self.s.update(rec_detail='CSV export error: '+str(e))
        threading.Thread(target=write,daemon=True).start()

    def save_svg(self):
        name=filedialog.asksaveasfilename(parent=self.root,title='Save waveform as SVG',defaultextension='.svg',filetypes=[('SVG image','*.svg')])
        if not name: return
        try: canvas_svg(self.fft_plot if self.export_target=='fft' and self.fft_plot.winfo_manager() else self.plot,Path(name))
        except Exception as e: messagebox.showerror('SVG export',str(e),parent=self.root)

    def get_device(self, port):
        with self.device_lock:
            if self.device is not None and not self.device.dead.is_set():
                if self.device.path!=port: raise ValueError('Disconnect current USB device before changing port')
                return self.device
            self.device=dev.Device(port); return self.device

    def choose_output_file(self):
        path=filedialog.askopenfilename(parent=self.root,title='Physical replay via A2',filetypes=[('G474 recording','*.g474'),('All files','*')])
        if path:
            self.out_path=path; self.out_file_label.set(Path(path).name); self.out_source.set('Replay'); self.preview_output()

    def live_rx_blocked(self):
        reserved=self.device is not None and not self.device.dead.is_set() and bool(self.device.status&(1<<17))
        return (self.stream_active or reserved) and self.offline is None

    def output_parameters(self):
        vref=float(self.vref.get())
        if self.out_source.get()=='Generator':
            a,rate=waveform(self.out_shape.get(),float(self.out_freq.get()),float(self.out_vpp.get()),float(self.out_offset.get()),float(self.out_duty.get()),int(self.out_n.get()),vref)
            return a,rate,True
        if not self.out_path: raise ValueError('Choose a recording first')
        source=ReplaySource(self.out_path,int(self.out_start_idx.get()),int(self.out_count.get()),float(self.out_speed.get()),float(self.out_gain.get()),float(self.out_shift.get()),vref,int(self.out_downsample.get()))
        transport=self.out_transport.get()
        if transport=='Buffered' and len(source)>OUT_CAP:raise ValueError('Buffered limited to 4096 samples; increase downsample or choose Auto/Streamed')
        streamed=transport=='Streamed' or len(source)>OUT_CAP
        actual=CLOCK/rate_divider(source.rate)
        self.out_plan.set(f'{source.input_count:,} → {len(source):,} samples · ÷{source.factor}\n{actual:,.2f} S/s · {eng(len(source)/actual,"s")} · '+('Streamed' if streamed else 'Buffered'))
        if streamed:return source,source.rate,source.clean
        return source.read(0,len(source)),source.rate,source.clean

    def preview_output(self):
        if not hasattr(self,'out_preview'):return
        self.out_plan.set(''); self.output_preview_data=None;c=self.out_preview;c.delete('all');w=max(20,c.winfo_width());h=max(20,c.winfo_height())
        try:
            a,rate,clean=self.output_parameters(); streamed=isinstance(a,ReplaySource); preview=a.read(0,min(len(a),1024)) if streamed else a; step=max(1,len(preview)//500); y=preview[::step]; pts=[]
            for i,v in enumerate(y):pts.extend((4+i/max(1,len(y)-1)*(w-8),h-17-float(v)/4095*(h-22)))
            if len(pts)==2:pts.extend((w-4,pts[1]))
            c.create_line(*pts,fill=AMBER,width=1.5)
            actual=CLOCK/rate_divider(rate); self.output_preview_data=(preview,actual,float(self.vref.get()),clean); c.create_text(4,h-4,anchor='sw',fill=MUTED,text=(f'Streamed: first {len(preview)} / {len(a):,} · {actual:g} S/s' if streamed else f'{len(a)} samples · {actual:g} S/s · {eng(len(a)/actual,"s")}'))
        except Exception as e:c.create_text(5,5,anchor='nw',width=w-10,fill=MUTED,text=str(e))

    def export_output_preview(self):
        data=getattr(self,'output_preview_data',None)
        if data is None:return
        y,rate,vref,clean=data
        name=filedialog.asksaveasfilename(parent=self.root,title='Export visible output preview',defaultextension='.g474',filetypes=[('G474','*.g474')])
        if name:
            try:save_samples(name,y,'analog',rate,vref,source='output_preview',source_clean=clean)
            except Exception as e:messagebox.showerror('G474 output export',str(e),parent=self.root)

    def start_output(self):
        if self.out_worker and self.out_worker.is_alive() or self.closer and self.closer.is_alive(): return
        try:
            a,rate,clean=self.output_parameters(); loop=self.out_loop.get(); port=self.port.get(); streamed=isinstance(a,ReplaySource)
            if streamed and self.running() and self.offline is None:raise ValueError('Stop live acquisition before streamed output')
            if not clean and not messagebox.askyesno('Partial recording','Recording is marked incomplete. Replay selected interval?',parent=self.root):return
            self.preview_output()
        except Exception as e:messagebox.showerror('Output parameters',str(e),parent=self.root);return
        self.out_cancel.clear(); self.stream_active=streamed; self.out_info.set('Prefilling stream…' if streamed else 'Uploading compressed samples…')
        def task():
            try:
                d=self.get_device(port)
                d.request(dev.OUT_STOP); self.last_output=None
                if streamed:
                    with a.prepared(self.out_cancel,self.out_messages.put) as prepared:
                        div,tid=d.stream(prepared,rate,loop,self.out_cancel,self.out_messages.put)
                    self.out_messages.put(f'Stream complete · {len(a):,} samples · {CLOCK/div:g} S/s')
                else:
                    div,tid=d.upload(a,rate,loop,self.out_cancel)
                    self.last_output=(d,tid,len(a)); self.out_messages.put(f'Loaded {len(a)} samples · actual {CLOCK/div:g} S/s · '+('loop' if loop else 'one-shot'))
            except Exception as e:self.out_messages.put(str(e))
            finally:self.stream_active=False
        self.out_worker=threading.Thread(target=task,daemon=True); self.out_worker.start()

    def stop_output(self):
        self.out_cancel.set(); previous=self.out_worker
        def task():
            try:
                if previous and previous.is_alive():previous.join()
                if self.device and not self.device.dead.is_set():self.device.request(dev.OUT_STOP)
                self.out_messages.put('Output stopped')
            except Exception as e:self.out_messages.put(str(e))
        self.out_worker=threading.Thread(target=task,daemon=True); self.out_worker.start()

    def retime_output(self):
        if self.out_worker and self.out_worker.is_alive() or self.closer and self.closer.is_alive():return
        try:
            rate=int(self.out_new_rate.get());rate_divider(rate)
            if not self.last_output or self.last_output[0].dead.is_set():raise ValueError('Load a resident waveform first')
            d,tid,n=self.last_output
        except Exception as e:messagebox.showerror('Output rate',str(e),parent=self.root);return
        self.out_cancel.clear()
        def task():
            try:
                d.request(dev.OUT_STOP); div=d.request(dev.OUT_RATE,rate)[2]
                if self.out_cancel.is_set():return
                d.request(dev.OUT_START,tid);self.out_messages.put(f'Retimed resident table · {CLOCK/div:g} S/s · no upload')
            except Exception as e:self.out_messages.put(str(e))
        self.out_worker=threading.Thread(target=task,daemon=True);self.out_worker.start()

    def disconnect(self):
        if self.closer and self.closer.is_alive():return
        self.request_stop();self.out_cancel.set()
        def task():
            if self.out_worker and self.out_worker.is_alive():self.out_worker.join()
            if self.worker and self.worker.is_alive():self.worker.join(timeout=8)
            with self.device_lock:
                if self.device:
                    try:
                        if not self.device.dead.is_set(): self.device.request(dev.STOP_ALL)
                    except Exception as e:self.out_messages.put(str(e))
                    finally:self.device.close();self.device=None;self.last_output=None
            self.out_messages.put('Disconnected · output stopped or lease expires')
        self.closer=threading.Thread(target=task,daemon=True);self.closer.start()

    def change_fft(self):
        mode=self.fft_view.get();self.s.update(fft_enabled=mode!='Time');self.fft_key=None;self.fft_history=[];self.fft_history_data=None;self.fft_range=None;self.fft_visible=None;self.export_target='fft' if mode in ('FFT','Waterfall') else 'time'
        if mode in ('Time','Time + FFT'):
            if not self.plot.winfo_manager(): self.plot.pack(fill='both',expand=True,before=self.nav)
        else:self.plot.pack_forget()
        if mode!='Time':
            if not self.fft_plot.winfo_manager():self.fft_plot.pack(fill='both',expand=True,before=self.nav)
        else:self.fft_plot.pack_forget()
        self.invalidate()

    def fit_fft(self):self.fft_range=None;self.fft_key=None

    def set_fft_range(self,lo,hi):
        if not getattr(self,'fft_bounds',None):return
        a,b=self.fft_extent;span=min(b-a,max((b-a)/32768,hi-lo));lo=max(a,min(b-span,lo));self.fft_range=(lo,lo+span);self.fft_key=None

    def zoom_fft(self,d,f=.5):
        if not getattr(self,'fft_bounds',None):return
        lo,hi=self.fft_bounds[-2:];span=(hi-lo)*1.5**d;x=lo+f*(hi-lo);self.set_fft_range(x-f*span,x+(1-f)*span)

    def fft_zoom(self,e):
        self.export_target='fft'
        if getattr(self,'fft_bounds',None):
            l,r,*_=self.fft_bounds;self.zoom_fft(-1 if getattr(e,'delta',0)>0 or getattr(e,'num',0)==4 else 1,max(0,min(1,(e.x-l)/max(1,r-l))))
        return 'break'

    def fft_press(self,e):
        self.export_target='fft'
        if getattr(self,'fft_bounds',None):self.fft_drag=(e.x,*self.fft_bounds[-2:])

    def fft_move(self,e):
        if self.fft_drag is None:return
        x,lo,hi=self.fft_drag;l,r,*_=self.fft_bounds;d=(x-e.x)*(hi-lo)/max(1,r-l);self.set_fft_range(lo+d,hi+d)

    def draw_fft(self,st):
        if self.fft_view.get()=='Time':return
        c=self.fft_plot; data=st['fft_data']; n=int(self.fft_size.get()); view=self.fft_view.get()
        key=(id(data),n,self.fft_window.get(),self.fft_dc.get(),self.fft_scale.get(),self.fft_log.get(),view,self.fft_range,c.winfo_width(),c.winfo_height(),st['cfg'].vref)
        if key==self.fft_key:return
        self.fft_key=key;self.fft_visible=None;self.fft_bounds=None;c.delete('all');w=max(100,c.winfo_width());h=max(100,c.winfo_height())
        if st['mode']!='analog' or data is None or len(data[0])<n:
            c.create_text(w/2,h/2,text=f'FFT: waiting for {n} contiguous analog samples',fill=MUTED);return
        raw,fs=data; vref=st['cfg'].vref; f,a=spectrum(raw[-n:],fs,vref,self.fft_window.get(),self.fft_dc.get()); scale=self.fft_scale.get(); amp=scale_amplitude(a,n,scale,vref)
        pk=int(np.argmax(a[1:]))+1; df=fs/n
        c.create_text(8,8,anchor='nw',fill=FG,text=f'FFT · Δf {eng(df,"Hz")} · peak {eng(f[pk],"Hz")} · {a[pk]:.4g} Vpk')
        left=58;right=w-10;top=28;bottom=h-26; width=max(1,right-left);height=max(1,bottom-top)
        log=self.fft_log.get() and view!='Waterfall'; start=1 if log else 0
        coords=np.log10(f[start:]) if log else f
        extent=(float(coords[0]),float(coords[-1]));self.fft_extent=extent
        lo_x,hi_x=self.fft_range or extent
        if hi_x>extent[1] or lo_x<extent[0] or hi_x<=lo_x:lo_x,hi_x=extent;self.fft_range=None
        self.fft_bounds=(left,right,lo_x,hi_x)
        mask=(coords>=lo_x)&(coords<=hi_x); freq=f[start:][mask]; visible_amp=amp[start:][mask]
        if view=='Waterfall':
            if getattr(self,'fft_history_key',None)!=(n,fs,self.fft_window.get(),self.fft_dc.get(),vref,st['generation']):self.fft_history=[];self.fft_history_data=None
            self.fft_history_key=(n,fs,self.fft_window.get(),self.fft_dc.get(),vref,st['generation'])
            if getattr(self,'fft_history_data',None) is not data:
                self.fft_history_data=data; self.fft_history.append(20*np.log10(np.maximum(a/(vref/2),1e-12)));self.fft_history=self.fft_history[-60:]
            # Fixed -100..0 dBFS color map; latest row at top. Frequency linear.
            cols=min(350,max(1,int(width))); rows=len(self.fft_history); img=np.zeros((rows,cols,3),dtype=np.uint8); i0=max(0,int(np.searchsorted(f,lo_x))); i1=min(len(f),max(i0+1,int(np.searchsorted(f,hi_x,side='right')))); i0=min(i0,len(f)-1)
            for i,spec in enumerate(reversed(self.fft_history)):
                spec=spec[i0:i1]; bins=np.linspace(0,len(spec),cols+1).astype(int); levels=np.array([max(spec[l:max(l+1,r)]) for l,r in zip(bins[:-1],bins[1:])]);z=np.clip((levels+100)/100,0,1)
                img[i,:,0]=(255*z**2).astype(np.uint8);img[i,:,1]=(230*z).astype(np.uint8);img[i,:,2]=(100+100*z*(1-z)).astype(np.uint8)
            iy=np.minimum(rows-1,np.arange(height)*rows//height);ix=np.minimum(cols-1,np.arange(width)*cols//width); rgb=img[iy[:,None],ix[None,:]]
            ppm=f'P6\n{width} {height}\n255\n'.encode()+rgb.tobytes();self.fft_image=tk.PhotoImage(data=ppm,format='PPM');c.create_image(left,top,anchor='nw',image=self.fft_image)
            c.create_text(left,bottom+12,anchor='w',fill=MUTED,text=eng(lo_x,'Hz')+' · snapshots · -100…0 dBFS');c.create_text(right,bottom+12,anchor='e',fill=MUTED,text=eng(hi_x,'Hz'));self.fft_visible=None;return
        xx=(coords[mask]-lo_x)/(hi_x-lo_x); self.fft_visible=(freq,visible_amp,scale)
        lo=-120 if scale.startswith('dB') else 0; hi=max(lo+1,math.ceil(float(np.max(amp))/10)*10) if scale.startswith('dB') else max(.001,float(np.max(amp))*1.05)
        if scale.startswith('dB'):hi=max(0,hi)
        for j in range(5):
            y=top+j*height/4; val=hi-j*(hi-lo)/4;c.create_line(left,y,right,y,fill=GRID);c.create_text(left-4,y,anchor='e',fill=MUTED,text=f'{val:.3g}')
        for j in range(6):
            x=left+j*width/5;v=10**(lo_x+(hi_x-lo_x)*j/5) if log else lo_x+(hi_x-lo_x)*j/5;c.create_line(x,top,x,bottom,fill=GRID);c.create_text(x,bottom+12,fill=MUTED,text=eng(v,'Hz'))
        # Max per pixel column preserves narrow peaks.
        xp=np.clip((xx*width).astype(int),0,width); yp=np.full(width+1,-np.inf);np.maximum.at(yp,xp,visible_amp);good=np.isfinite(yp)
        xs=np.nonzero(good)[0];ys=np.clip((hi-yp[good])/(hi-lo),0,1)*height+top
        points=np.column_stack((xs+left,ys)).ravel().tolist()
        if len(points)>=4:c.create_line(*points,fill=AMBER,width=1.3)
        c.create_text(right,top,anchor='ne',fill=FG,text=scale)

    def close(self):
        self.closing=True;self.disconnect()


def canvas_svg(c,path):
    from xml.sax.saxutils import escape
    w,h=c.winfo_width(),c.winfo_height(); lines=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',f'<rect width="100%" height="100%" fill="{c.cget("bg")}"/>']
    for i in c.find_all():
        typ=c.type(i); a=c.coords(i)
        if typ=='image':
            import base64
            name=c.itemcget(i,'image');raw=c.tk.call(name,'data','-format','png')
            encoded=base64.b64encode(raw).decode() if isinstance(raw,bytes) and raw.startswith(b'\x89PNG') else raw.decode() if isinstance(raw,bytes) else str(raw)
            lines.append(f'<image x="{a[0]}" y="{a[1]}" width="{c.tk.call("image","width",name)}" height="{c.tk.call("image","height",name)}" href="data:image/png;base64,{encoded}"/>');continue
        fill=c.itemcget(i,'fill') or 'none' 
        if typ in ('line','polygon'):
            pts=' '.join(f'{a[j]:.2f},{a[j+1]:.2f}' for j in range(0,len(a),2))
            if typ=='line':
                dash=c.itemcget(i,'dash'); ds=f' stroke-dasharray="{dash}"' if dash else ''
                lines.append(f'<polyline points="{pts}" fill="none" stroke="{fill}" stroke-width="{c.itemcget(i,"width")}"{ds}/>')
            else: lines.append(f'<polygon points="{pts}" fill="{fill}"/>')
        elif typ=='rectangle': lines.append(f'<rect x="{a[0]}" y="{a[1]}" width="{a[2]-a[0]}" height="{a[3]-a[1]}" fill="{fill}" stroke="{c.itemcget(i,"outline") or "none"}"/>')
        elif typ=='oval': lines.append(f'<ellipse cx="{(a[0]+a[2])/2}" cy="{(a[1]+a[3])/2}" rx="{(a[2]-a[0])/2}" ry="{(a[3]-a[1])/2}" fill="{fill}"/>')
        elif typ=='text':
            anchor=c.itemcget(i,'anchor'); align='start' if 'w' in anchor else 'end' if 'e' in anchor and anchor!='center' else 'middle'
            lines.append(f'<text x="{a[0]}" y="{a[1]+3}" text-anchor="{align}" font-family="monospace" font-size="11" fill="{fill}">{escape(c.itemcget(i,"text"))}</text>')
    path.write_text('\n'.join(lines+['</svg>']),encoding='utf-8')


def self_test():
    """Hardware-free regression tests; run with --self-test."""
    import tempfile
    import unittest
    class Tests(unittest.TestCase):
        def test_constant(self):
            raw=decode_for(struct.pack('<HB',4095,0)*16)
            self.assertEqual(raw,struct.pack('<H',4095)*1024)
        def test_for(self):
            a=list(range(64)); packed=sum(v<<(6*i) for i,v in enumerate(a)).to_bytes(48,'little')
            self.assertEqual(decode_for((struct.pack('<HB',1000,6)+packed)*16),struct.pack('<64H',*[1000+v for v in a])*16)
        def test_delta(self):
            packed=sum(2<<(2*i) for i in range(63)).to_bytes(16,'little')
            self.assertEqual(decode_for((struct.pack('<HB',1000,130)+packed)*16),struct.pack('<64H',*range(1000,1064))*16)
        def test_reject_bad_codec(self):
            with self.assertRaises(ValueError): decode_for(struct.pack('<HB',4096,0)*16)
            with self.assertRaises(ValueError): decode_rle(b'\x00\x00\x01')
            with self.assertRaises(ValueError): decode_for(struct.pack('<HB',1,128)*16)
        def test_rle(self):
            p=struct.pack('<HB',1024,0x55)+struct.pack('<HB',1024,0xff)
            self.assertEqual(decode_rle(p),b'\x55'*1024+b'\xff'*1024)
            self.assertEqual(unpack_samples(b'\x81','digital').tolist(),[1,0,0,0,0,0,0,1])
        def test_record_digital_archive(self):
            with tempfile.TemporaryDirectory() as td:
                p=Path(td)/'digital.g474';r=Recorder(p,'digital',1700,3.3,0,lambda **kw:None)
                self.assertTrue(r.offer(b'\x81'*2048));r.finish(True,'Normal stop');r.thread.join(3)
                c=Capture(p);self.assertEqual(c.count,16384);self.assertEqual(c.read(0,8).tolist(),[1,0,0,0,0,0,0,1]);self.assertEqual(len(list(Path(td).iterdir())),1)
        def test_ring(self):
            ring=Ring(5,np.uint16); ring.append(np.arange(4)); ring.append(np.arange(4,8)); np.testing.assert_array_equal(ring.read(3,8),np.arange(3,8))
            with self.assertRaises(ValueError): ring.read(2,8)
        def test_single_cross_block(self):
            traces=[]; e=ScopeEngine('digital',1000,traces.append); cfg=Settings(span=.006,trigger='Single',pre=.33)
            self.assertFalse(e.feed(np.zeros(4,dtype=np.uint8),cfg)); self.assertTrue(e.feed(np.ones(6,dtype=np.uint8),cfg))
            t=traces[-1]; self.assertEqual(t.first,2); self.assertEqual(t.anchor,2); np.testing.assert_array_equal(t.y,[0,0,1,1,1,1,1])
        def test_falling(self):
            traces=[]; e=ScopeEngine('digital',1000,traces.append); cfg=Settings(span=.004,trigger='Single',slope='Falling',pre=.5)
            self.assertTrue(e.feed(np.array([1,1,1,0,0,0,0]),cfg)); np.testing.assert_array_equal(traces[-1].y,[1,1,0,0,0])
        def test_average_distinct(self):
            traces=[]; now=[0.]; e=ScopeEngine('analog',1000,traces.append,lambda:now[0]); cfg=Settings(span=.004,trigger='Normal',average=2,pre=.25)
            e.feed(np.array([100,100,2500,2600,2700,2800,100,100]),cfg); now[0]+=.1
            e.feed(np.array([200,200,2700,2800,2900,3000,200,200]),cfg)
            self.assertEqual(traces[-1].averages,2); np.testing.assert_array_equal(traces[-1].y,[150,2600,2700,2800,2900]); self.assertGreater(traces[-1].first,traces[-2].first)
        def test_auto_fallback_normal_wait(self):
            for mode in ('Auto','Normal'):
                traces=[]; now=[0.]; e=ScopeEngine('digital',1000,traces.append,lambda:now[0]); cfg=Settings(span=.004,trigger=mode)
                e.feed(np.zeros(10),cfg); now[0]=.5; e.feed(np.zeros(10),cfg)
                self.assertEqual(traces[-1] is not None,mode=='Auto')
                if mode=='Auto': self.assertFalse(traces[-1].triggered)
        def test_envelope_and_metrics(self):
            a=np.zeros(10000); a[5432]=4095; _,mn,mx=envelope(a,100); self.assertEqual(mx.max(),4095)
            y=np.tile([0,0,0,0,0,1,1,1,1,1],10); m=measurement(y,1000,'digital',3.3)
            self.assertEqual(m['freq'],100); self.assertEqual(m['duty'],50)
        def test_record_clean_and_overrun(self):
            with tempfile.TemporaryDirectory() as td:
                for clean in (True,False):
                    p=Path(td)/str(clean); result=[]; r=Recorder(p,'analog',340,3.3,1024,lambda **kw:result.append(kw))
                    self.assertTrue(r.offer(b'\x01\x00'*1024)); r.finish(clean,'Normal stop' if clean else 'USB queue overrun'); r.thread.join(3)
                    self.assertFalse(r.thread.is_alive()); self.assertEqual(Capture(p).read(0,1024).tobytes(),b'\x01\x00'*1024)
                    m=Capture(p).meta; self.assertEqual(m['clean'],clean); self.assertEqual(m['sample_count'],1024)
                    self.assertEqual(result[-1]['rec_state'],'OFF' if clean else 'ERROR')
        def test_restart_after_overrun(self):
            class EndDevice:
                def __init__(self, code): self.code=code; self.rx=queue.Queue()
                def request(self, cmd, arg=0):
                    self.expected=arg; return START,0,arg,b''
                def receive(self, wake=None): return END,0,self.code,b''
            s=Shared()
            for mode,code,state in [('analog',3,'OVERRUN'),('digital',0,'STOPPED')]:
                d=EndDevice(code)
                Acquisition(s,'',1e5,1e5,threading.Event(),device_get=lambda:d,input_mode=mode).run()
                self.assertEqual(s.get()['state'],state)
                self.assertEqual(s.get()['mode'],mode)
                if code: self.assertIn('USB queue overrun',s.get()['detail'])
        def test_divider(self):
            self.assertEqual(divider(17e6,'digital'),10); self.assertEqual(divider(2e6,'analog'),85)
            with self.assertRaises(ValueError): divider(3e6,'analog')
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(Tests)
    return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1


def main():
    p=argparse.ArgumentParser(description=f'{APP_NAME} {VERSION} — USB signal analysis and generation')
    p.add_argument('--version',action='version',version=f'{APP_NAME} {VERSION}')
    p.add_argument('--port',help='serial device; auto-detect STM32 USB CDC where possible')
    p.add_argument('--digital-rate',type=float,default=6e6)
    p.add_argument('--analog-rate',type=float,default=450e3)
    p.add_argument('--self-test',action='store_true',help='run hardware-free regression tests')
    args=p.parse_args()
    if args.self_test: return self_test()
    try: divider(args.digital_rate,'digital'); divider(args.analog_rate,'analog')
    except ValueError as e: p.error(str(e))
    root=tk.Tk(); app=ScopeApp(root,args); root.mainloop(); return 0


if __name__=='__main__':
    raise SystemExit(main())
