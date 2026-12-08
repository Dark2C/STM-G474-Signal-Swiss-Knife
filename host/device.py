"""One serial connection; single reader, serialized request/reply, independent RX queue."""
from __future__ import annotations
import queue
import struct
import threading
import time
import numpy as np
from signal_tools import encode_for, rate_divider

HEADER=struct.Struct('<4sIIII')
START,DATA,END,REJECT,INFO,DATA_RLE,DATA_FOR=range(1,8)
CMD_INFO,CMD_RUN,CMD_STOP=0x100,0x101,0x102
CONFIG,OUT_DATA,OUT_START,OUT_STOP,OUT_RATE,STOP_ALL,STATUS,ABORT,CREDIT=range(0x110,0x119)
ACK,NACK,OUT_EVENT,STATUS_REPLY=range(0x200,0x204)
FAULTS={1:"DMA transfer error",2:"DAC DMA underrun",3:"DMA boundary interrupt missed",4:"Stream underrun: USB/host refill too slow"}

def fault_text(status):
    code=(status>>24)&255
    return FAULTS.get(code,f"Unknown DAC fault ({code})")

ERRORS={1:'invalid length',2:'invalid flags or unsupported command',3:'busy',4:'out of range',5:'bad sequence',6:'bad codec',7:'not ready',8:'no stream credit'}

class Device:
    def __init__(self, path, port=None):
        self.path=path
        if port is None:
            import os,serial
            opts=dict(baudrate=115200, timeout=.05, write_timeout=1)
            if os.name=='posix': opts['exclusive']=True
            port=serial.Serial(path,**opts)
        self.port=port; self.dead=threading.Event(); self.lock=threading.Lock(); self.state_lock=threading.Lock()
        self.seq=0; self.pending=None; self.rx=queue.Queue(256); self.error=None; self.status=0; self.capacity=0
        self.reader=threading.Thread(target=self._read,daemon=True); self.reader.start()
        try:
            _,_,caps,_=self.request(CMD_INFO)
            self.capacity=caps&65535; self.stream_capacity=caps>>16
            if not self.capacity or not self.stream_capacity: raise ValueError('Flash matching 1.0 firmware (missing stream capacity)')
            # Never inherit an output loop from a previous host. Drain any old RX.
            self.request(STOP_ALL)
            deadline=time.monotonic()+2
            while True:
                self.status=self.request(STATUS)[2]
                while not self.rx.empty(): self.rx.get_nowait()
                if (self.status>>8)&255==0:break
                if time.monotonic()>deadline:raise TimeoutError('Previous acquisition did not drain; reset board')
                time.sleep(.025)
        except Exception:
            self.close(); raise
        self.heartbeat=threading.Thread(target=self._heartbeat,daemon=True); self.heartbeat.start()

    def _fail(self,exc):
        self.error=str(exc); self.dead.set()
        with self.state_lock:
            if self.pending:
                try:self.pending[2].put_nowait(exc)
                except queue.Full:pass
        try:self.port.close()
        except Exception:pass

    def _read(self):
        buf=bytearray()
        try:
            while not self.dead.is_set():
                b=self.port.read(max(1,min(65536,self.port.in_waiting)))
                if not b: continue
                buf.extend(b); pos=0
                while len(buf)-pos>=HEADER.size:
                    magic,k,seq,arg,n=HEADER.unpack_from(buf,pos)
                    if magic!=b'G4S1': raise ValueError('G4S1 required; flash matching 1.0 firmware')
                    valid=(n==2048 if k==DATA else 3<=n<=1536 and n%3==0 if k==DATA_RLE else 48<=n<=1584 and (n-48)%8==0 if k==DATA_FOR else n==0 and k in (START,END,REJECT,INFO,ACK,NACK,OUT_EVENT,STATUS_REPLY))
                    if not valid: raise ValueError('Invalid G4S1 frame')
                    if len(buf)-pos<HEADER.size+n:break
                    p=bytes(buf[pos+HEADER.size:pos+HEADER.size+n]);pos+=HEADER.size+n
                    frame=(k,seq,arg,p)
                    if k in (DATA,DATA_RLE,DATA_FOR,END):
                        try:self.rx.put_nowait(frame)
                        except queue.Full:raise RuntimeError('Host RX queue overrun; acquisition aborted')
                    elif k==OUT_EVENT:self.status=arg
                    else:
                        with self.state_lock:
                            pending=self.pending
                            if pending and ((k==START and pending[0]==CMD_RUN) or (k!=START and seq==pending[1])):
                                pending[2].put_nowait(frame)
                            else:raise ValueError('Unexpected control response')
                if pos: del buf[:pos]
        except Exception as e:
            if not self.dead.is_set(): self._fail(e)

    def request(self,k,arg=0,payload=b'',timeout=4):
        with self.lock:
            if self.dead.is_set():raise OSError(self.error or 'Device disconnected')
            self.seq=(self.seq+1)&0xffffffff; seq=self.seq; q=queue.Queue(1)
            with self.state_lock:self.pending=(k,seq,q)
            try:
                packet=HEADER.pack(b'G4S1',k,seq,arg,len(payload))+payload
                if self.port.write(packet)!=len(packet):raise OSError('Incomplete USB write')
                try:r=q.get(timeout=timeout)
                except queue.Empty:raise TimeoutError('No G4S1 reply; flash 1.0 firmware or reset board')
                if isinstance(r,Exception):raise r
                if r[0]==NACK:raise Rejected(ERRORS.get(r[2],f'error {r[2]}'),r[2])
                expected={CMD_INFO:INFO,CMD_RUN:START,STATUS:STATUS_REPLY}.get(k,ACK)
                if r[0]!=expected:raise ValueError('Unexpected response kind')
                return r
            except Rejected:raise
            except Exception as e:self._fail(e);raise
            finally:
                with self.state_lock:self.pending=None

    def _heartbeat(self):
        while not self.dead.wait(1):
            try:self.status=self.request(STATUS)[2]
            except Exception as e:
                if not self.dead.is_set():self._fail(e)
                return

    def receive(self, wake=None):
        deadline=time.monotonic()+6
        while time.monotonic()<deadline:
            if self.dead.is_set():raise OSError(self.error or 'Disconnected')
            if wake is not None and wake.is_set():return None
            try:return self.rx.get(timeout=.1)
            except queue.Empty:pass
        raise TimeoutError('Acquisition receive timeout')

    def upload(self, samples, rate, loop, cancel=None):
        n=len(samples)
        if not 1<=n<=self.capacity:raise ValueError('Recording exceeds resident output capacity')
        # Config ACK echoes request sequence, used as transfer ID.
        _,tid,div,_=self.request(CONFIG,payload=struct.pack('<III',rate,n,int(loop)))
        try:
            for i in range(0,n,1024):
                if cancel and cancel.is_set():raise InterruptedError('Output upload cancelled')
                a=samples[i:i+1024]; p=struct.pack('<III',tid,i,len(a))+encode_for(a)
                if self.request(OUT_DATA,payload=p)[2]!=i+len(a):raise ValueError('Incorrect upload offset ACK')
            if cancel and cancel.is_set():raise InterruptedError('Output upload cancelled')
            self.request(OUT_START,tid); return div,tid
        except Exception:
            if not self.dead.is_set():
                try:self.request(ABORT,tid)
                except Exception:pass
            raise

    def stream(self,source,rate,loop,cancel=None,progress=None):
        """Bounded replay: shared capture SRAM ring; no retransmit except no-credit.
        Returns on DONE or cancellation. For LOOP, the host supplies continuous blocks.
        """
        n=len(source)
        if not n or (not loop and n>0xffffffff-self.stream_capacity):raise ValueError('Invalid streamed replay length')
        self.status=self.request(STATUS)[2]
        if self.status>>8&255:raise Rejected('Stop acquisition before streamed output',3)
        rate_divider(rate)
        _,tid,div,_=self.request(CONFIG,payload=struct.pack('<III',rate,0 if loop else n,2|int(loop)))
        sent=0; pos=0; started=False; last_report=0; credit=0
        poll_delay=min(.002,max(.0002,(self.stream_capacity/2)/(170000000/div)/32))
        def cancelled():return cancel is not None and cancel.is_set()
        def read(index,count):return source.read(index,count) if hasattr(source,'read') else source[index:index+count]
        def status():
            value=self.request(STATUS)[2]; self.status=value; return value&255
        def check():
            if cancelled():raise InterruptedError('Stream stopped')
        def notify(text):
            if progress:progress(text)
        try:
            while loop or sent<n:
                check()
                size=1024 if loop else min(1024,n-sent)
                if loop and pos+size>n:
                    parts=[]; remaining=size; cursor=pos
                    # Tiny cyclic sequences avoid thousands of disk reads.
                    if n<=1024:
                        table=read(0,n); block=table[(np.arange(size)+pos)%n]
                    else:
                        while remaining:
                            k=min(remaining,n-cursor);parts.append(read(cursor,k));remaining-=k;cursor=(cursor+k)%n
                        block=np.concatenate(parts)
                else:block=read(pos,size)
                payload=struct.pack('<III',tid,sent&0xffffffff,size)+encode_for(block)
                while True:
                    check()
                    if started and credit<size:
                        reply=self.request(CREDIT)[2]
                        credit=reply&65535; st=(reply>>16)&255
                        if st==5:raise RuntimeError(fault_text(reply))
                        if st!=3:raise InterruptedError('Stream stopped by device')
                        if credit<size:
                            if cancel is not None:cancel.wait(poll_delay)
                            else:time.sleep(poll_delay)
                            continue
                    try:r=self.request(OUT_DATA,payload=payload)
                    except Rejected as e:
                        if e.code==8 and started:
                            credit=0;continue
                        raise
                    break
                if started:credit-=size
                sent+=size;pos=(pos+size)%n if loop else sent
                if r[2]!=(sent&0xffffffff):raise ValueError('Incorrect streamed offset ACK')
                if not started and (sent>=self.stream_capacity or (not loop and sent==n)):
                    check();self.request(OUT_START,tid);started=True
                    notify(f'Streaming · {170000000/div:g} S/s · '+('loop' if loop else 'one-shot'))
                if started and time.monotonic()-last_report>=.5:
                    notify(f'Streaming · {sent:,} samples queued · {170000000/div:g} S/s');last_report=time.monotonic()
            notify('All samples queued · draining DAC')
            while True:
                check();st=status()
                if st==4:return div,tid
                if st==5:raise RuntimeError(fault_text(self.status))
                if st!=3:raise InterruptedError('Stream stopped by device')
                if cancel is not None:cancel.wait(.05)
                else:time.sleep(.05)
        except Exception as original:
            if not self.dead.is_set():
                # Preserve a device fault for diagnosis; otherwise invalidate stream.
                try:current=status()
                except Exception:current=None
                if current==5:raise RuntimeError(fault_text(self.status)) from original
                if current==0 and not isinstance(original,InterruptedError):raise InterruptedError('Stream stopped by device') from original
                if current!=0:
                    try:self.request(ABORT,tid);status()
                    except Exception:pass
            raise

    def close(self):
        self.dead.set()
        try:self.port.close()
        except Exception:pass
        if threading.current_thread()!=self.reader:self.reader.join(timeout=.5)

class Rejected(ValueError):
    def __init__(self,message,code=None):super().__init__(message);self.code=code
