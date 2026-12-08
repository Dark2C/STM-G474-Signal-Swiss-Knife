"""Tk smoke test using an injected serial peer; no hardware required."""
import argparse
import time
import numpy as np
import tkinter as tk
from test_signal_protocol import FakePort, dev, st, scope as s

class AnalogPort(FakePort):
    def write(self, packet):
        n=super().write(packet)
        _,kind,_,_,_=dev.HEADER.unpack_from(packet)
        if kind==dev.CMD_RUN:
            with self.lock:
                for i in range(12):
                    t=(np.arange(1024)+i*1024)/(s.CLOCK/(self.arg & ~s.ANALOG_FLAG))
                    a=np.rint(2048+1500*np.sin(2*np.pi*1000*t)).astype(np.uint16)
                    self.reply(dev.DATA_FOR,self.seq,self.arg,st.encode_for(a)); self.seq+=1
        return n

def main():
    root=tk.Tk(); errors=[]
    root.report_callback_exception=lambda t,v,tb:errors.append(str(v))
    app=s.ScopeApp(root,argparse.Namespace(port='test',digital_rate=6e6,analog_rate=450e3))
    app.device=dev.Device('test',AnalogPort())
    def pump_until(predicate,timeout=4):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            root.update()
            if predicate():return
            time.sleep(.01)
        raise AssertionError(f'GUI timeout: {app.s.get()["state"]}, {errors}')
    try:
        assert root.title()=='STM-G474 Signal Swiss Knife | 1.0'
        assert not app.running()
        assert not hasattr(app,'sourcebox')
        app.fft_size.set('1024');app.run()
        pump_until(lambda:app.s.get()['samples']>=12288)
        for view in ('Time + FFT','Waterfall','FFT'):
            app.fft_view.set(view);app.change_fft();app.fft_key=None
            pump_until(lambda:app.fft_key is not None)
            assert app.fft_plot.find_all()
            if view!='Waterfall':assert app.fft_visible is not None
        app.preview_output();assert app.output_preview_data is not None
        app.request_stop();pump_until(lambda:not app.running())
        assert app.s.get()['state']=='STOPPED'
        assert not errors,errors
    finally:
        app.close()
        try:pump_until(lambda:False,1)
        except (tk.TclError,AssertionError):pass
    print('Tk live USB/time+FFT/waterfall/FFT/preview/stop smoke test OK')

if __name__=='__main__':main()
