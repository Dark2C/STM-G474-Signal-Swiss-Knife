"""Exercise offline navigation and export in actual Tk under Xvfb."""
import argparse, tempfile, sys, time, types, zipfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
import tkinter as tk
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'host'))
import g474_scope as s
from capture import Capture, save_samples

def main():
    with tempfile.TemporaryDirectory() as td:
        d=Path(td);a=(np.arange(9000)%4096).astype(np.uint16);p=d/'in.g474';save_samples(p,a,'analog',10000,3.3)
        root=tk.Tk(); errors=[];root.report_callback_exception=lambda t,v,tb:errors.append(str(v))
        app=s.ScopeApp(root,argparse.Namespace(port=None,digital_rate=6e6,analog_rate=450e3))
        def pump():
            end=time.monotonic()+.12
            while time.monotonic()<end:root.update();time.sleep(.005)
        pump();app.open_offline(str(p));pump()
        assert app.last_draw[2]-app.last_draw[1]==9000
        old_cfg=app.s.get()['cfg'];app.zoom(-1,.5);pump();app.pan_step(1);pump()
        assert app.s.get()['cfg']==old_cfg
        tr,i0,i1,v=app.last_draw;expected=tr.y[i0:i1].copy();assert 0<len(expected)<len(a)
        with patch.object(s.filedialog,'asksaveasfilename',return_value=str(d/'visible.g474')):app.export_g474()
        cap=Capture(d/'visible.g474');np.testing.assert_array_equal(cap.read(0,cap.count),expected);assert cap.count==len(expected)
        with patch.object(s.filedialog,'asksaveasfilename',return_value=str(d/'visible.csv')):app.export_csv()
        for _ in range(100):
            pump()
            if 'Sweep CSV saved' in app.s.get()['rec_detail']:break
        csv=np.loadtxt(d/'visible.csv',delimiter=',',skiprows=1);np.testing.assert_array_equal(csv[:,2],expected)
        app.fft_view.set('Time + FFT');app.fft_size.set('1024');app.change_fft();pump()
        assert app.fft_visible is not None
        original=len(app.fft_visible[0]);app.export_target='fft';app.zoom_fft(-1,.5);pump();f,am,scale=app.fft_visible;assert 0<len(f)<original
        with patch.object(s.filedialog,'asksaveasfilename',return_value=str(d/'fft.csv')):app.export_csv()
        spec=np.loadtxt(d/'fft.csv',delimiter=',',skiprows=1);np.testing.assert_allclose(spec[:,0],f)
        app.fft_view.set('Waterfall');app.change_fft();pump()
        s.canvas_svg(app.fft_plot,d/'waterfall.svg');assert 'data:image/png;base64,' in (d/'waterfall.svg').read_text()
        app.fft_view.set('Time');app.change_fft();app.fit_time();pump();assert app.last_draw[2]-app.last_draw[1]==len(a)
        app.preview_output();expected=app.output_preview_data[0].copy()
        with patch.object(s.filedialog,'asksaveasfilename',return_value=str(d/'output.g474')):app.export_output_preview()
        c=Capture(d/'output.g474');np.testing.assert_array_equal(c.read(0,c.count),expected)
        app.out_path=str(p);app.out_source.set('Replay');app.out_transport.set('Auto');app.out_downsample.set('5');app.preview_output()
        samples,rate,clean=app.output_parameters();assert len(samples)==1800 and rate==2000 and clean
        assert '9,000 → 1,800' in app.out_plan.get() and 'Buffered' in app.out_plan.get()
        np.testing.assert_array_equal(samples,app.output_preview_data[0])
        with patch.object(s.filedialog,'asksaveasfilename',return_value=str(d/'downsampled.g474')):app.export_output_preview()
        c=Capture(d/'downsampled.g474');assert c.count==1800 and c.rate==2000;np.testing.assert_array_equal(c.read(0,c.count),samples)
        app.out_downsample.set('2');app.preview_output();source,rate,_=app.output_parameters()
        assert isinstance(source,s.ReplaySource) and len(source)==4500 and rate==5000
        assert 'Streamed' in app.out_plan.get() and len(app.output_preview_data[0])==1024
        app.out_source.set('Generator');app.preview_output();samples,rate,_=app.output_parameters()
        assert len(samples)==256 and rate==25600 and app.out_plan.get()==''
        app.live_source();pump();assert app.offline is None and app.s.get()['trace'] is None
        root.destroy();assert not errors,errors
    print('Tk navigation, visible G474/CSV/FFT CSV, waterfall SVG, output preview export OK')
if __name__=='__main__':main()
