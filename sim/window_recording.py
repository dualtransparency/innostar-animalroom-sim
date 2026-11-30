"""Application-framebuffer-only recording; never captures the user's desktop."""
from datetime import datetime
import json, math, time
from pathlib import Path
import numpy as np
from PIL import Image

class WindowRecording:
    def __init__(self, folder, fps=10):
        self.folder=Path(folder);self.fps=fps;self.writer=None;self.path=None
        self.frames=0;self.size=None;self.last=None;self.samples=[];self.error=None
    @property
    def active(self):return self.writer is not None
    def start(self, now=None):
        import imageio.v2 as imageio
        self.folder.mkdir(parents=True,exist_ok=True)
        self.path=self.folder/('ui_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.mp4')
        self.writer=imageio.get_writer(str(self.path),fps=self.fps,codec='libx264',quality=7,macro_block_size=2)
        self.started=time.monotonic() if now is None else now
        self.frames=0;self.size=None;self.last=None;self.samples=[];self.error=None
    def due(self, now):return self.active and int((now-self.started)*self.fps)>=self.frames
    def append(self, rgb, sim_time, now=None):
        now=time.monotonic() if now is None else now
        if not self.active:return
        if self.size is None:
            h,w=rgb.shape[:2];ratio=min(1.,1600/w,1000/h)
            self.size=(max(2,int(w*ratio)//2*2),max(2,int(h*ratio)//2*2))
        # Fixed output size across window resizes; letterbox instead of distortion.
        image=Image.fromarray(rgb);image.thumbnail(self.size,Image.Resampling.BILINEAR)
        canvas=Image.new('RGB',self.size);canvas.paste(image,((self.size[0]-image.width)//2,(self.size[1]-image.height)//2))
        frame=np.asarray(canvas);desired=int(max(0,now-self.started)*self.fps)+1
        while self.frames<desired:
            self.writer.append_data(frame if self.frames==desired-1 or self.last is None else self.last);self.frames+=1
        self.last=frame
        self.samples.append(dict(wall_elapsed_s=now-self.started,simulation_time_s=float(sim_time),frame=self.frames-1))
    def stop(self):
        if not self.active:return self.path
        writer=self.writer;self.writer=None;writer.close()
        metadata=dict(kind='main_window_framebuffer',fps=self.fps,frames=self.frames,
            video_duration_s=self.frames/self.fps,size=self.size,clock='wall time; repeated frames during render stalls',
            samples=self.samples,complete_file=self.frames>0 and self.path.exists())
        self.path.with_suffix('.json').write_text(json.dumps(metadata,indent=2))
        return self.path if metadata['complete_file'] else None
