#!/usr/bin/env python3
"""Joint sliders drive forward kinematics only; no dynamics or hardware control."""
from pathlib import Path
import json
import time
import tkinter as tk
from tkinter import ttk
import mujoco
import mujoco.viewer
from pose_mapping import PoseMapper
ROOT=Path(__file__).resolve().parents[1]

def main():
    m=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/scene.xml'));d=mujoco.MjData(m)
    mapper=PoseMapper(m,allow_uncalibrated=True);mujoco.mj_forward(m,d)
    ui=tk.Tk();ui.title('Original robot | CAD reference pose | offline');ui.geometry('510x780+40+70')
    ttk.Label(ui,text='OFFLINE KINEMATIC PREVIEW\n0 = CAD pose; real encoder calibration is pending.',padding=10).pack()
    tabs=ttk.Notebook(ui);tabs.pack(fill='both',expand=True)
    groups={name:ttk.Frame(tabs) for name in ['Left arm','Right arm','Base + lift','Left O6','Right O6']}
    for name,frame in groups.items():tabs.add(frame,text=name)
    sliders={}
    def apply(*_):
        for name,var in sliders.items():d.qpos[mapper.index[name]]=var.get()
        mapper.apply_mimic(d);d.qvel[:]=0;mujoco.mj_forward(m,d)
    for row in mapper.config['joints']:
        name=row['model_joint'];j=m.joint(name);jid=j.id
        group='Left O6' if name.startswith('lh_') else 'Right O6' if name.startswith('rh_') else 'Left arm' if name.startswith('openarm_left') else 'Right arm' if name.startswith('openarm_right') else 'Base + lift'
        low,high=m.jnt_range[jid] if m.jnt_limited[jid] else (-3.14159,3.14159)
        frame=groups[group];var=tk.DoubleVar(value=0);sliders[name]=var
        tk.Label(frame,text=name,anchor='w',font=('DejaVu Sans',8)).pack(fill='x',padx=8)
        tk.Scale(frame,from_=float(low),to=float(high),resolution=.001,orient='horizontal',variable=var,command=apply,length=450,showvalue=True,width=9,sliderlength=14,borderwidth=0,highlightthickness=0,font=('DejaVu Sans',8)).pack(fill='x',padx=8)
    def reset():
        for v in sliders.values():v.set(0)
        apply()
    ttk.Button(ui,text='Reset to original CAD reference',command=reset).pack(fill='x',padx=10,pady=5)
    visible=tk.BooleanVar(value=True)
    def shells():
        for i in range(m.ngeom):
            if 'original_shell' in (m.geom(i).name or ''):m.geom_rgba[i,3]=1 if visible.get() else 0
    ttk.Checkbutton(ui,text='Show original covers (hide to inspect mechanisms)',variable=visible,command=shells).pack(pady=4)
    opened=True
    def close():
        nonlocal opened
        opened=False
    ui.protocol('WM_DELETE_WINDOW',close)
    with mujoco.viewer.launch_passive(m,d) as viewer:
        viewer.cam.lookat[:]=[0,0,.89];viewer.cam.distance=2.65;viewer.cam.azimuth=140;viewer.cam.elevation=-12
        viewer.opt.geomgroup[3]=0
        while opened and viewer.is_running():
            ui.update();viewer.sync();time.sleep(.02)
    ui.destroy()

if __name__=='__main__':main()
