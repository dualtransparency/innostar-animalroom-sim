#!/usr/bin/env python3
"""Offline named-position JSONL replay; never publishes or commands hardware."""
from pathlib import Path
import argparse
import json
import time
import mujoco
from pose_mapping import PoseMapper
ROOT=Path(__file__).resolve().parents[1]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('input',type=Path)
    ap.add_argument('--mapping',type=Path,default=ROOT/'config/joint_mapping.json')
    ap.add_argument('--model',type=Path,default=ROOT/'mujoco/scene.xml')
    ap.add_argument('--allow-uncalibrated',action='store_true')
    ap.add_argument('--headless',action='store_true')
    ap.add_argument('--output',type=Path,help='Write validated mapped poses as JSONL')
    ap.add_argument('--speed',type=float,default=1.)
    a=ap.parse_args()
    if a.speed<=0:ap.error('--speed must be positive')
    model=mujoco.MjModel.from_xml_path(str(a.model.resolve()));data=mujoco.MjData(model)
    mapper=PoseMapper(model,a.mapping,a.allow_uncalibrated)
    samples=[json.loads(line) for line in a.input.read_text().splitlines() if line.strip()]
    if not samples:raise ValueError('Input contains no samples')
    viewer=None;output=a.output.open('w') if a.output else None
    if not a.headless:
        from mujoco import viewer as mjviewer
        viewer=mjviewer.launch_passive(model,data)
        viewer.cam.lookat[:]=[0,0,.9];viewer.cam.distance=2.8;viewer.cam.azimuth=140;viewer.cam.elevation=-12
        viewer.opt.geomgroup[3]=0
    count=0;last=None;start=time.monotonic();t0=float(samples[0].get('timestamp',0.))
    try:
        for i,sample in enumerate(samples):
            if viewer is not None:
                if not viewer.is_running():break
                target=start+(float(sample.get('timestamp',t0+i/30))-t0)/a.speed
                while time.monotonic()<target and viewer.is_running():
                    viewer.sync();time.sleep(min(.02,max(0,target-time.monotonic())))
            last=mapper.apply(data,sample);count+=1
            if output:
                positions={name:float(data.qpos[adr]) for name,adr in mapper.index.items() if name!='floating_base_joint'}
                output.write(json.dumps(dict(timestamp=sample.get('timestamp'),positions=positions,report=last))+'\n')
            if viewer is not None:viewer.sync()
        print(json.dumps(dict(frames=count,last_report=last,hardware_communication=False),indent=2))
        if viewer is not None:
            print('Replay complete; final pose retained. Close the MuJoCo window to exit.')
            while viewer.is_running():viewer.sync();time.sleep(.03)
    finally:
        if output:output.close()
        if viewer:viewer.close()

if __name__=='__main__':main()
