#!/usr/bin/env python3
"""Pure offline mapping: hardware named position samples -> model qpos.

This module never communicates with motors. A JSONL replay or a caller's
read-only subscriber may feed dictionaries in ROS JointState name/position form.
"""
from pathlib import Path
import json
import math
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[1]

class PoseMapper:
    def __init__(self,model,config=None,allow_uncalibrated=False):
        self.model=model
        self.config=json.loads(Path(config or ROOT/'config/joint_mapping.json').read_text())
        self.allow_uncalibrated=allow_uncalibrated
        self.entries={e['source_name']:e for e in self.config['joints']}
        if len(self.entries)!=len(self.config['joints']):raise ValueError('Duplicate source_name in joint mapping')
        targets=[e['model_joint'] for e in self.config['joints']]
        if len(set(targets))!=len(targets):raise ValueError('Multiple source joints map to the same model joint')
        self.index={model.joint(i).name:int(model.jnt_qposadr[i]) for i in range(model.njnt)}
        self.mimics=json.loads((ROOT/'config/hand_mimic.json').read_text())
        slaves={e['joint'] for e in self.mimics}
        for e in self.config['joints']:
            if e['model_joint'] not in self.index:raise ValueError('Unknown model joint '+e['model_joint'])
            if e['model_joint'] in slaves:raise ValueError('Map active hand joints, not mimic followers: '+e['model_joint'])

    def convert_value(self,e,value):
        if not isinstance(value,(float,int)) or isinstance(value,bool) or not math.isfinite(value):
            raise ValueError('Non-finite / non-numeric input for '+e['source_name'])
        if not e['calibrated'] and not self.allow_uncalibrated:
            raise ValueError('Uncalibrated joint '+e['source_name']+'; calibrate mapping or explicitly use --allow-uncalibrated for preview')
        unit=e['source_unit'];model_unit=e['model_unit']
        if model_unit=='rad' and unit in ['rad','deg']:
            scale=1. if unit=='rad' else math.pi/180
        elif model_unit=='m' and unit in ['m','mm']:
            scale=1. if unit=='m' else .001
        elif unit=='encoder_counts':
            cpr=e.get('counts_per_output_revolution')
            if cpr is None or not math.isfinite(cpr) or cpr<=0 or model_unit!='rad':
                raise ValueError('Valid counts_per_output_revolution required for '+e['source_name'])
            scale=2*math.pi/cpr
        elif unit=='raw':
            scale=e.get('scale_to_model_unit')
            if scale is None or not math.isfinite(scale) or scale==0:
                raise ValueError('Measured raw-to-model scale required for '+e['source_name'])
        else:raise ValueError(f'Incompatible units: {unit} -> {model_unit}; RPM is velocity, not joint position')
        sign=e['sign'];zero=e['source_reference'];ref=e['model_reference']
        if sign not in [-1,1] or not all(math.isfinite(v) for v in [zero,ref]):raise ValueError('Invalid calibration constants')
        q=sign*scale*(value-zero)+ref
        if not math.isfinite(q):raise ValueError('Non-finite converted position')
        return q

    def apply(self,data,sample):
        names=sample.get('name');positions=sample.get('position')
        if not isinstance(names,list) or not isinstance(positions,list) or len(names)!=len(positions):
            raise ValueError('Sample must contain equally sized name and position lists')
        if len(set(names))!=len(names):raise ValueError('Duplicate joint names in sample')
        updates={};ignored=[]
        for name,value in zip(names,positions):
            e=self.entries.get(name)
            if e is None:
                if name in self.config.get('ignore_source_names',[]):ignored.append(name);continue
                raise ValueError('Unmapped input joint '+name+'; add explicit mapping or ignore_source_names entry')
            updates[self.index[e['model_joint']]]=self.convert_value(e,value)
        base_update=None
        if 'base_pose' in sample:
            b=sample['base_pose'];jid=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_JOINT,'floating_base_joint')
            if jid<0:raise ValueError('base_pose requires scene_floating.xml')
            xyz=np.array(b['xyz'],dtype=float);q=np.array(b['quaternion_wxyz'],dtype=float)
            if xyz.shape!=(3,) or q.shape!=(4,) or not np.all(np.isfinite(np.r_[xyz,q])) or np.linalg.norm(q)<1e-12:
                raise ValueError('Invalid base_pose; quaternion convention is w x y z')
            base_update=(int(self.model.jnt_qposadr[jid]),np.r_[xyz,q/np.linalg.norm(q)])
        # Atomic application: a failed sample must not partially alter the pose.
        for adr,value in updates.items():data.qpos[adr]=value
        if base_update is not None:
            adr,value=base_update;data.qpos[adr:adr+7]=value
        self.apply_mimic(data)
        data.qvel[:]=0
        mujoco.mj_forward(self.model,data)
        missing=sorted(set(self.entries)-set(names))
        return dict(updated=len(updates),held_previous=missing,ignored=ignored)

    def apply_mimic(self,data):
        for m in self.mimics:
            data.qpos[self.index[m['joint']]]=m['multiplier']*data.qpos[self.index[m['source']]]+m['offset']

