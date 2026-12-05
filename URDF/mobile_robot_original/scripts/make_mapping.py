#!/usr/bin/env python3
"""Create baseline templates (does not overwrite an edited mapping unless --force)."""
from pathlib import Path
import argparse
import json
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]

def create(force=False):
    path=ROOT/'config/joint_mapping.json'
    if path.exists() and not force:raise SystemExit('Mapping exists; preserving your calibration. Use --force only to reset it.')
    urdf=E.parse(ROOT/'urdf/mobile_robot_original.urdf').getroot();rows=[];catalog=[]
    for j in urdf.findall('joint'):
        if j.get('type')=='fixed':continue
        name=j.get('name');limit=j.find('limit');mimic=j.find('mimic')
        catalog.append(dict(name=name,type=j.get('type'),parent=j.find('parent').get('link'),child=j.find('child').get('link'),
            axis=[float(v) for v in j.find('axis').get('xyz').split()],
            limit=dict(limit.attrib),mimic=None if mimic is None else dict(mimic.attrib),
            limit_status='official O6 URDF' if name.startswith(('rh_','lh_')) else 'preview only - unmeasured'))
        if mimic is not None:continue
        unit='m' if j.get('type')=='prismatic' else 'rad'
        rows.append(dict(source_name=name,model_joint=name,source_unit=unit,model_unit=unit,
            source_reference=0.,model_reference=0.,sign=1,calibrated=False,
            counts_per_output_revolution=None,scale_to_model_unit=None,
            notes='Set source_reference to real reading at the model CAD reference pose; sign requires one-joint verification.'))
    content=dict(schema_version=1,formula='model = sign * unit_scale * (source - source_reference) + model_reference',
        units='SI, radian rotations / metre translations',
        input_contract='Named joint positions. O6 SDK 0..255 is raw, not radians. RPM is velocity, not position.',
        partial_samples='Unmentioned joints hold last state; initial state is CAD zero. Report held_previous to detect stale streams.',
        ignore_source_names=[],joints=rows)
    path.write_text(json.dumps(content,indent=2)+'\n')
    (ROOT/'reference/joint_catalog.json').write_text(json.dumps(catalog,indent=2)+'\n')
    # These are synthetic model-unit examples, deliberately labelled uncalibrated.
    names=[r['source_name'] for r in rows];values=[0.]*len(names)
    samples=[]
    for t in range(61):
        import math
        v=values.copy();s=math.sin(math.pi*t/60)**2
        for side in ['left','right']:
            v[names.index('openarm_'+side+'_joint4')]=(-1 if side=='left' else 1)*.60*s
            v[names.index('openarm_'+side+'_joint2')]=(-1 if side=='left' else 1)*.18*s
        v[names.index('lift_joint')]=-.10*s
        for wheel in ['front_left','front_right','rear_left','rear_right']:
            v[names.index(wheel+'_steer_joint')]=.25*s
            v[names.index(wheel+'_wheel_joint')]=1.5*s
        for hand in ['lh','rh']:
            for finger in ['index','middle','ring','pinky']:v[names.index(hand+'_'+finger+'_mcp_pitch')]=.7*s
        samples.append(dict(timestamp=t/30,name=names,position=v,synthetic=True))
    (ROOT/'config/example_model_pose.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in samples))
    print('Created',len(rows),'independent mappings,',len(catalog),'moving joints')

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--force',action='store_true');create(ap.parse_args().force)
