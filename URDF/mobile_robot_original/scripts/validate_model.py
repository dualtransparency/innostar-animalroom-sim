#!/usr/bin/env python3
"""Offline conversion/FK/data-mapping tests. No hardware connections."""
from pathlib import Path
import copy
import json
import tempfile
import xml.etree.ElementTree as E
import numpy as np
import trimesh
import mujoco
from kinematics import forward_kinematics
from pose_mapping import PoseMapper

ROOT=Path(__file__).resolve().parents[1]

def main():
    urdf=ROOT/'urdf/mobile_robot_original.urdf';xml=E.parse(urdf).getroot()
    links=[e.get('name') for e in xml.findall('link')];joints=xml.findall('joint')
    names=[e.get('name') for e in joints]
    assert len(links)==len(set(links)) and len(names)==len(set(names))
    assert len(joints)==len(links)-1
    assert all((urdf.parent/e.get('filename')).resolve().is_file() for e in xml.findall('.//mesh'))
    assert not any(Path(e.get('filename')).is_absolute() for e in xml.findall('.//mesh'))
    rng=np.random.default_rng(42);reports={};mimics=json.loads((ROOT/'config/hand_mimic.json').read_text())
    for file in [urdf,ROOT/'mujoco/mobile_robot_original.xml',ROOT/'mujoco/scene.xml']:
        model=mujoco.MjModel.from_xml_path(str(file));data=mujoco.MjData(model)
        assert model.nq==45 and model.njnt==45 and model.neq==10
        indices={model.joint(i).name:int(model.jnt_qposadr[i]) for i in range(model.njnt)}
        max_pos=max_rot=0.
        for trial in range(13):
            q={}
            for i in range(model.njnt):
                name=model.joint(i).name
                if trial==0:value=0.
                elif model.jnt_limited[i]:
                    lo,hi=model.jnt_range[i];value=float(rng.uniform(max(lo,-.6),min(hi,.6)))
                else:value=float(rng.uniform(-.5,.5))
                q[name]=value
            for a in mimics:q[a['joint']]=a['multiplier']*q[a['source']]+a['offset']
            for name,value in q.items():data.qpos[indices[name]]=value
            mujoco.mj_forward(model,data);fk=forward_kinematics(urdf,q)
            for name,t in fk.items():
                bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
                assert bid>=0,name
                max_pos=max(max_pos,float(np.max(np.abs(t[:3,3]-data.xpos[bid]))))
                max_rot=max(max_rot,float(np.max(np.abs(t[:3,:3]-data.xmat[bid].reshape(3,3)))))
        assert max_pos<2e-8,(file,max_pos)
        assert max_rot<2e-8,(file,max_rot)
        reports[file.name]=dict(random_poses=13,compared_links=len(links),maximum_position_error_m=max_pos,maximum_rotation_matrix_error=max_rot)
    model=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/scene.xml'));data=mujoco.MjData(model)
    mapper=PoseMapper(model,allow_uncalibrated=True)
    # Name order must not affect the resulting pose.
    sample=json.loads((ROOT/'config/example_model_pose.jsonl').read_text().splitlines()[25])
    mapper.apply(data,sample);a=data.qpos.copy()
    perm=rng.permutation(len(sample['name']));shuffled=dict(name=[sample['name'][i] for i in perm],position=[sample['position'][i] for i in perm])
    data.qpos[:]=0;mapper.apply(data,shuffled);assert np.allclose(a,data.qpos,atol=1e-15)
    failures=[]
    def rejects(label,sample,mp=mapper):
        before=data.qpos.copy()
        try:mp.apply(data,sample)
        except ValueError as exc:failures.append(dict(case=label,message=str(exc)))
        else:raise AssertionError('Expected rejection '+label)
        assert np.array_equal(data.qpos,before),label+' partially mutated qpos'
    rejects('duplicate names',dict(name=['lift_joint','lift_joint'],position=[0,0]))
    rejects('NaN value',dict(name=['lift_joint'],position=[float('nan')]))
    rejects('unknown joint',dict(name=['not_a_robot_joint'],position=[0]))
    rejects('unverified hardware calibration',dict(name=['lift_joint'],position=[0]),PoseMapper(model))
    rejects('base pose on fixed-base model',dict(name=['lift_joint'],position=[-.15],base_pose=dict(xyz=[0,0,0],quaternion_wxyz=[1,0,0,0])))
    # Verify sign, zero offset, degree conversion, mm conversion and encoder count rejection.
    e=copy.deepcopy(mapper.entries['openarm_left_joint1']);e.update(source_unit='deg',source_reference=30.,model_reference=.1,sign=-1,calibrated=True)
    assert abs(mapper.convert_value(e,120)-(.1-np.pi/2))<1e-12
    e=copy.deepcopy(mapper.entries['lift_joint']);e.update(source_unit='mm',source_reference=1400.,sign=1)
    assert abs(mapper.convert_value(e,1250)+.15)<1e-12
    for badunit in ['encoder_counts','raw','rpm']:
        e=copy.deepcopy(mapper.entries['front_left_wheel_joint']);e['source_unit']=badunit
        try:mapper.convert_value(e,1)
        except ValueError:pass
        else:raise AssertionError('Uncalibrated raw/encoder/rpm accepted')
    # Lift moves arms; mast-top camera remains fixed. Each side is an independent branch.
    data.qpos[:]=0;mujoco.mj_forward(model,data)
    cam0=data.body('zed2i_mount_link').xpos.copy();wrist0=data.body('right_tool0').xpos.copy()
    mapper.apply(data,dict(name=['lift_joint'],position=[-.1]))
    assert np.allclose(data.body('zed2i_mount_link').xpos,cam0,atol=1e-12)
    assert np.allclose(data.body('right_tool0').xpos-wrist0,[0,0,-.1],atol=1e-12)
    left0=data.body('left_tool0').xpos.copy()
    mapper.apply(data,dict(name=['openarm_right_joint4'],position=[.5]))
    assert np.allclose(data.body('left_tool0').xpos,left0,atol=1e-12)
    # User-specified flange thickness, independently checked from exported mesh.
    for side in ['left','right']:
        mesh=trimesh.load_mesh(ROOT/f'meshes/visual/{side}_hand_flange_link.stl',process=False)
        assert abs(mesh.extents[2]-.010)<1e-8
    manifest=json.loads((ROOT/'reference/part_manifest.json').read_text())
    assert all(p['link'] is None for p in manifest if p.get('group')=='fixed_D435')
    assert all(p['link'] is not None for p in manifest if p.get('group','').startswith('archived') and p['id']!='Part__Feature1245')
    assert next(p for p in manifest if p['id']=='Part__Feature1245')['link'] is None
    assert all(p['link'] is None for p in manifest if p.get('group')=='fixed_lidar')
    # Four fixed probes are on the top deck, with horizontal outward +X axes.
    sensor_config=json.loads((ROOT/'config/range_sensors.json').read_text())
    neutral=forward_kinematics(urdf)
    for spec in sensor_config['sensors']:
        name='range_'+spec['name'];t=neutral[name+'_link'];tf=neutral[name+'_sensor_frame']
        assert np.allclose(t[:3,3],spec['link_xyz'],atol=1e-10)
        axis=t[:3,0];assert abs(axis[2])<1e-10
        assert np.dot(axis[:2],t[:2,3])>0
        assert abs(t[2,3]-sensor_config['deck_top_z_m']-sensor_config['height_above_deck_m'])<1e-10
        assert np.allclose(tf[:3,3],t[:3,3]+axis*sensor_config['sensing_face_offset_m'],atol=1e-10)
    assert len([n for n in links if n.startswith('range_') and n.endswith('_link')])==4
    # Relocated package: both URDF and MJCF must load using relative resources only.
    with tempfile.TemporaryDirectory() as tmp:
        import shutil
        dst=Path(tmp)/'mobile_robot_original'
        for folder in ['urdf','mujoco','meshes']:
            shutil.copytree(ROOT/folder,dst/folder)
        for file in ['urdf/mobile_robot_original.urdf','mujoco/scene.xml']:
            mm=mujoco.MjModel.from_xml_path(str(dst/file));assert mm.nq==45
    floatmodel=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/scene_floating.xml'));fd=mujoco.MjData(floatmodel)
    fm=PoseMapper(floatmodel,allow_uncalibrated=True)
    fm.apply(fd,dict(name=[],position=[],base_pose=dict(xyz=[1,2,.02],quaternion_wxyz=[0,0,0,2])))
    assert np.allclose(fd.body('base_link').xpos,[1,2,.02])
    report=dict(passed=True,mujoco_version=mujoco.__version__,links=len(links),moving_joints=45,independent_joints=35,mimic_joints=10,
        fk_comparisons=reports,rejection_tests=failures,portable_after_relocation=True,flange_thickness_m=.010,
        lift_camera_decoupling=True,separate_arm_branches=True,name_order_independent=True,
        removed_face=True,four_top_deck_sensors=True,sensor_frames_horizontal_outward=True,
        limits='Tests validate internal model/conversion consistency, not real robot calibration, collision clearance or dynamics.')
    (ROOT/'checks/validation_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
