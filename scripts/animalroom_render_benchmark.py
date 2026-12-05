#!/usr/bin/env python3
"""Offline display profiling, with explicit opt-in for one native scene load.

Never opens robot interfaces. Run native benchmarks serially, with the desktop
viewer closed on low-memory hosts. The renderer uses an invisible GL context.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import resource
import statistics
import struct
import time
import xml.etree.ElementTree as ET


ROOT=Path(__file__).resolve().parents[1]


def process_memory(pid=None):
    pid=os.getpid() if pid is None else int(pid)
    result={'pid':pid}
    try:
        for line in Path(f'/proc/{pid}/status').read_text().splitlines():
            key,_,value=line.partition(':')
            if key in ('VmRSS','VmPeak','VmSize','VmSwap','Threads'):
                result[key]=int(value.split()[0])
    except FileNotFoundError:result['running']=False
    return result


def inspect_sources():
    from animalroom_scene import SCENARIOS,UPSTREAM,DEFAULT_MODEL,environment_xml
    output={}
    for name,folder in SCENARIOS.items():
        path=UPSTREAM/folder/'environment.xml';tree=ET.parse(path)
        reduced,removed=environment_xml(path,detail='reduced')
        output[name]=dict(source=str(path),full_geom_count=len(list(tree.iter('geom'))),
            reduced_geom_count=len(list(ET.fromstring(reduced).iter('geom'))),removed_visual_rods=removed,
            texture_count=len(list(tree.iter('texture'))))
    root=ET.parse(DEFAULT_MODEL).getroot();meshes=[]
    for asset in root.iter('mesh'):
        path=(DEFAULT_MODEL.parent/asset.get('file')).resolve()
        count=None
        if path.suffix.lower()=='.stl':
            with path.open('rb') as stream:header=stream.read(84)
            if len(header)==84:
                candidate=struct.unpack('<I',header[80:84])[0]
                if path.stat().st_size==84+50*candidate:count=candidate
        meshes.append(dict(name=asset.get('name'),bytes=path.stat().st_size,triangles=count))
    output['robot']=dict(mesh_count=len(meshes),triangles=sum(m['triangles'] or 0 for m in meshes),
        source_bytes=sum(m['bytes'] for m in meshes),largest_meshes=sorted(meshes,key=lambda r:r['bytes'],reverse=True)[:8])
    return output


def _timings(values):
    ordered=sorted(values)
    return dict(samples=len(values),mean_ms=statistics.mean(values)*1000,
        median_ms=statistics.median(values)*1000,p95_ms=ordered[min(len(ordered)-1,int(len(ordered)*.95))]*1000)


def benchmark_native(scenario,*,frames=12,cache=True,cache_dir=None,compiler_threads=True,
                     width=960,height=540,screenshot=None,camera_offset_deg=195.):
    """Load exactly one model and compare complete-forward vs display-FK."""
    import numpy as np
    from animalroom_scene import load_scenario,DEFAULT_CACHE,apply_render_profile
    if scenario not in ('dog','monkey') or not 4<=frames<=120:
        raise ValueError('Choose a scene and 4..120 benchmark frames')
    started=time.perf_counter()
    pose=load_scenario(scenario,cache=cache,cache_dir=cache_dir or DEFAULT_CACHE,
                       compiler_threads=compiler_threads,kinematic_only=False)
    result=dict(scenario=scenario,load_s=time.perf_counter()-started,
        metadata=pose.metadata,after_load_memory=process_memory(),physical_execution=False,
        source_model_sha256=pose.model_sha256,
        model={key:int(getattr(pose.model,key)) for key in
               ('nq','nv','ngeom','nbody','nmesh','nmeshvert','nmeshface','ntex','ntexdata','nbuffer','narena')},
        data={key:int(getattr(pose.data,key)) for key in ('nbuffer','narena','maxuse_arena','maxuse_con')})
    baseline=pose.frame();mode_results={}
    for mode in ('full_forward','position_only'):
        pose.kinematic_only=mode=='position_only';elapsed=[]
        for i in range(frames+2):
            frame=dict(joints=baseline['joints'],base_pose=dict(baseline['base_pose']))
            angle=.05*math.sin(i/5)
            frame['base_pose']['quaternion_wxyz']=[math.cos(angle/2),0,0,math.sin(angle/2)]
            start=time.perf_counter();pose.apply_scene_frame(frame,float(i)/10,pose.door_fractions)
            if i>=2:elapsed.append(time.perf_counter()-start)
        mode_results[mode]=_timings(elapsed)
    result['pose_update']=mode_results
    # Transform equivalence is measured in this same model, without a second load.
    pose.kinematic_only=False;pose.apply_scene_frame(baseline,0.,pose.door_fractions)
    arrays={name:getattr(pose.data,name).copy() for name in ('xpos','xmat','geom_xpos','geom_xmat','cam_xpos','cam_xmat','light_xpos','light_xdir','xanchor')}
    pose.kinematic_only=True;pose.apply_scene_frame(baseline,0.,pose.door_fractions)
    result['maximum_transform_difference']=max(float(np.max(np.abs(getattr(pose.data,name)-a))) if a.size else 0. for name,a in arrays.items())
    pose.model.vis.global_.offwidth=width;pose.model.vis.global_.offheight=height
    pose.model.vis.quality.shadowsize=512
    renderer=pose.mj.Renderer(pose.model,height=height,width=width,max_geom=pose.model.ngeom+1000)
    try:
        from OpenGL import GL
        result['opengl']={name:(GL.glGetString(constant) or b'').decode(errors='replace')
            for name,constant in [('vendor',GL.GL_VENDOR),('renderer',GL.GL_RENDERER),('version',GL.GL_VERSION)]}
        result['after_context_memory']=process_memory()
        camera=pose.mj.MjvCamera();camera.lookat[:]=[pose.spawn[0],pose.spawn[1],.9]
        camera.distance=3.2;camera.azimuth=math.degrees(pose.spawn[2])+camera_offset_deg;camera.elevation=-22
        option=pose.mj.MjvOption();option.geomgroup[3]=0
        updates=[];renders=[]
        for i in range(frames+2):
            start=time.perf_counter();renderer.update_scene(pose.data,camera=camera,scene_option=option)
            mid=time.perf_counter();image=renderer.render();end=time.perf_counter()
            if i>=2:updates.append(mid-start);renders.append(end-mid)
        result['scene_update']=_timings(updates);result['render_and_readback']=_timings(renders)
        result['resolution']=[width,height];result['rendered_pixel_mean']=float(image.mean())
        result['camera']=dict(distance=3.2,elevation=-22,azimuth=float(camera.azimuth))
        if screenshot is not None:
            from PIL import Image
            path=Path(screenshot).expanduser().resolve()
            if any(path==p or p in path.parents for p in map(Path,('/run','/dev','/proc','/sys'))):
                raise ValueError('Screenshot must be outside runtime/device directories')
            path.parent.mkdir(parents=True,exist_ok=True);Image.fromarray(image).save(path)
            result['screenshot']=str(path)
        # Same model/context/camera; isolate expensive render passes. This does
        # not change geometry, collision proxies, model physics or materials.
        renders=[]
        result['render_profile']=apply_render_profile(renderer,pose.mj)
        for i in range(frames+2):
            renderer.update_scene(pose.data,camera=camera,scene_option=option)
            start=time.perf_counter();renderer.render()
            if i>=2:renders.append(time.perf_counter()-start)
        result['render_no_shadow_reflection']=_timings(renders)
        result['after_render_memory']=process_memory()
        result['peak_rss_kb']=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    finally:renderer.close();pose.close()
    return result


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pid',type=int,help='Read process memory only')
    parser.add_argument('--inspect',action='store_true',help='Count XML assets without compiling')
    parser.add_argument('--allow-native-model',action='store_true',help='Explicitly permit one offline model/hidden renderer load')
    parser.add_argument('--scenario',choices=('dog','monkey'),default='dog')
    parser.add_argument('--frames',type=int,default=12)
    parser.add_argument('--no-cache',action='store_true')
    parser.add_argument('--cache-dir',type=Path)
    parser.add_argument('--compiler-threads',choices=('yes','no'),default='yes')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--screenshot',type=Path)
    parser.add_argument('--camera-offset-deg',type=float,default=195.)
    args=parser.parse_args(argv);result={}
    if args.pid is not None:result['process']=process_memory(args.pid)
    if args.inspect:result['sources']=inspect_sources()
    if args.allow_native_model:
        result['benchmark']=benchmark_native(args.scenario,frames=args.frames,cache=not args.no_cache,
            cache_dir=args.cache_dir,compiler_threads=args.compiler_threads=='yes',screenshot=args.screenshot,
            camera_offset_deg=args.camera_offset_deg)
    if not result:parser.error('Choose --inspect, --pid, or explicit --allow-native-model')
    payload=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.output:
        path=args.output.expanduser().resolve()
        if any(path==p or p in path.parents for p in map(Path,('/run','/dev','/proc','/sys'))):
            parser.error('Benchmark output must be outside runtime/device directories')
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(payload)
    print(payload,end='')
    return 0


if __name__=='__main__':raise SystemExit(main())
