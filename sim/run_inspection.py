"""V4: 164 compartments, feedback-interlocked door IPC and multimodal inspection."""
from __future__ import annotations
import argparse, hashlib, json, math, os, sys, threading, time
from datetime import datetime
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','glfw' if '--viewer' in sys.argv else 'egl')
import mujoco
import numpy as np
from .agents import MapAgent,PathAgent,TaskAgent,LocalizationAgent,NavigationAgent,SafetyAgent,InspectionAgent,wrap
from .gaze import GazeAgent,DwellTimer,camera_self_occluded,LiftMotionProfile
from .animal_motion import AnimalMotion
from .doors import DoorSystem, PortalNavigator, DoorFault
from .mission_options import resolve_mission, RestartRequest
from .reporting import truth_pose,save_plot
ROOT=Path(__file__).resolve().parents[1]

def containing_space(graph,pose):
    for kind in ['room','anteroom','corridor']:
        for node in graph['nodes']:
            b=node.get('bounds')
            if node['type']==kind and b and b[0]<=pose.x<=b[2] and b[1]<=pose.y<=b[3]:return node['id']
    return 'connection'

def set_main_camera(camera, mode, pose, overview, changed):
    if mode=='front':
        if changed:camera.distance=2.8;camera.elevation=-10
        camera.lookat[:]=[pose.x,pose.y,.95]
        # MuJoCo azimuth is the viewing direction, not camera bearing.
        camera.azimuth=math.degrees(pose.yaw)+180
    elif mode=='follow':
        if changed:camera.distance=5;camera.elevation=-65;camera.azimuth=135
        camera.lookat[:]=[pose.x,pose.y,.8]
    elif changed:
        camera.lookat[:]=overview.lookat;camera.distance=overview.distance
        camera.azimuth=90;camera.elevation=-65

def main(argv=None,mission_override=None):
    defaults=json.loads((ROOT/'config/inspection.json').read_text())
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,default=ROOT/'assets/scene.json')
    p.add_argument('--model',type=Path,default=ROOT/'assets/animalroom.xml')
    p.add_argument('--graph',type=Path,help='Defaults to scene_graph.json beside --scene')
    p.add_argument('--robot-spec',type=Path,default=ROOT/'robot/robot_spec.json')
    p.add_argument('--output',type=Path,default=ROOT/'artifacts/inspection_v5')
    p.add_argument('--headless',action='store_true');p.add_argument('--viewer',action='store_true')
    p.add_argument('--viewer-camera',choices=['follow','overview','front'],default='follow')
    p.add_argument('--first-room',help='Room ID from the selected scene')
    p.add_argument('--start-door',help='Door ID from the selected scene')
    p.add_argument('--scope',choices=['all','room'],default='all')
    p.add_argument('--record-ui',action='store_true',help='Record the composed main window; requires --viewer')
    p.add_argument('--loop',action='store_true');p.add_argument('--realtime-factor',type=float,default=1.)
    p.add_argument('--max-targets',type=int,default=0);p.add_argument('--max-time',type=float,default=defaults['mission_timeout_s'])
    p.add_argument('--dwell-seconds',type=float,default=defaults['dwell_seconds_per_compartment'])
    p.add_argument('--speed',type=float,default=defaults['speed_m_s']);p.add_argument('--radius',type=float,default=.45)
    p.add_argument('--resolution',type=float,default=.08);p.add_argument('--rooms',nargs='+');p.add_argument('--compartments',nargs='+')
    p.add_argument('--plan-only',action='store_true');p.add_argument('--video',action='store_true')
    p.add_argument('--video-interval',type=float,default=2.)
    p.add_argument('--no-sensors',action='store_true',help='Disable live RGB/depth windows; native UI stays.')
    p.add_argument('--capture-evidence',action='store_true',help='Save RGB + metric depth .npy at completed observations.')
    p.add_argument('--sensor-fps',type=float,default=defaults['camera_fps'])
    p.add_argument('--seed',type=int,default=defaults['animal_seed'])
    p.add_argument('--night',action='store_true')
    p.add_argument('--no-animal-motion',action='store_true')
    args=p.parse_args(argv)
    if mission_override:
        args.first_room=mission_override['first_room'];args.start_door=mission_override['start_door'];args.scope=mission_override['scope']
        args.viewer_camera=mission_override.get('view_mode',args.viewer_camera);args.night=mission_override.get('night',args.night)
        if mission_override.get('ui'):args.rooms=None;args.compartments=None;args.max_targets=0
    if args.realtime_factor<=0 or args.dwell_seconds<=0 or args.sensor_fps<=0 or args.video_interval<=0:p.error('factor, dwell, video interval and sensor FPS must be positive')
    if args.loop and not args.viewer:p.error('--loop requires --viewer')
    if args.record_ui and not args.viewer:p.error('--record-ui requires --viewer')
    if not 0<args.speed<=.35:p.error('--speed must be in (0, .35] m/s')
    output_root=args.output;output_root.mkdir(parents=True,exist_ok=True)
    if args.viewer:
        args.output=output_root/('run_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        args.output.mkdir(parents=True)
        (output_root/'latest_session.json').write_text(json.dumps(dict(run_folder=str(args.output)),indent=2))
    scene=json.loads(args.scene.read_text());graph=json.loads((args.graph or args.scene.with_name('scene_graph.json')).read_text())
    spec=json.loads(args.robot_spec.read_text())
    world=MapAgent(scene,args.resolution,args.radius);planner=PathAgent(world)
    try:
        spawn,targets=resolve_mission(scene,world,first_room=args.first_room,start_door=args.start_door,scope=args.scope,
                                     rooms=args.rooms,compartments=args.compartments)
    except ValueError as exc:p.error(str(exc))
    scene=dict(scene,robot_spawn=spawn)
    mission_options=dict(first_room=args.first_room,start_door=args.start_door,scope=args.scope)
    if args.max_targets:targets=targets[:args.max_targets]
    if not targets:p.error('No targets match these room / compartment IDs')
    plans=[];current=np.array(scene['robot_spawn'][:2])
    for t in targets:
        route=planner.plan(current,t['approach'][:2]);current=np.array(t['approach'][:2])
        plans.append(dict(target_id=t['id'],room_id=t['room_id'],cage_unit_id=t['cage_id'],compartment_id=t['compartment_id'],
                          dwell_seconds=args.dwell_seconds,waypoints=[v.tolist() for v in route]))
    heights=[spec['camera']['zero_lift_optical_height_m']+spec['torso']['neutral_control_m']]+[t['position'][2] for t in targets]
    (args.output/'mission_plan.json').write_text(json.dumps(dict(backend=defaults['backend'],target_count=len(targets),mission_options=mission_options,spawn=spawn,
        ordering='nearest room entry; first bay in each room; nearest physical cage within room; same-height tier first',
        planned_vertical_travel_m=float(np.abs(np.diff(heights)).sum()),observation_design=spec.get('observation_design'),
        dwell_seconds_per_compartment=args.dwell_seconds,inflation_radius_m=args.radius+.06,plans=plans),indent=2))
    if args.plan_only:
        save_plot(world,[],targets,args.output/'route_map.png');print('Planned',len(targets),'targets');return 0
    model=mujoco.MjModel.from_xml_path(str(args.model));data=mujoco.MjData(model)
    key=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_KEY,'neutral_pose')
    if key>=0:mujoco.mj_resetDataKeyframe(model,data,key)
    for n,v in zip(spec['base_joints'],scene['robot_spawn']):data.qpos[model.joint(n).qposadr[0]]=v
    animals=AnimalMotion(model,scene,seed=args.seed,enabled=not args.no_animal_motion)
    animals.update(data,0.)
    mujoco.mj_forward(model,data)
    doors=DoorSystem(model,data,scene)
    door_ctrl={model.actuator(d['actuator']).id for d in scene.get('doors',[])}
    wheel_names=spec['wheel_velocity_actuators'];wheel_qpos=[model.joint(n).qposadr[0] for n in wheel_names]
    wheel_ctrl=[model.actuator(n).id for n in wheel_names];gaze_names=['torso_lift','head_pan','head_tilt']
    gaze_qpos={n:model.joint(n).qposadr[0] for n in gaze_names};gaze_ctrl={n:model.actuator(n).id for n in gaze_names}
    body=model.body('robot_base').id;robot_bodies={body}
    for i in range(body+1,model.nbody):
        if int(model.body_parentid[i]) in robot_bodies:robot_bodies.add(i)
    robot_geoms={i for i in range(model.ngeom) if int(model.geom_bodyid[i]) in robot_bodies}
    ground={i for i in range(model.ngeom) if 'floor' in (model.geom(i).name or '').lower()}
    cam_id=model.camera(spec['camera']['primary']).id
    loc=LocalizationAgent(scene['robot_spawn'],spec['wheel_radius_m'],spec['wheel_track_m'])
    loc.update_odometry(data.qpos[wheel_qpos]);gaze=GazeAgent(spec);timer=DwellTimer(args.dwell_seconds)
    safety=SafetyAgent();inspector=InspectionAgent();angles=np.linspace(-math.pi,math.pi,90,endpoint=False)
    neutral_ctrl=data.ctrl.copy();viewer=cameras=renderer=writer=None;viewer_threads=[]
    lift_profile=LiftMotionProfile(data.qpos[gaze_qpos['torso_lift']],defaults['lift_speed_m_s'],defaults['lift_acceleration_m_s2'])
    max_lift_speed=0.;lift_travel=0.;previous_lift=float(data.qpos[gaze_qpos['torso_lift']])
    local_controls={'mode':'auto','paused':False,'twist':(0.,0.),'joint_targets':{},'camera_follow':args.viewer_camera=='follow'}
    if (args.viewer and not args.no_sensors) or args.capture_evidence:
        from .multimodal import MultiModalSensors
        cameras=MultiModalSensors(model,scene,thermal=defaults['thermal'],seed=args.seed,camera=spec['camera']['primary'],gui=False,
                            width=defaults['camera_width'],height=defaults['camera_height'],
                            depth_near=defaults['depth_display_range_m'][0],depth_far=defaults['depth_display_range_m'][1])
        cameras.camera_follow=local_controls['camera_follow']
    def key_callback(code):
        if cameras is not None:cameras.key_callback(code)
        elif code in (32,ord('P')):local_controls['paused']=not local_controls['paused']
        elif code==ord('G'):local_controls['camera_follow']=not local_controls['camera_follow']
    if args.viewer:
        from .unified_viewer import UnifiedViewer
        viewer=UnifiedViewer(model,data,graph=graph,facility=scene,output=args.output,mission_options=mission_options)
        viewer.night=args.night;viewer.configure_view(args.viewer_camera)
        if args.record_ui:viewer.toggle_recording()
        with viewer.lock():
            viewer.cam.azimuth=135;viewer.cam.elevation=-65;viewer.cam.distance=5
            viewer.cam.lookat[:]=[*scene['robot_spawn'][:2],.8]
    video_camera=mujoco.MjvCamera();video_camera.azimuth=90;video_camera.elevation=-65
    video_camera.distance=max(world.bounds[2:]-world.bounds[:2])*1.2
    video_camera.lookat[:]=[(world.bounds[0]+world.bounds[2])/2,(world.bounds[1]+world.bounds[3])/2,0]
    if args.video:
        import imageio.v2 as imageio
        renderer=mujoco.Renderer(model,width=960,height=720,max_geom=model.ngeom+1000)
        writer=imageio.get_writer(str(args.output/'inspection.mp4'),fps=20)
    target_index=0;phase='NAVIGATING';dwell_elapsed=0.;next_sensor_wall=next_trace=next_scan=next_video=0.
    trace=[];failures=[];contacts=set();self_contacts=set();gaze_base_turn_s=0.;observe_base_turn_rad=0.
    target_start=0.;wall_start=time.monotonic();previous_mode='auto';previous_follow=None
    controller=PortalNavigator(planner,doors,scene['robot_spawn'][:2],targets[0]['approach'][:2],args.speed)
    ranges=world.lidar(loc.pose,angles);actual=truth_pose(model,data,body)
    steps=max(1,round(.02/model.opt.timestep));ray_group=np.array([1,1,1,0,1,1],dtype=np.uint8)
    latest_rgb=latest_depth=None;restart_options=None
    def update_view(controls,velocity):
        nonlocal next_sensor_wall,latest_rgb,latest_depth,previous_follow
        t=targets[min(target_index,len(targets)-1)]
        shown_phase='PAUSED' if controls['paused'] else ('MANUAL' if controls['mode']=='manual' else phase)
        metadata={'phase':shown_phase,'room_id':t['room_id'],'cage_id':t['cage_id'],'compartment_id':t['compartment_id'],
                  'simulation_time_s':data.time,'dwell_remaining_s':max(0,args.dwell_seconds-dwell_elapsed),
                  'joint_positions':{n:float(data.qpos[a]) for n,a in gaze_qpos.items()}}
        if cameras is not None and args.viewer and time.monotonic()>=next_sensor_wall:
            bundle=cameras.capture_modalities(model,data);viewer.set_panels(bundle,metadata)
            next_sensor_wall=time.monotonic()+1/args.sensor_fps
        if viewer is not None:
            view_mode=controls.get('view_mode','follow' if controls['camera_follow'] else 'overview')
            space=containing_space(graph,loc.pose)
            if space not in viewer.graph_view.nodes:space=scene.get('default_space_id','W301')
            current_node=(controller.active if controls['mode']=='auto' else None) or (t['compartment_id'] if phase in ('OBSERVING','AIMING') else space)
            next_target=targets[target_index+1]['compartment_id'] if target_index+1<len(targets) else None
            next_node=t['compartment_id'] if current_node!=t['compartment_id'] else next_target
            viewer.graph_view.set_context(current=current_node,next_node=next_node,target=t['compartment_id'],next_target=next_target,
                                          space=space,completed=[r['compartment_id'] for r in inspector.records])
            with viewer.lock():
                set_main_camera(viewer.cam,view_mode,actual,video_camera,previous_follow!=view_mode)
            previous_follow=view_mode
            viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL,mujoco.mjtGridPos.mjGRID_TOPLEFT,
                'INNOSTAR LIVE\nTask\nCurrent space\nTarget room\nPhysical cage\nAnimal compartment\nCompleted\nObserve remaining\nSimulation time\nBase speed\nCamera height\nPan / Tilt\nView\nRecording\nKeys',
                f'{shown_phase}\nObserve each compartment for {args.dwell_seconds:.0f}s\n'
                f'{containing_space(graph,loc.pose)}\n{t["room_id"]}\n{t["cage_id"]}\n{t["compartment_id"]}\n'
                f'{target_index}/{len(targets)}\n{max(0,args.dwell_seconds-dwell_elapsed):.1f} s\n{data.time:.1f} s\n'
                f'{velocity:.2f} m/s\n{data.cam_xpos[cam_id,2]:.2f} m\n'
                f'{math.degrees(data.qpos[gaze_qpos["head_pan"]]):.1f} / {math.degrees(data.qpos[gaze_qpos["head_tilt"]]):.1f} deg\n'
                f'{view_mode.upper()}\n'+('REC '+viewer.recording.path.name if viewer.recording.active else 'OFF - F9 to record')+
                '\nR restart | G view | F graph focus | F9 record'))
            viewer.sync()
    try:
        if viewer is not None:update_view(dict(local_controls,view_mode=args.viewer_camera,night=args.night),0.)
        while data.time<args.max_time and target_index<len(targets):
            tick=time.monotonic()
            if viewer is not None and not viewer.is_running():break
            if viewer is not None:
                controls=viewer.controls()
            elif cameras is not None:
                cameras.set_joint_state({n:float(data.qpos[a]) for n,a in gaze_qpos.items()});controls=cameras.poll_controls()
                if not cameras.alive:break
            else:controls=local_controls
            if controls.get('restart'):
                restart_options=controls['restart'];data.ctrl[wheel_ctrl]=0;break
            if cameras is not None:cameras.set_night(controls.get('night',args.night))
            actual=truth_pose(model,data,body)
            if controls['paused']:
                data.ctrl[wheel_ctrl]=0;update_view(controls,0);time.sleep(.02);continue
            loc.update_odometry(data.qpos[wheel_qpos])
            if data.time>=next_scan:
                ranges=world.lidar(actual,angles);loc.correct_scan(world,angles,ranges);next_scan=data.time+.20
            if controls['mode']!=previous_mode:
                timer.reset();dwell_elapsed=0.;target_start=data.time
                if controls['mode']=='auto':
                    for aid in range(model.nu):
                        if aid not in wheel_ctrl and aid not in gaze_ctrl.values() and aid not in door_ctrl:data.ctrl[aid]=neutral_ctrl[aid]
                    controller=PortalNavigator(planner,doors,loc.pose.xy,targets[target_index]['approach'][:2],args.speed)
                previous_mode=controls['mode']
            target=targets[target_index];ready=False
            if controls['mode']=='manual':
                phase='MANUAL';velocity,omega=controls['twist'];timer.reset();dwell_elapsed=0.;target_start=data.time
                for n,value in controls['joint_targets'].items():data.ctrl[gaze_ctrl[n]]=value
                for n,value in controls.get('arm_targets',{}).items():data.ctrl[model.actuator(n).id]=value
            else:
                velocity,omega,arrived=controller.command(loc.pose)
                joints={n:float(data.qpos[a]) for n,a in gaze_qpos.items()}
                if arrived:
                    # Optical centre sits on the lens surface. Exclude the
                    # camera's own rigid body, otherwise floating-point surface
                    # hits alternate at ~0 m and continually reset dwell.
                    blocked=camera_self_occluded(model,data,cam_id,robot_geoms,ray_group)
                    commands,base_omega,ready=gaze.command(loc.pose,target['position'],joints,blocked)
                    ready=ready and abs(lift_profile.velocity)<.01 and abs(data.qvel[model.joint('torso_lift').dofadr[0]])<.025
                    for n,value in commands.items():data.ctrl[gaze_ctrl[n]]=value
                    velocity=0.;omega=base_omega;phase='OBSERVING' if ready else 'AIMING'
                    if abs(base_omega)>.01:gaze_base_turn_s+=steps*model.opt.timestep
                    dwell_elapsed,done=timer.update(data.time,ready)
                    if timer.start is not None:observe_base_turn_rad+=abs(data.qvel[model.joint('base_yaw').dofadr[0]])*steps*model.opt.timestep
                    if done:
                        inspector.record(target,data.time,loc.pose,np.linalg.norm(actual.xy-np.array(target['approach'][:2])),abs(wrap(actual.yaw-target['approach'][2])))
                        record=inspector.records[-1]
                        record.update(status=f'observed_{args.dwell_seconds:g}s',cage_unit_id=target['cage_id'],
                            source='simulation',backend=defaults['backend'],observation_started_s=timer.start,dwell_seconds=dwell_elapsed,
                            head_joint_positions=joints,camera_height_m=float(data.cam_xpos[cam_id,2]),base_yaw_not_required_to_face_cage=True,
                            animal_pose=next(a for a in animals.records() if a['compartment_id']==target['compartment_id']),
                            note='Procedural rigid 6D animal motion; GT labels; ideal depth and synthetic LWIR. No health assessment.')
                        if args.capture_evidence and cameras is not None:
                            from PIL import Image
                            bundle=cameras.capture_modalities(model,data);folder=args.output/'observations';folder.mkdir(exist_ok=True)
                            prefix=target['compartment_id']
                            for key,suffix in [('rgb','rgb'),('rgb_annotated','rgb_gt'),('depth_color','depth'),('thermal_color','thermal_synthetic')]:
                                Image.fromarray(bundle[key]).save(folder/(prefix+'_'+suffix+'.png'))
                            np.save(folder/(prefix+'_depth_m.npy'),bundle['depth_m'])
                            np.save(folder/(prefix+'_thermal_apparent_c.npy'),bundle['thermal_apparent_c'])
                            (folder/(prefix+'_labels.json')).write_text(json.dumps(dict(annotations=bundle['annotations'],thermal=bundle['thermal_metadata']),indent=2))
                            record['rgb_file']=f'observations/{prefix}_rgb.png';record['depth_m_file']=f'observations/{prefix}_depth_m.npy'
                            record['labels_file']=f'observations/{prefix}_labels.json';record['thermal_file']=f'observations/{prefix}_thermal_synthetic.png'
                        print(f'[{target_index+1}/{len(targets)}] {target["compartment_id"]} observed {dwell_elapsed:.2f}s at t={data.time:.1f}s',flush=True)
                        target_index+=1;timer.reset();dwell_elapsed=0.;target_start=data.time
                        if target_index==len(targets):break
                        controller=PortalNavigator(planner,doors,loc.pose.xy,targets[target_index]['approach'][:2],args.speed)
                else:
                    phase=controller.phase+(' / '+controller.active if controller.active else '');timer.reset();dwell_elapsed=0.
                    # Keep the attained lift height between nearby viewpoints.
                    # Reset only pan/tilt for the collision-safe navigation pose.
                    for n in ['head_pan','head_tilt']:data.ctrl[gaze_ctrl[n]]=neutral_ctrl[gaze_ctrl[n]]
            lift_goal=float(data.ctrl[gaze_ctrl['torso_lift']])
            velocity,omega=safety.filter(velocity,omega,angles,ranges)
            if velocity<0 and min(ranges[np.abs(np.abs(angles)-math.pi)<.3])<.48:velocity=0.
            r,b=spec['wheel_radius_m'],spec['wheel_track_m'];data.ctrl[wheel_ctrl]=[(velocity-omega*b/2)/r,(velocity+omega*b/2)/r]
            if controls['mode']=='auto' and data.time-target_start>defaults['navigation_timeout_s']+args.dwell_seconds:
                failures.append(dict(target_id=target['id'],reason='navigation_or_gaze_timeout',phase=phase,
                                     joints={n:float(data.qpos[a]) for n,a in gaze_qpos.items()}));break
            if data.time>=next_trace:
                trace.append([float(data.time),actual.x,actual.y,actual.yaw,loc.pose.x,loc.pose.y,loc.pose.yaw]);next_trace=data.time+.2
            if renderer is not None and data.time>=next_video:
                renderer.update_scene(data,camera=video_camera);writer.append_data(renderer.render());next_video=data.time+args.video_interval
            # Ramp at every physics step, not only the slower UI/control rate.
            # This avoids staircase setpoints and visible speed pulses.
            for _ in range(steps):
                data.ctrl[gaze_ctrl['torso_lift']]=lift_profile.step(lift_goal,model.opt.timestep)
                doors.step(model.opt.timestep,actual)
                mujoco.mj_step(model,data)
                max_lift_speed=max(max_lift_speed,abs(float(data.qvel[model.joint('torso_lift').dofadr[0]])))
            animals.update(data,float(data.time));mujoco.mj_forward(model,data)
            current_lift=float(data.qpos[gaze_qpos['torso_lift']]);lift_travel+=abs(current_lift-previous_lift);previous_lift=current_lift
            for c in data.contact[:data.ncon]:
                a,b=int(c.geom1),int(c.geom2)
                if a in robot_geoms and b in robot_geoms:self_contacts.add(tuple(sorted((a,b))))
                elif ((a in robot_geoms)!=(b in robot_geoms)) and a not in ground and b not in ground:contacts.add(tuple(sorted((a,b))))
            if not np.all(np.isfinite(data.qpos)):failures.append(dict(reason='nonfinite_physics_state'));break
            if viewer is not None:
                update_view(controls,velocity)
                remaining=steps*model.opt.timestep/args.realtime_factor-(time.monotonic()-tick)
                if remaining>0:time.sleep(remaining)
        data.ctrl[wheel_ctrl]=0
    except DoorFault as exc:
        data.ctrl[wheel_ctrl]=0
        failures.append(dict(reason='door_interlock_fault',detail=str(exc),phase=phase))
    finally:
        doors.close()
        if writer is not None:writer.close()
        if renderer is not None:renderer.close()
        if cameras is not None:cameras.close()
        if viewer is not None:
            viewer.close()
            for thread in viewer_threads:thread.join(timeout=2)
    values=np.array(trace);errors=np.linalg.norm(values[:,1:3]-values[:,4:6],axis=1) if len(values) else np.array([0.])
    (args.output/'door_events.json').write_text(json.dumps(doors.events,indent=2))
    summary=dict(schema='inspection-v5',backend=defaults['backend'],calls_online_api=False,calls_llm_api=False,
        mission_options=mission_options,spawn=spawn,restart_requested=restart_options is not None,
        door_protocol='innostar-door-v1 / JSON local socketpair IPC / no physical PLC',door_events_file='door_events.json',
        door_final_states={did:doors.status(did) for did in doors.specs},
        animal_motion='seeded smooth rigid SE3, no limb joint/keyframe animation',animal_seed=args.seed,
        lift_profile=dict(max_command_speed_m_s=defaults['lift_speed_m_s'],measured_max_speed_m_s=max_lift_speed,total_travel_m=lift_travel),
        thermal_kind='SYNTHETIC surface radiance proxy; not measured body temperature; separate virtual LWIR, not ZED',
        labels_kind='projected simulator GT, visible-instance 2D bbox and rigid anatomical landmarks, NOT learned inference',
        scene_sha256=hashlib.sha256(args.scene.read_bytes()).hexdigest(),model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
        status='restarted' if restart_options is not None else ('completed' if len(inspector.records)==len(targets) and not failures else 'incomplete'),targets_requested=len(targets),
        targets_visited=len(inspector.records),total_scene_targets=len(scene['inspection_targets']),dwell_seconds_per_compartment=args.dwell_seconds,
        simulation_time_s=float(data.time),wall_time_s=time.monotonic()-wall_start,localization_rmse_m=float(np.sqrt(np.mean(errors**2))),
        localization_max_error_m=float(errors.max()),unexpected_contact_pairs=[[model.geom(i).name for i in pair] for pair in sorted(contacts)],
        robot_self_contact_pairs=[[model.geom(i).name for i in pair] for pair in sorted(self_contacts)],
        solver_warning_count=int(sum(w.number for w in data.warning)),gaze_base_reorientation_s=gaze_base_turn_s,
        accumulated_base_yaw_during_observation_rad=observe_base_turn_rad,safety_stop_control_cycles=safety.stops,
        depth_kind='ideal MuJoCo optical-axis metres; not ZED SDK stereo reconstruction',
        inspection_scope='synthetic visual targets, joint gaze and timed observations; no animal health inference',failures=failures,records=inspector.records)
    if summary['status']=='incomplete' and not failures:failures.append(dict(reason='window_closed_or_time_limit'))
    (args.output/'inspection_results.json').write_text(json.dumps(summary,indent=2))
    (args.output/'trajectory.json').write_text(json.dumps(dict(columns=['time_s','truth_x','truth_y','truth_yaw','estimate_x','estimate_y','estimate_yaw'],samples=trace)))
    save_plot(world,trace,targets,args.output/'trajectory.png');print(json.dumps({k:v for k,v in summary.items() if k!='records'},indent=2))
    if restart_options is not None:return RestartRequest(restart_options)
    return 0 if summary['status']=='completed' and not contacts and not self_contacts and not summary['solver_warning_count'] else 2

if __name__=='__main__':
    override=None
    while True:
        result=main(mission_override=override)
        if isinstance(result,RestartRequest):
            override=result.options;print('Restarting from selected safe spawn; old run preserved.',flush=True);continue
        if result or '--loop' not in sys.argv:raise SystemExit(result)
        print('Restarting complete local inspection; close any live window to stop.',flush=True)
