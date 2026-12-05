"""Offline InnoStar environments with the Dengo kinematic display model.

The adapter writes named robot qpos and simulated door/mocap state only. It has
no device, ROS, hardware IPC, actuator-command or mj_step execution path.
Environment contacts and the robot CAD visual are not dynamics validation.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
UPSTREAM = ROOT / 'external/innostar-animalroom-sim'
EXPECTED_COMMIT = '10c19679c8c9ff21efa1e45ae65de66c75efb38b'
DEFAULT_MODEL = ROOT / 'URDF/mobile_robot_original/mujoco/scene_floating.xml'
DEFAULT_MIMICS = ROOT / 'URDF/mobile_robot_original/config/hand_mimic.json'
DEFAULT_CACHE = Path.home() / '.cache/dengo/animalroom-models'
CACHE_VERSION = 1
PREFIX = 'robot/'
SCENARIOS = {'monkey': 'assets', 'dog': 'assets/dogroom'}


def _finite(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def _read_revision(repo):
    """Retain the adapter API for Git checkouts and verified vendored sources."""
    from animalroom_provenance import read_revision
    return read_revision(repo)


def scenario_resources(name, *, repository=UPSTREAM, verify_revision=True):
    """Resolve pinned animal rooms or the local, explicitly approximate lab."""
    if name == 'lab':
        from facility_lab_scene import lab_resources
        return lab_resources()
    if name not in SCENARIOS:
        raise ValueError('Choose lab, monkey or dog')
    repo = Path(repository).resolve()
    revision = _read_revision(repo) if verify_revision else 'fixture'
    if verify_revision and revision != EXPECTED_COMMIT:
        raise ValueError('InnoStar revision changed; review it before loading this adapter')
    folder = repo / SCENARIOS[name]
    paths = {'environment': folder / 'environment.xml', 'scene': folder / 'scene.json',
             'animal_motion': repo / 'sim/animal_motion.py'}
    for path in paths.values():
        if not path.is_file():
            raise ValueError('Missing animal-room resource: ' + str(path))
    return dict(paths, repository=repo, revision=revision)


def _absolute_asset_paths(tree, source):
    """Keep per-file mesh/texture bases when compiling an XML string."""
    compiler = tree.find('compiler')
    directories = {}
    if compiler is not None:
        for kind in ('mesh', 'texture'):
            directories[kind] = compiler.attrib.pop(kind + 'dir', '')
    for node in tree.iter():
        file = node.get('file')
        if file:
            path = Path(file)
            if not path.is_absolute():
                path = Path(source).parent / directories.get(node.tag, '') / path
            node.set('file', str(path.resolve()))


def robot_only_xml(path=DEFAULT_MODEL, *, add_estimated_camera=True):
    """Return a robot-only XML string; the source file is never edited."""
    source = Path(path).resolve(strict=True)
    tree = ET.parse(source).getroot()
    world = tree.find('worldbody')
    if world is None:
        raise ValueError('Dengo model has no worldbody')
    base = world.find("body[@name='base_link']")
    if base is None:
        raise ValueError('Dengo model must contain base_link')
    if tree.find('actuator') is not None and len(tree.find('actuator')):
        raise ValueError('The Dengo display model must not contain robot actuators')
    for node in list(world):
        if node is not base:
            world.remove(node)
    for tag in ('visual', 'option', 'statistic', 'keyframe'):
        node = tree.find(tag)
        if node is not None:
            tree.remove(node)
    asset = tree.find('asset')
    if asset is not None:
        for node in list(asset):
            if node.tag == 'texture' and node.get('type') == 'skybox':
                asset.remove(node)
    if add_estimated_camera:
        optical = base.find(".//body[@name='zed2i_left_optical_frame']")
        if optical is not None:
            # ROS optical: +Z forward/+Y down. MuJoCo: -Z forward/+Y up.
            # Position is the supplied CAD frame; FOV is a display placeholder.
            ET.SubElement(optical, 'camera', name='dengo_left_estimated',
                          quat='0 1 0 0', fovy='70')
    _absolute_asset_paths(tree, source)
    tree.set('model', 'Dengo robot-only kinematic display')
    return ET.tostring(tree, encoding='unicode')


def environment_xml(path, *, detail='full'):
    """Optionally decimate thin visual cage rods, never collision/animal geoms."""
    if detail not in ('full', 'reduced'):
        raise ValueError('Scene detail must be full or reduced')
    source = Path(path).resolve(strict=True)
    tree = ET.parse(source).getroot()
    counts = {}
    removed = 0
    if detail == 'reduced':
        for parent in tree.iter():
            # Current cage bars are direct worldbody geoms. Never decimate an
            # animal/door subtree, even if a future part shares a name pattern.
            if parent.tag != 'worldbody':
                continue
            for node in list(parent):
                name = node.get('name', '')
                if (node.tag != 'geom' or '__' not in name
                        or node.get('type') not in ('cylinder', 'capsule')
                        or node.get('contype', '1') != '0'
                        or node.get('conaffinity', '1') != '0'):
                    continue
                size = node.get('size', '').split()
                if not size or float(size[0]) > .005:
                    continue
                cage = name.split('__', 1)[0]
                counts[cage] = counts.get(cage, 0) + 1
                if counts[cage] % 4:
                    parent.remove(node)
                    removed += 1
    _absolute_asset_paths(tree, source)
    return ET.tostring(tree, encoding='unicode'), removed


def _animal_motion_class(path):
    # AnimalMotion is self-contained; avoid adding a generic `sim` package to
    # sys.path or importing upstream door/socket control as a side effect.
    spec = importlib.util.spec_from_file_location('dengo_innostar_animal_motion', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.AnimalMotion


def apply_render_profile(renderer,mj):
    """Disable costly optional passes, preserving all scene/robot geometry.

    Call once after Renderer construction; mjv_updateScene preserves these
    scene flags. Fixture renderers without flags are explicitly reported.
    """
    changed=[];unsupported=[]
    for name in ('mjRND_SHADOW','mjRND_REFLECTION'):
        try:
            renderer.scene.flags[getattr(mj.mjtRndFlag,name)]=0
            changed.append(name)
        except (AttributeError,TypeError,IndexError,ValueError):unsupported.append(name)
    return dict(profile='interactive_geometry_preserved',applied=not unsupported,
                disabled_passes=changed,unsupported_flags=unsupported,
                geometry_changed=False,physics_changed=False)


def apply_facility_colors(model):
    """Neutral display colors for facility surfaces; no geometry/physics edits.

    Applied after cache load, so source assets and cached models stay intact.
    Camera images from physical devices never pass through this function.
    """
    import numpy as np
    palette = (((.47, .60, .55), (.51, .53, .57)),
               ((.35, .48, .47), (.37, .40, .45)),
               ((.04, .31, .33), (.16, .21, .30)),
               ((.84, .86, .83), (.84, .85, .87)))
    colors = model.geom_rgba
    count = 0
    for original, replacement in palette:
        indices = np.flatnonzero(np.all(np.isclose(colors[:, :3], original, atol=1e-5), axis=1))
        indices = [i for i in indices if not (model.geom(int(i)).name or '').startswith(PREFIX)]
        colors[indices, :3] = replacement
        count += len(indices)
    return dict(palette='neutral_blue_gray', recolored_geoms=count,
                geometry_changed=False, physics_changed=False)


def choose_follow_camera(pose,camera):
    """Choose a display orbit angle with clear rays to the virtual robot.

    Tests eight azimuths around the caller's preferred angle, keeping its
    distance/elevation/lookat. Only camera.azimuth changes. Closed simulated
    doors and walls stay visible and participate in ray checks. This is display
    framing, not navigation clearance or calibrated sensor visibility.
    """
    try:
        import numpy as np
        target=np.asarray(camera.lookat,dtype=float).copy()
        preferred=float(camera.azimuth);distance=float(camera.distance);elevation=float(camera.elevation)
        if (target.shape!=(3,) or not np.isfinite(target).all() or not _finite(preferred)
                or not _finite(distance) or distance<=0 or not _finite(elevation)):
            raise ValueError('Invalid display camera')
        groups=np.array([1,1,1,0,1,1],dtype=np.uint8)
        targets=[target+np.array([0.,0.,z]) for z in (-.6,0.,.75)]
        results=[];angle_e=math.radians(elevation)
        for offset in (0.,-45.,45.,-90.,90.,-135.,135.,180.):
            azimuth=preferred+offset;angle=math.radians(azimuth)
            eye=target-distance*np.array([math.cos(angle_e)*math.cos(angle),
                                          math.cos(angle_e)*math.sin(angle),math.sin(angle_e)])
            clear=0;occluders=[]
            for point in targets:
                ray=point-eye;length=float(np.linalg.norm(ray))
                hit=np.array([-1],dtype=np.int32)
                at=pose.mj.mj_ray(pose.model,pose.data,eye,ray/length,groups,True,-1,hit)
                name=pose.model.geom(int(hit[0])).name if hit[0]>=0 else None
                if at<0 or at>=length-.03 or (name or '').startswith(pose.prefix):clear+=1
                elif name not in occluders:occluders.append(name)
            results.append(dict(azimuth=azimuth,clear_rays=clear,occluders=occluders,offset_deg=offset))
            if clear==len(targets):break
        best=max(results,key=lambda row:(row['clear_rays'],-abs(row['offset_deg'])))
        camera.azimuth=best['azimuth']
        return dict(applied=True,azimuth=float(camera.azimuth),distance=distance,elevation=elevation,
                    clear_target_rays=best['clear_rays'],target_ray_count=len(targets),
                    occluded=best['clear_rays']<len(targets),candidates=results,
                    geometry_changed=False,physical_sensor_visibility_verified=False)
    except (AttributeError,TypeError,IndexError,ValueError) as exc:
        return dict(applied=False,reason=str(exc),geometry_changed=False,
                    physical_sensor_visibility_verified=False)


def _file_sha256(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):digest.update(block)
    return digest.hexdigest()


def _model_cache_key(environment_xml_text,robot_xml_text,scene_text,*,compiler_threads=True):
    """Bind binary cache to full source contents, including meshes/textures."""
    sources={}
    for text in (environment_xml_text,robot_xml_text):
        for node in ET.fromstring(text).iter():
            if node.get('file'):
                path=Path(node.get('file')).resolve(strict=True)
                sources[str(path)]=_file_sha256(path)
    manifest=dict(version=CACHE_VERSION,mujoco_version='3.16.0',
        compiler_threads=bool(compiler_threads),assets=sources,
        environment_xml_sha256=hashlib.sha256(environment_xml_text.encode()).hexdigest(),
        robot_xml_sha256=hashlib.sha256(robot_xml_text.encode()).hexdigest(),
        scene_sha256=hashlib.sha256(scene_text.encode()).hexdigest())
    key=hashlib.sha256(json.dumps(manifest,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    return key,manifest


def _cache_paths(directory,key):
    directory=Path(directory).expanduser().resolve()
    if any(directory==p or p in directory.parents for p in map(Path,('/run','/dev','/proc','/sys'))):
        raise ValueError('Compiled display cache must be outside runtime/device directories')
    if len(key)!=64 or any(c not in '0123456789abcdef' for c in key):
        raise ValueError('Invalid compiled display cache key')
    return directory/(key+'.mjb'),directory/(key+'.json')


def _load_cached_model(directory,key):
    """Only accept a complete checksum-matched cache pair created locally."""
    import mujoco
    binary,metadata=_cache_paths(directory,key)
    if not binary.is_file() or not metadata.is_file():return None
    try:
        if metadata.stat().st_size>1024*1024:return None
        record=json.loads(metadata.read_text())
        if (record.get('key')!=key or record.get('version')!=CACHE_VERSION
                or not 0<binary.stat().st_size<=1024**3
                or binary.stat().st_size!=record.get('bytes')
                or _file_sha256(binary)!=record.get('binary_sha256')):return None
        return mujoco.MjModel.from_binary_path(str(binary))
    except (OSError,ValueError,KeyError):return None


def _save_cached_model(directory,key,model,manifest):
    import mujoco
    binary,metadata=_cache_paths(directory,key)
    binary.parent.mkdir(parents=True,exist_ok=True,mode=0o700)
    fd,temporary=tempfile.mkstemp(prefix='.'+key+'.',suffix='.mjb',dir=binary.parent)
    os.close(fd);temporary=Path(temporary)
    info=None
    try:
        mujoco.mj_saveModel(model,str(temporary))
        record=dict(version=CACHE_VERSION,key=key,bytes=temporary.stat().st_size,
                    binary_sha256=_file_sha256(temporary),source_manifest=manifest)
        fd,info=tempfile.mkstemp(prefix='.'+key+'.',suffix='.json',dir=binary.parent)
        with os.fdopen(fd,'w') as stream:
            json.dump(record,stream,sort_keys=True,allow_nan=False)
        os.replace(temporary,binary);os.replace(info,metadata)
    finally:
        temporary.unlink(missing_ok=True)
        if info is not None:Path(info).unlink(missing_ok=True)


def release_display_memory(*,clear_compiler_cache=True):
    """Collect detached native wrappers and release free glibc heap pages.

    Called only at scene-load/release boundaries, never each display frame.
    mj_clearCache clears compiler input assets, separate from compiled MjModel
    buffers. malloc_trim releases unused allocations; neither invalidates live
    model, renderer or NumPy buffers. Do not call during an active compilation.
    Non-glibc hosts simply retain allocator pages.
    """
    import gc
    report=dict(malloc_trim_supported=False,compiler_cache_cleared=False)
    if clear_compiler_cache:
        try:
            import mujoco
            cache=mujoco.mj_getCache()
            report['compiler_cache_before_bytes']=mujoco.mj_getCacheSize(cache)
            mujoco.mj_clearCache(cache)
            report.update(compiler_cache_cleared=True,
                          compiler_cache_after_bytes=mujoco.mj_getCacheSize(cache))
        except AttributeError:pass
    report['gc_collected']=gc.collect()
    try:
        import ctypes
        library=ctypes.CDLL(None)
        trim=library.malloc_trim
        trim.argtypes=[ctypes.c_size_t];trim.restype=ctypes.c_int
        report.update(malloc_trim_supported=True,malloc_trim_released=bool(trim(0)))
    except (AttributeError,OSError):pass
    return report


def _compile_composed_model(environment_text,robot_text,spawn,compiler_threads):
    """Keep large MjSpec/mesh workspaces outside the cache-serialization scope."""
    import mujoco
    environment=mujoco.MjSpec.from_string(environment_text)
    environment.compiler.usethread=bool(compiler_threads)
    robot=mujoco.MjSpec.from_string(robot_text)
    robot.compiler.usethread=bool(compiler_threads)
    x,y,yaw=spawn
    frame=environment.worldbody.add_frame(pos=[x,y,0.],
                                         quat=[math.cos(yaw/2),0.,0.,math.sin(yaw/2)])
    environment.attach(robot,frame=frame,prefix=PREFIX)
    # The returned MjModel owns its buffers independently of both MjSpec trees.
    # Function-local native wrappers are released before the caller saves MJB.
    return environment.compile()


class AnimalRoomPose:
    """Named robot ownership within a composed, kinematic-only facility scene.

    Constructor accepts a compiled model to keep structural tests lightweight.
    Application callers normally use load_scenario(). OpenGL is not created here,
    so construction can happen in the UI's scene-loading worker.
    """
    def __init__(self, model, *, scenario_id, scene, model_path, model_sha256,
                 mimics=(), prefix=PREFIX, animal_motion_factory=None, metadata=None,
                 kinematic_only=True):
        import mujoco
        self.mj = mujoco
        self.model = model
        self.data = mujoco.MjData(model)
        self.scenario_id = scenario_id
        self.scene = scene
        self.prefix = prefix
        self.model_path = Path(model_path).resolve()
        self.model_sha256 = model_sha256
        self.kinematic_only=bool(kinematic_only)
        self.spawn = list(scene['robot_spawn'])
        self.metadata = dict(metadata or {}, scenario_id=scenario_id,
                             backend='simulation_kinematic', physical_execution=False,
                             dynamics_validated=False, camera_calibrated=False,
                             forward_mode='position_only' if self.kinematic_only else 'full_forward',
                             contacts_computed=not self.kinematic_only)
        self.mimics = list(mimics)
        self.slaves = {row['joint'] for row in self.mimics}
        self.joints = {}
        self._robot_joint_ids = []
        self._robot_qpos = []
        self._robot_dofs = []
        self._door_specs = {door['id']: door for door in scene.get('doors', [])}
        allowed = {door['actuator'] for door in self._door_specs.values() if 'actuator' in door}
        if any(model.actuator(i).name not in allowed for i in range(model.nu)):
            raise ValueError('Only declared simulated door actuators may exist in an animal-room display')
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, prefix + 'floating_base_joint')
        if jid < 0 or int(model.jnt_type[jid]) != int(mujoco.mjtJoint.mjJNT_FREE):
            raise ValueError('Composed Dengo floating-base joint is missing')
        self.base_adr = int(model.jnt_qposadr[jid])
        for i in range(model.njnt):
            name = model.joint(i).name or ''
            if not name.startswith(prefix):
                continue
            self._robot_joint_ids.append(i)
            free = int(model.jnt_type[i]) == int(mujoco.mjtJoint.mjJNT_FREE)
            if not free and int(model.jnt_type[i]) not in (int(mujoco.mjtJoint.mjJNT_HINGE),
                                                        int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise ValueError('Unsupported Dengo display joint: ' + name)
            address, dof = int(model.jnt_qposadr[i]), int(model.jnt_dofadr[i])
            self._robot_qpos.extend(range(address, address + (7 if free else 1)))
            self._robot_dofs.extend(range(dof, dof + (6 if free else 1)))
            if not free:
                self.joints[name[len(prefix):]] = address
        for row in self.mimics:
            if row['joint'] not in self.joints or row['source'] not in self.joints:
                raise ValueError('Hand mimic references a missing robot joint')
        self._doors = {}
        for name, door in self._door_specs.items():
            joint = model.joint(door['joint'])
            if joint.name.startswith(prefix) or int(joint.type[0]) != int(mujoco.mjtJoint.mjJNT_HINGE):
                raise ValueError('Door ownership must reference an environment hinge')
            angle = door['open_angle_rad']
            if not _finite(angle) or angle <= 0:
                raise ValueError('Invalid simulated door open angle')
            self._doors[name] = (int(joint.qposadr[0]), int(joint.dofadr[0]), float(angle))
        self.default_qpos = self.data.qpos.copy()
        self._animal_factory = animal_motion_factory
        self._animal_seed = 20260923
        self._animals = animal_motion_factory(model, scene, seed=self._animal_seed) if animal_motion_factory else None
        self._environment_time = 0.
        self._obstacles = []
        self.set_environment_time(0.)

    def _forward(self):
        """Compute display transforms without solving unused dynamics/contacts.

        Collision proxies remain in the unchanged model. Geometry validation
        uses those bounds and rays explicitly; it never treats data.contact as
        a physics certificate. Full forward remains available for comparison.
        """
        if self.kinematic_only:
            self.mj.mj_kinematics(self.model,self.data)
            self.mj.mj_comPos(self.model,self.data)
            self.mj.mj_camlight(self.model,self.data)
        else:
            self.mj.mj_forward(self.model,self.data)

    def _prepare_robot_pose(self, frame):
        """Validate a robot frame and build qpos without changing scene state."""
        if not isinstance(frame, dict) or not isinstance(frame.get('joints'), dict):
            raise ValueError('Expected named robot pose frame')
        qpos = self.data.qpos.copy()
        qpos[self._robot_qpos] = self.default_qpos[self._robot_qpos]
        for name, value in frame['joints'].items():
            if name not in self.joints or name in self.slaves or not _finite(value):
                raise ValueError('Invalid active robot joint: ' + str(name))
            qpos[self.joints[name]] = value
        base = frame.get('base_pose')
        if base is not None:
            if not isinstance(base, dict):
                raise ValueError('Invalid world-frame robot base pose')
            xyz, quat = base.get('xyz'), base.get('quaternion_wxyz')
            if (not isinstance(xyz, (list, tuple)) or len(xyz) != 3
                    or not isinstance(quat, (list, tuple)) or len(quat) != 4
                    or not all(_finite(v) for v in list(xyz) + list(quat))):
                raise ValueError('Invalid world-frame robot base pose')
            norm = math.hypot(*quat)
            if not math.isfinite(norm) or norm < 1e-12:
                raise ValueError('Robot base quaternion norm must be finite and nonzero')
            qpos[self.base_adr:self.base_adr + 7] = list(xyz) + [v / norm for v in quat]
        for row in self.mimics:
            value = row['multiplier'] * float(qpos[self.joints[row['source']]]) + row['offset']
            if not math.isfinite(value):
                raise ValueError('Nonfinite hand mimic value: ' + row['joint'])
            qpos[self.joints[row['joint']]] = value
        return qpos

    def _commit_robot_pose(self, qpos):
        self.data.qpos[self._robot_qpos] = qpos[self._robot_qpos]
        self.data.qvel[self._robot_dofs] = 0.

    def _outside_robot_ranges(self):
        return [self.model.joint(i).name[len(self.prefix):] for i in self._robot_joint_ids
                if self.model.jnt_limited[i]
                and not self.model.jnt_range[i, 0] - 1e-9 <= self.data.qpos[self.model.jnt_qposadr[i]]
                <= self.model.jnt_range[i, 1] + 1e-9]

    def apply(self, frame):
        """Atomically apply robot pose, preserving environment qpos/qvel/mocap."""
        self._commit_robot_pose(self._prepare_robot_pose(frame))
        self._forward()
        return self._outside_robot_ranges()

    def apply_scene_frame(self, frame, environment_time, door_fractions):
        """Apply one display frame with a single forward-kinematics update.

        Robot, time and every supplied door entry are validated before changing
        scene data. Unmentioned doors preserve position/velocity, and actuator
        controls are never written. This remains kinematic display, not mj_step.
        """
        qpos = self._prepare_robot_pose(frame)
        seconds = self._validate_environment_time(environment_time)
        if not isinstance(door_fractions, dict):
            raise ValueError('Door fractions must be a named mapping')
        updates = [self._prepare_door_fraction(name, fraction)
                   for name, fraction in door_fractions.items()]
        self._commit_robot_pose(qpos)
        for address, dof, angle in updates:
            self.data.qpos[address] = angle
            self.data.qvel[dof] = 0.
        self._set_environment_time(seconds)
        self._forward()
        return self._outside_robot_ranges()

    def frame(self):
        return {'joints': {name: float(self.data.qpos[adr]) for name, adr in self.joints.items()
                           if name not in self.slaves},
                'base_pose': {'xyz': self.data.qpos[self.base_adr:self.base_adr + 3].tolist(),
                              'quaternion_wxyz': self.data.qpos[self.base_adr + 3:self.base_adr + 7].tolist()}}

    @staticmethod
    def _validate_environment_time(seconds):
        if not _finite(seconds) or not 0 <= seconds <= 86400:
            raise ValueError('Simulation time must be finite and within one day')
        return float(seconds)

    def _set_environment_time(self, seconds):
        if seconds < self._environment_time and self._animal_factory:
            self._animals = self._animal_factory(self.model, self.scene, seed=self._animal_seed)
        self._environment_time = seconds
        self.data.time = seconds
        if self._animals:
            self._animals.update(self.data, seconds)

    def set_environment_time(self, seconds):
        self._set_environment_time(self._validate_environment_time(seconds))
        self._forward()

    def _prepare_door_fraction(self, door_id, fraction):
        if not isinstance(door_id, str) or door_id not in self._doors:
            raise ValueError('Unknown simulated door: ' + str(door_id))
        if not _finite(fraction) or not 0 <= fraction <= 1:
            raise ValueError('Door fraction must be within 0..1')
        address, dof, angle = self._doors[door_id]
        return address, dof, float(fraction) * angle

    def set_door_fraction(self, door_id, fraction):
        address, dof, angle = self._prepare_door_fraction(door_id, fraction)
        self.data.qpos[address] = angle
        self.data.qvel[dof] = 0.
        self._forward()

    @property
    def door_fractions(self):
        return {name: float(self.data.qpos[address]) / angle
                for name, (address, _dof, angle) in self._doors.items()}

    def camera_info(self):
        name = self.prefix + 'dengo_left_estimated'
        cid = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_CAMERA, name)
        if cid < 0:
            return {'available': False, 'calibrated': False, 'source': 'CAD_proxy'}
        return {'available': True, 'name': name, 'calibrated': False, 'source': 'CAD_proxy',
                'position_m': self.data.cam_xpos[cid].tolist(),
                'rotation_world_from_camera': self.data.cam_xmat[cid].reshape(3, 3).tolist(),
                'vertical_fov_deg': float(self.model.cam_fovy[cid])}

    def set_obstacles(self, obstacles):
        """Replace offline circular obstacle overlays, without editing the model.

        The renderer may draw cylinders from ``obstacles`` as user geoms. They
        are semantic simulated obstacles, never physical sensor measurements.
        Validation and mission planning consume the same copied metadata.
        """
        if not isinstance(obstacles, list) or len(obstacles) > 64:
            raise ValueError('Supply at most 64 simulated obstacles')
        clean = []
        for row in obstacles:
            if (not isinstance(row, dict) or set(row) != {'id', 'x', 'y', 'radius_m'}
                    or not isinstance(row['id'], str) or not 0 < len(row['id']) <= 128
                    or not all(_finite(row[k]) for k in ('x', 'y', 'radius_m'))
                    or abs(row['x']) > 1e6 or abs(row['y']) > 1e6
                    or not .01 <= row['radius_m'] <= 5.):
                raise ValueError('Invalid simulated obstacle')
            clean.append(dict(id=row['id'], x=float(row['x']), y=float(row['y']),
                              radius_m=float(row['radius_m'])))
        if len({r['id'] for r in clean}) != len(clean):
            raise ValueError('Simulated obstacle IDs must be unique')
        self._obstacles = clean
        return self.obstacles

    @property
    def obstacles(self):
        return [dict(row) for row in self._obstacles]

    def close(self):
        """No sockets, threads or device resources are owned by this adapter."""


def load_scenario(name, *, detail='reduced', robot_model=DEFAULT_MODEL,
                  repository=UPSTREAM, verify_revision=True, cache=True,
                  cache_dir=DEFAULT_CACHE, compiler_threads=True, kinematic_only=True):
    """Compose a facility synchronously; callers may run this in a Qt worker."""
    import mujoco
    if mujoco.__version__ != '3.16.0':
        raise ValueError('Use .venv-whole-robot with MuJoCo 3.16.0')
    resources = scenario_resources(name, repository=repository, verify_revision=verify_revision)
    scene_text=resources['scene'].read_text()
    scene = json.loads(scene_text)
    env_xml, removed = environment_xml(resources['environment'], detail=detail)
    robot_xml = robot_only_xml(robot_model)
    clock=time.perf_counter()
    digest,manifest=_model_cache_key(env_xml,robot_xml,scene_text,compiler_threads=compiler_threads)
    timings={'source_hash_s':time.perf_counter()-clock};clock=time.perf_counter()
    model=_load_cached_model(cache_dir,digest) if cache else None
    timings['cache_read_s']=time.perf_counter()-clock
    cache_hit=model is not None;cache_error=None;compiled_model_reloaded=False
    if model is None:
        release_display_memory()
        clock=time.perf_counter()
        model=_compile_composed_model(env_xml,robot_xml,scene['robot_spawn'],compiler_threads)
        timings['compile_s']=time.perf_counter()-clock
        # The binary writer can allocate a model-sized temporary. Never overlap
        # that with the much larger parsed/compiled mesh workspaces above.
        timings['after_compile_release']=release_display_memory()
        if cache:
            clock=time.perf_counter()
            try:_save_cached_model(cache_dir,digest,model,manifest)
            except OSError as exc:cache_error=str(exc)
            timings['cache_write_s']=time.perf_counter()-clock
            if cache_error is None:
                # Source compilation retains additional native mesh workspace
                # while its model lives, even after MjSpec/asset-cache cleanup.
                # A verified binary reload has the same model arrays with a
                # much smaller resident footprint. Never overlap both models.
                model=None
                timings['before_binary_reload_release']=release_display_memory()
                clock=time.perf_counter()
                model=_load_cached_model(cache_dir,digest)
                timings['binary_reload_s']=time.perf_counter()-clock
                if model is None:
                    raise ValueError('Compiled display cache failed verification after save; reload the scene to retry')
                compiled_model_reloaded=True
    timings['before_data_release']=release_display_memory()
    metadata = {'source_commit': resources['revision'], 'scene_detail': detail,
                'scene_sha256': hashlib.sha256(resources['scene'].read_bytes()).hexdigest(),
                'removed_visual_rods': removed, 'environment_path': str(resources['environment']),
                'robot_path': str(Path(robot_model).resolve()), 'estimated_camera': 'CAD frame, uncalibrated FOV'}
    metadata.update(cache_hit=cache_hit,cache_enabled=bool(cache),cache_error=cache_error,
                    compiler_threads=bool(compiler_threads),source_asset_count=len(manifest['assets']),
                    compiled_model_reloaded=compiled_model_reloaded)
    metadata['load_timings']=timings
    metadata['display_colors']=apply_facility_colors(model)
    result = AnimalRoomPose(model, scenario_id=name, scene=scene,
                           model_path=resources['environment'], model_sha256=digest,
                           mimics=json.loads(DEFAULT_MIMICS.read_text()),
                           animal_motion_factory=(_animal_motion_class(resources['animal_motion'])
                                                  if resources.get('animal_motion') else None),
                           metadata=metadata,kinematic_only=kinematic_only)
    return result
