"""Bounded, read-only geometric visibility of a named simulated animal.

This is simulator ground truth, not a camera image classifier or evidence of
physical perception. Call after the displayed pose has been forwarded, at a
mission milestone (not every render tick). Neither model nor data is mutated.
"""
import math

import numpy as np


class SimAnimalVisibility:
    """Cache target geometry and cast at most five visible-geometry rays.

``evaluate(target)`` accepts a scene inspection target with compartment_id.
The actual robot camera pose and current animal geom transforms are used, not
the plan's candidate_view. A positive result means at least one sampled point
is in the approximate camera frustum and the first hit belongs to the animal.
Negative results are inconclusive: five samples do not exhaust its silhouette.
"""
    def __init__(self, pose, *, aspect=16/9, max_rays=5):
        self.pose = pose
        self.aspect = float(aspect)
        if not math.isfinite(self.aspect) or not .25 <= self.aspect <= 4:
            raise ValueError('Invalid simulated camera aspect ratio')
        if type(max_rays) is not int or not 1 <= max_rays <= 5:
            raise ValueError('Visibility ray budget must be 1..5')
        self.max_rays = max_rays
        self._targets = {}
        self.groups = np.array([1, 1, 1, 0, 1, 1], dtype=np.uint8)

    def _target_geoms(self, compartment):
        if compartment in self._targets:
            return self._targets[compartment]
        pose = self.pose
        model, mj = pose.model, pose.mj
        animals = [row for row in pose.scene.get('animal_instances', [])
                   if row.get('compartment_id') == compartment]
        if len(animals) != 1:
            self._targets[compartment] = None
            return None
        animal = animals[0]
        body = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, str(animal.get('id', '')))
        if body < 0:
            self._targets[compartment] = None
            return None
        bodies = {body}
        # MuJoCo body IDs are in tree order; support future articulated animals.
        for bid in range(body+1, model.nbody):
            if int(model.body_parentid[bid]) in bodies:
                bodies.add(bid)
        owned = set(np.flatnonzero(np.isin(model.geom_bodyid, list(bodies))).tolist())
        visible = [gid for gid in owned if 0 <= int(model.geom_group[gid]) < 6
                   and self.groups[int(model.geom_group[gid])]
                   and float(model.geom_rgba[gid, 3]) > 0.]
        preferred = {'head': 0, 'body': 1, 'torso': 1, 'chest': 2,
                     'neck': 3, 'pelvis': 4, 'muzzle': 5}
        def order(gid):
            name = (model.geom(gid).name or '').rsplit('__', 1)[-1]
            return (preferred.get(name, 10), -float(model.geom_rbound[gid]), gid)
        result = (animal, owned, sorted(visible, key=order))
        self._targets[compartment] = result
        return result

    def evaluate(self, target):
        pose = self.pose
        compartment = target.get('compartment_id') if isinstance(target, dict) else None
        result = dict(visible=False, evidence='not_evaluated', source='simulation_geometry',
                      physical_visibility_verified=False, camera_calibrated=False,
                      animal_label='animal', compartment_id=compartment,
                      tested_rays=0, in_fov_samples=0, clear_hits=0,
                      hit_geom=None, occluders=[], aspect_ratio_assumption=self.aspect)
        if not isinstance(compartment, str) or not 0 < len(compartment) <= 128:
            return dict(result, evidence='target_compartment_missing')
        if not pose.scene.get('animal_instances'):
            return dict(result, evidence='scene_has_no_animals')
        info = pose.camera_info()
        if not info.get('available'):
            return dict(result, evidence='robot_camera_missing')
        target_geoms = self._target_geoms(compartment)
        if target_geoms is None:
            return dict(result, evidence='target_animal_missing_or_ambiguous')
        animal, owned, candidates = target_geoms
        species = animal.get('species')
        label = ('beagle' if species == 'beagle' else
                 'macaque' if getattr(pose, 'scenario_id', None) == 'monkey' else 'animal')
        result.update(animal_id=animal.get('id'), animal_label=label,
                      camera_name=info.get('name'))
        eye = np.asarray(info['position_m'], dtype=float)
        rotation = np.asarray(info['rotation_world_from_camera'], dtype=float)
        fovy = float(info['vertical_fov_deg'])
        if (eye.shape != (3,) or rotation.shape != (3, 3) or not np.isfinite(eye).all()
                or not np.isfinite(rotation).all() or not math.isfinite(fovy) or not 1 < fovy < 179):
            return dict(result, evidence='invalid_camera_transform')
        half_y = math.tan(math.radians(fovy)/2.)
        # Existing CAD optical origin is behind its own lens cover. Exclude that
        # exact mount body only; retain robot arms, cage bars, walls and doors.
        assembly = pose.mj.mj_name2id(pose.model, pose.mj.mjtObj.mjOBJ_BODY,
                                     getattr(pose, 'prefix', 'robot/')+'zed2i_mount_link')
        result['excluded_sensor_assembly'] = (pose.model.body(assembly).name if assembly >= 0 else None)
        result['sampled_geoms'] = []
        for gid in candidates:
            if result['tested_rays'] >= self.max_rays:
                break
            world = (pose.data.geom_xpos[gid] +
                     pose.data.geom_xmat[gid].reshape(3, 3)@pose.model.geom_aabb[gid, :3])
            ray = world-eye
            distance = float(np.linalg.norm(ray))
            if not math.isfinite(distance) or distance <= 1e-6:
                continue
            local = rotation.T@ray
            forward = -local[2]
            inside = (forward > 0 and abs(local[1]) <= forward*half_y
                      and abs(local[0]) <= forward*half_y*self.aspect)
            if not inside:
                continue
            result['in_fov_samples'] += 1
            hit = np.array([-1], dtype=np.int32)
            depth = pose.mj.mj_ray(pose.model, pose.data, eye, ray/distance,
                                   self.groups, True, assembly, hit)
            result['tested_rays'] += 1
            result['sampled_geoms'].append(pose.model.geom(gid).name)
            hit_id = int(hit[0])
            name = pose.model.geom(hit_id).name if hit_id >= 0 else None
            if depth >= 0 and hit_id in owned:
                result.update(visible=True, evidence='animal_surface_first_hit_in_camera_frustum',
                              clear_hits=1, hit_geom=name, hit_distance_m=float(depth))
                break
            if name and name not in result['occluders']:
                result['occluders'].append(name)
        if not result['visible']:
            result['evidence'] = ('sampled_animal_points_occluded_or_missed' if result['tested_rays']
                                  else 'animal_samples_outside_camera_frustum')
        return result
