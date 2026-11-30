"""Raw MuJoCo RGB / ideal metric optical-axis depth and optional Tk controls.

Select MUJOCO_GL before importing mujoco: glfw with the desktop viewer, egl for
headless rendering. Tk and Pillow are imported only when gui=True. No actuator
writes occur in this module. All GUI methods must run on the main thread;
key_callback alone is safe to call from the MuJoCo viewer callback thread.
"""
from __future__ import annotations

from contextlib import contextmanager
import os
from queue import Empty, SimpleQueue
import threading
import time
import warnings

import mujoco
import numpy as np


@contextmanager
def _restore_glfw_context():
    """Renderer owns its GL context; preserve the caller's desktop context."""
    glfw = previous = None
    if os.environ.get('MUJOCO_GL', 'glfw').lower() == 'glfw':
        import glfw
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            previous = glfw.get_current_context()
    try:
        yield
    finally:
        if glfw is not None:
            glfw.make_context_current(previous)


def colorize_depth(depth_m, near=.2, far=8.):
    """Fixed metric colour scale: near red, middle green, far blue.

    Values below near are white; values above far, nonfinite, or nonpositive are
    black. This display transform never modifies the raw metric depth array.
    """
    if not 0 < near < far:
        raise ValueError('Require 0 < near < far.')
    depth = np.asarray(depth_m)
    t = np.clip(np.nan_to_num((depth-near)/(far-near), nan=0., posinf=1., neginf=0.), 0, 1)
    stops = np.array([[240, 54, 40], [245, 215, 50], [55, 200, 110],
                      [35, 160, 220], [45, 55, 160]], float)
    index = np.minimum((t*4).astype(int), 3)
    fraction = (t*4-index)[..., None]
    rgb = ((1-fraction)*stops[index]+fraction*stops[index+1]).astype(np.uint8)
    rgb[(depth > 0) & (depth < near)] = 255
    rgb[(depth <= 0) | (depth > far) | ~np.isfinite(depth)] = 0
    return rgb


class CameraViews:
    joint_names = ('torso_lift', 'head_pan', 'head_tilt')

    def __init__(self, model, camera='zed_left', gui=True, width=640, height=360,
                 depth_near=.2, depth_far=8., deadman_s=.25):
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera) < 0:
            raise ValueError(f'Camera not found: {camera}')
        self.model, self.camera = model, camera
        self.width, self.height = width, height
        self.near, self.far, self.deadman_s = depth_near, depth_far, deadman_s
        self.gui, self._alive = gui, True
        self._owner = threading.get_ident()
        self.mode, self.paused, self.camera_follow = 'auto', False, True
        self._events, self._keys = SimpleQueue(), {}
        self._joint_state = {name: 0. for name in self.joint_names}
        self._joint_targets = self._joint_state.copy()
        self._updating_sliders = False
        self._root = self._depth_window = None
        self._sliders = {}
        self._last_rgb = self._last_depth = None
        with _restore_glfw_context():
            self._renderer = mujoco.Renderer(model, width=width, height=height,
                                            max_geom=max(10000, model.ngeom+100))
        if gui:
            try:
                self._create_windows()
            except Exception:
                self.close()
                raise

    @property
    def alive(self):
        return self._alive

    def _check_thread(self):
        if threading.get_ident() != self._owner:
            raise RuntimeError('CameraViews GUI/render methods must run on their creating main thread.')

    def capture(self, model, data):
        """Return unannotated RGB uint8[H,W,3] and metric depth float32[H,W].

        MuJoCo's depth renderer converts the Z buffer to optical-axis metres.
        Background pixels can return the far clipping distance; they are not
        reliable surface measurements. The GUI marks returns beyond 8 m black.
        """
        self._check_thread()
        if not self.alive:
            raise RuntimeError('CameraViews is closed.')
        if model is not self.model:
            raise ValueError('capture must use the model passed to CameraViews.')
        with _restore_glfw_context():
            self._renderer.update_scene(data, camera=self.camera)
            self._renderer.disable_depth_rendering()
            rgb = self._renderer.render().copy()
            try:
                self._renderer.enable_depth_rendering()
                depth = self._renderer.render().copy()
            finally:
                self._renderer.disable_depth_rendering()
        return rgb, depth

    def set_joint_state(self, joint_positions):
        """Supply actual joint positions; entering manual copies these as targets."""
        self._check_thread()
        for name in self.joint_names:
            if name in joint_positions:
                self._joint_state[name] = float(joint_positions[name])
        if self.mode == 'auto':
            self._joint_targets.update(self._joint_state)
            self._sync_sliders()

    def key_callback(self, keycode):
        """Thread-safe adapter for mujoco.viewer.launch_passive(key_callback=...).

        GLFW callbacks supply key presses only. Movement expires after .25 s
        unless further presses/repeat events arrive; no Tk calls happen here.
        """
        self._events.put(('press', keycode, time.monotonic()))

    def _switch_mode(self):
        self.mode = 'manual' if self.mode == 'auto' else 'auto'
        self._keys.clear()
        if self.mode == 'manual':
            self._joint_targets.update(self._joint_state)
        self._sync_sliders()

    def _sync_sliders(self):
        self._updating_sliders = True
        try:
            for name, slider in self._sliders.items():
                # Tk ignores Scale.set() while disabled. Briefly enable it so
                # AUTO displays the actual joints and MANUAL starts at that pose.
                slider.configure(state='normal')
                slider.set(self._joint_targets[name])
                slider.configure(state='normal' if self.mode == 'manual' else 'disabled')
        finally:
            self._updating_sliders = False

    def _slider_changed(self, name, value):
        if self.mode == 'manual' and not self._updating_sliders:
            self._joint_targets[name] = float(value)

    def _process_key(self, key, stamp):
        if isinstance(key, int):
            key = chr(key).lower() if 0 <= key < 256 else ''
        key = str(key).lower()
        if key in ('space', ' '):
            self.paused = not self.paused
            self._keys.clear()
        elif key == 'm':
            self._switch_mode()
        elif key == 'g':
            self.camera_follow = not self.camera_follow
        elif key == 'p':
            self.paused = not self.paused
            self._keys.clear()
        elif key in ('w', 'a', 's', 'd') and self.mode == 'manual':
            self._keys[key] = stamp+self.deadman_s

    def poll_controls(self):
        self._check_thread()
        if self.gui and self.alive:
            try:
                self._root.update_idletasks()
                self._root.update()
            except self._tk.TclError:
                self.close()
        while True:
            try:
                event, key, stamp = self._events.get_nowait()
            except Empty:
                break
            if event == 'press':
                self._process_key(key, stamp)
            elif event == 'release':
                self._keys.pop(str(key).lower(), None)
            else:
                self._keys.clear()
        now = time.monotonic()
        self._keys = {key: expiry for key, expiry in self._keys.items() if expiry > now}
        v = w = 0.
        if self.alive and self.mode == 'manual' and not self.paused:
            v = .20*(int('w' in self._keys)-int('s' in self._keys))
            w = .60*(int('a' in self._keys)-int('d' in self._keys))
        if self.gui and self.alive:
            self._mode_button.configure(text=f'Mode: {self.mode.upper()} [M]')
            self._pause_button.configure(text='Resume [Space/P]' if self.paused else 'Pause [Space/P]')
        return {'mode': self.mode, 'paused': self.paused, 'twist': (v, w),
                'joint_targets': self._joint_targets.copy() if self.mode == 'manual' else {},
                'camera_follow': self.camera_follow}

    def _create_windows(self):
        import tkinter as tk
        from PIL import Image, ImageTk
        self._tk, self._Image, self._ImageTk = tk, Image, ImageTk
        self._root = root = tk.Tk()
        root.title('InnoStar | RGB camera and inspection controls')
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self._rgb_label = tk.Label(root)
        self._rgb_label.pack()
        self._status = tk.StringVar(value='Waiting for camera frame')
        tk.Label(root, textvariable=self._status, justify='left', anchor='w',
                 font=('TkFixedFont', 10), wraplength=self.width).pack(fill='x')
        controls = tk.Frame(root)
        controls.pack(fill='x')
        self._mode_button = tk.Button(controls, command=self._switch_mode)
        self._mode_button.pack(side='left')
        self._pause_button = tk.Button(controls, command=lambda: self.key_callback(32))
        self._pause_button.pack(side='left')
        tk.Button(controls, text='Follow [G]', command=lambda: self.key_callback(ord('G'))).pack(side='left')
        tk.Label(root, text='Manual: hold W/S forward/back, A/D turn. Release/focus loss stops.\n'
                 'Command expires after 0.25 s without a new key event.').pack()
        for name in self.joint_names:
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if aid >= 0 and self.model.actuator_ctrllimited[aid]:
                lo, hi = self.model.actuator_ctrlrange[aid]
            elif jid >= 0 and self.model.jnt_limited[jid]:
                lo, hi = self.model.jnt_range[jid]
            else:
                lo, hi = (0., .6) if name == 'torso_lift' else (-1.5, 1.5)
            unit = 'm' if name == 'torso_lift' else 'rad'
            slider = tk.Scale(root, from_=float(lo), to=float(hi), resolution=.005,
                              orient='horizontal', label=f'{name} ({unit})', length=self.width-30,
                              command=lambda value, joint=name: self._slider_changed(joint, value))
            slider.pack()
            self._sliders[name] = slider
        self._sync_sliders()
        self._depth_window = depth_window = tk.Toplevel(root)
        depth_window.title('InnoStar | Ideal metric depth (not ZED SDK)')
        depth_window.resizable(False, False)
        depth_window.geometry(f'+{self.width+50}+50')
        depth_window.protocol('WM_DELETE_WINDOW', self.close)
        self._depth_label = tk.Label(depth_window)
        self._depth_label.pack()
        strip = np.tile(np.linspace(self.near, self.far, self.width)[None, :], (18, 1))
        self._legend_image = ImageTk.PhotoImage(Image.fromarray(colorize_depth(strip, self.near, self.far)))
        tk.Label(depth_window, image=self._legend_image).pack()
        tk.Label(depth_window, text=f'{self.near:.1f} m (near/red)     optical-axis depth     '
                 f'{self.far:.1f} m (far/blue)\n'
                 f'White: 0 < depth < {self.near:g} m; black: >{self.far:g} m / nonfinite / <=0\n'
                 'Ideal MuJoCo Z-buffer; no stereo matching, confidence or ZED noise.').pack()
        for window in (root, depth_window):
            window.bind('<KeyPress>', lambda e: self._events.put(('press', e.keysym, time.monotonic())))
            window.bind('<KeyRelease>', lambda e: self._events.put(('release', e.keysym, time.monotonic())))
            window.bind('<FocusOut>', lambda e: self._events.put(('clear', '', time.monotonic())))

    def show(self, rgb, depth_m, metadata=None):
        self._check_thread()
        metadata = dict(metadata or {})
        if 'joint_positions' in metadata:
            self.set_joint_state(metadata['joint_positions'])
            for short, name in (('lift', 'torso_lift'), ('pan', 'head_pan'), ('tilt', 'head_tilt')):
                metadata.setdefault(short, self._joint_state[name])
        if not self.gui or not self.alive:
            return
        self._last_rgb = self._ImageTk.PhotoImage(self._Image.fromarray(np.asarray(rgb, dtype=np.uint8)))
        self._last_depth = self._ImageTk.PhotoImage(self._Image.fromarray(colorize_depth(depth_m, self.near, self.far)))
        self._rgb_label.configure(image=self._last_rgb)
        self._depth_label.configure(image=self._last_depth)
        fields = [('simulation_time_s', 't'), ('phase', 'phase'), ('room_id', 'room'), ('cage_id', 'cage'),
                  ('compartment_id', 'compartment'), ('dwell_remaining_s', 'dwell remaining'),
                  ('pan', 'pan'), ('tilt', 'tilt'), ('lift', 'lift'), ('backend', 'controller')]
        text = ' | '.join(f'{label}: {metadata[key]:.2f}' if isinstance(metadata[key], (float, np.floating))
                          else f'{label}: {metadata[key]}' for key, label in fields if key in metadata)
        self._status.set(text or 'Raw sensor buffers; no text is drawn into RGB or metric depth.')

    def close(self):
        self._check_thread()
        if not self._alive:
            return
        self._alive = False
        self._keys.clear()
        if self._root is not None:
            try:
                self._root.destroy()
            except self._tk.TclError:
                pass
        if getattr(self, '_renderer', None) is not None:
            with _restore_glfw_context():
                # Bind Renderer-owned context before freeing its GL resources;
                # otherwise close() can run with the desktop viewer current.
                # MuJoCo 3.14 exposes this owner through Renderer._gl_context.
                context = getattr(self._renderer, '_gl_context', None)
                if context is not None:
                    context.make_current()
                self._renderer.close()
            self._renderer = None
