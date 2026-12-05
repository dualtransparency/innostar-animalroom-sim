#!/usr/bin/env python3
"""Coordinator-side ownership of a resident arm process; no I/O at import."""
from contextlib import ExitStack
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import social_session as ipc

KEYS = {f'{bus}:{m}' for bus in ('can0', 'can1') for m in range(1, 8)}


def disabled_proof(result, before):
    states = result.get('disabled_states', {})
    originals = before.get('original_watchdogs', {})
    return (result.get('disabled_confirmed') is True and not result.get('cleanup_error')
            and set(states) == KEYS and set(originals) == KEYS
            and all(s.get('status_nibble') == 0 for s in states.values())
            and result.get('restored_watchdogs') == originals)


class ResidentArmClient:
    def __init__(self, root, log_root=None):
        self.root = Path(root)
        self.log_root = Path(log_root or self.root/'log/social_resident')
        self.owner_id = self.folder = self.proc = self.log_handle = None
        self.locks, self.lock_handles = ExitStack(), []
        self.command, self.record = {}, {}
        self.seq = 0
        self.started = None
        self.failure = None
        self.disabled_confirmed = False
        self.stop_token_ack = None
        self.last_stop_result = None

    @property
    def live(self):
        return self.proc is not None and self.proc.poll() is None

    def reserve(self, request_id, heartbeat):
        if self.lock_handles:
            self.require_healthy()
            return
        stack, handles = ExitStack(), []
        try:
            for name in ('arm-microtrial', 'upper-query'):
                handle = stack.enter_context(open('/tmp/svtrobo-'+name+'.lock', 'a'))
                deadline = time.monotonic()+2.
                while True:
                    ipc.check_request(request_id)
                    heartbeat()
                    try:
                        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        break
                    except BlockingIOError:
                        ipc.require(time.monotonic() < deadline, 'Resident arm/query lock busy')
                        time.sleep(.02)
                handles.append(handle)
            self.locks, self.lock_handles = stack, handles
        except BaseException:
            stack.close()
            raise

    def begin(self, folder, request_id, direction):
        ipc.require(bool(self.lock_handles), 'Resident ownership locks missing')
        if self.proc is not None:
            ipc.require(self.holding(), 'Resident not holding before next action')
        else:
            self.owner_id = str(uuid.uuid4())
            self.folder = self.log_root/(time.strftime('%Y%m%d_%H%M%S')+'_'+self.owner_id)
            self.folder.mkdir(parents=True, exist_ok=False)
            self.seq, self.failure, self.disabled_confirmed = 0, None, False
            self.record, self.stop_token_ack, self.last_stop_result = {}, None, None
            self.started = time.monotonic()
        self.command = dict(mode='prepare', request_id=request_id, action_folder=str(Path(folder).resolve()),
                            direction=direction, run_start=None, stationary=True)
        self._write_control()
        if self.proc is None:
            self.log_handle = (self.folder/'worker.log').open('w')
            fds = tuple(h.fileno() for h in self.lock_handles)
            self.proc = subprocess.Popen([sys.executable, str(self.root/'scripts/social_resident_arm.py'),
                '--execute', '--folder', str(self.folder), '--owner-id', self.owner_id,
                '--parent-pid', str(os.getpid()), '--lock-fds', ','.join(map(str, fds))],
                stdout=self.log_handle, stderr=subprocess.STDOUT, pass_fds=fds)
        return self.proc

    def _write_control(self):
        if self.folder is None or not self.command:
            return
        self.seq += 1
        ipc.write(self.folder/'control.json', ipc.stamped(owner_id=self.owner_id, parent_pid=os.getpid(),
                                                        seq=self.seq, **self.command))

    def set_mode(self, mode, run_start=None):
        ipc.require(mode in ('prepare', 'run', 'hold', 'stop'), 'Unknown resident mode')
        if mode == 'run' and self.command.get('mode') == 'run':
            ipc.require(self.command.get('run_start') == run_start, 'Resident run time changed')
        self.command.update(mode=mode, run_start=run_start if mode == 'run' else None,
                            stationary=mode in ('prepare', 'hold'))
        self._write_control()

    def tick(self):
        """Renew only the existing mode; errors become stop requests, never new motion."""
        if not self.owner_id:
            return
        try:
            record = ipc.read(ipc.INPUT)
            control = record.get('arm_resident') or {}
            if control.get('owner_id') == self.owner_id and control.get('stop_token'):
                self.stop_token_ack = control['stop_token']
                if not self.disabled_confirmed:
                    self.failure = self.failure or 'F710 resident stop: '+str(control.get('stop_reason'))
            if not self.disabled_confirmed and (not ipc.fresh(record) or not record.get('armed')):
                self.failure = self.failure or 'F710 disarmed or heartbeat lost'
        except (OSError, ValueError, TypeError, AttributeError):
            if not self.disabled_confirmed:
                self.failure = self.failure or 'F710 input unavailable'
        if self.proc is None:
            return
        try:
            state = ipc.read(self.folder/'state.json')
            ipc.require(state.get('owner_id') == self.owner_id and ipc.fresh(state, .25),
                        'Resident heartbeat stale or wrong owner')
            self.record = state
            if state.get('phase') in ('stopping', 'fault', 'disabled') and not self.disabled_confirmed:
                self.failure = self.failure or str(state.get('error') or 'Resident stopped')
        except (OSError, ValueError, TypeError, AttributeError, RuntimeError) as exc:
            if self.record or time.monotonic()-self.started > 2.:
                self.failure = self.failure or str(exc)
        if self.proc.poll() is not None and not self.disabled_confirmed:
            self.failure = self.failure or 'Resident process exited'
        if self.failure:
            self.command['mode'] = 'stop'
        try:
            self._write_control()
        except (OSError, ValueError) as exc:
            self.failure = self.failure or 'Resident lease write failed: '+str(exc)
            self.command['mode'] = 'stop'

    def require_healthy(self):
        self.tick()
        ipc.require(not self.failure, self.failure or 'Resident unavailable')
        if self.proc is not None:
            ipc.require(self.live, 'Resident process is not running')

    def holding(self):
        self.require_healthy()
        states, baseline = self.record.get('states', {}), self.record.get('baseline_rad', {})
        if (self.record.get('phase') != 'holding' or self.record.get('holding_confirmed') is not True
                or set(states) != KEYS or set(baseline) != KEYS):
            return False
        now = time.monotonic()
        for key, s in states.items():
            values = [s.get('time'), s.get('position_rad'), s.get('velocity_rad_s'), baseline[key]]
            if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                       for v in values):
                return False
            if (s.get('status_nibble') != 1 or not 0 <= now-s['time'] <= .15
                    or abs(s['position_rad']-baseline[key]) > math.radians(2)
                    or abs(s['velocity_rad_s']) > .05):
                return False
        return True

    def public(self):
        if not self.owner_id:
            return None
        if self.disabled_confirmed:
            return dict(owner_id=self.owner_id, phase='disabled', disabled_confirmed=True,
                        feedback_monotonic_s=time.monotonic(), stop_token_ack=self.stop_token_ack)
        phase = 'stopping' if self.command.get('mode') == 'stop' else self.record.get('phase', 'starting')
        return dict(owner_id=self.owner_id, phase=phase, disabled_confirmed=False,
                    feedback_monotonic_s=self.record.get('monotonic_s'), stop_token_ack=None,
                    error=self.failure)

    def _guardian(self, before):
        """Only after the sole writer exited; these retained locks exclude replacements."""
        ipc.require(self.proc is not None and not self.live and len(self.lock_handles) == 2,
                    'Guardian requires dead resident and retained ownership locks')
        import arm_pose_hold as hold
        wire = hold.HoldWire()
        try:
            wire.limits, wire.allow_commands = before['limits'], True
            result = dict(owner_id=self.owner_id, disabled_states=hold.disable_all(wire),
                          disabled_confirmed=True, restored_watchdogs={})
            for key, count in before['original_watchdogs'].items():
                bus, motor = key.split(':')
                wire.timeout(bus, int(motor), count)
                result['restored_watchdogs'][key] = count
            ipc.write(self.folder/'guardian_result.json', ipc.stamped(**result))
            return result
        finally:
            wire.close()

    def stop(self, heartbeat):
        if self.disabled_confirmed:
            self.tick()
            if self.proc is None:
                # A later request may reserve locks and cancel during steering,
                # before begin() creates another writer or performs any write.
                self.locks.close()
                self.lock_handles = []
            return dict(self.last_stop_result)
        result = dict(owner_id=self.owner_id, disabled_confirmed=False)
        if self.proc is None:
            result.update(disabled_confirmed=True, no_write=True)
        else:
            try:
                self.set_mode('stop')
            except (OSError, ValueError) as exc:
                self.failure = self.failure or 'Resident stop lease write failed: '+str(exc)
            def pulse():
                self.tick()
                try:
                    heartbeat()
                except (OSError, ValueError, RuntimeError) as exc:
                    self.failure = self.failure or 'Stop heartbeat failed: '+str(exc)
            deadline = time.monotonic()+3.
            while self.live and time.monotonic() < deadline:
                pulse()
                time.sleep(.02)
            if self.live:
                self.proc.send_signal(signal.SIGTERM)
                deadline = time.monotonic()+1.
                while self.live and time.monotonic() < deadline:
                    pulse()
                    time.sleep(.02)
            if self.live:
                self.proc.kill()
                self.proc.wait(timeout=1.)
            try:
                before_path = self.folder/'before.json'
                if not before_path.exists():
                    result.update(disabled_confirmed=True, no_write=True)
                else:
                    before = ipc.read(before_path)
                    try:
                        result = ipc.read(self.folder/'result.json')
                    except (OSError, ValueError):
                        result = {}
                    if result.get('owner_id') != self.owner_id or not disabled_proof(result, before):
                        result = self._guardian(before)
                    ipc.require(disabled_proof(result, before), 'Resident disable/watchdog restore unconfirmed')
            except BaseException as exc:
                result.update(disabled_confirmed=False, cleanup_error=str(exc))
        self.last_stop_result = result
        self.disabled_confirmed = result.get('disabled_confirmed') is True and not result.get('cleanup_error')
        if self.disabled_confirmed:
            if self.log_handle:
                self.log_handle.close(); self.log_handle = None
            self.proc = None
            self.locks.close(); self.lock_handles = []
            self.failure = None
            self.tick()
        return result
