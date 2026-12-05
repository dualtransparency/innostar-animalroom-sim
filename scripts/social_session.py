#!/usr/bin/env python3
"""Common bounded-session IPC. Importing this module never opens a device."""
import json
import math
import os
from pathlib import Path
import time

RUN = Path('/run/svtrobo-control')
INPUT = RUN / 'svtrobo-social-input.json'
OUTPUT = RUN / 'svtrobo-social-state.json'
BOOT = Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def read(path):
    with Path(path).open() as f:
        return json.load(f)


def write(path, record):
    path = Path(path)
    tmp = path.with_name(path.name + f'.{os.getpid()}.tmp')
    tmp.write_text(json.dumps(record, allow_nan=False)+'\n')
    tmp.replace(path)


def stamped(**fields):
    return dict(fields, boot_id=BOOT, monotonic_s=time.monotonic())


def fresh(record, max_age=.25, now=None):
    now = time.monotonic() if now is None else now
    t = record.get('monotonic_s')
    return (record.get('boot_id') == BOOT and isinstance(t, (int, float))
            and not isinstance(t, bool) and math.isfinite(t) and 0 <= now-t <= max_age)


def check_request(request_id, input_path=INPUT):
    record = read(input_path)
    require(fresh(record), 'F710 session heartbeat stale')
    require(record.get('request_id') == request_id and record.get('active') is True
            and record.get('armed') is True and record.get('neutral') is True,
            'F710 cancelled/disarmed/manual takeover')
    return record


def check_lease(folder, request_id):
    check_request(request_id)
    lease = read(Path(folder)/'lease.json')
    require(fresh(lease) and lease.get('request_id') == request_id
            and lease.get('continue') is True, 'Coordinator session stopped/stale')
    return lease


class GuiTrialEndpoint:
    """Separate GUI trial IPC; only F710 may write INPUT.

    This endpoint never consumes the GUI's request/heartbeat directly: physical
    input arbitration remains in F710. Session injection avoids changing the
    ordinary social coordinator's module-global paths or authorization rules.
    """
    def __init__(self, session_id, *, run_dir=RUN, boot_id=BOOT, clock=None):
        require(isinstance(session_id, str) and bool(session_id), 'GUI session ID required')
        require(isinstance(boot_id, str) and bool(boot_id), 'Boot ID required')
        self.session_id, self.boot_id = session_id, boot_id
        self.clock = time.monotonic if clock is None else clock
        self.INPUT = Path(run_dir)/'svtrobo-ui-trial-input.json'
        self.OUTPUT = Path(run_dir)/'svtrobo-ui-trial-state.json'
        self.ready_expires_monotonic_s = None

    def stamped(self, **fields):
        record = dict(stage='', request_id=None, can_execute=False,
                      ready_expires_monotonic_s=self.ready_expires_monotonic_s,
                      base_velocity=[0., 0., 0.], steering_prepare_heading=None,
                      stop_confirmed=False, result=None)
        record.update(fields)
        record.update(schema_version=1, kind='gui_base_trial_v1', boot_id=self.boot_id,
                      session_id=self.session_id, monotonic_s=self.clock())
        return record

    def fresh(self, record, max_age=.25, now=None):
        now = self.clock() if now is None else now
        if not isinstance(record, dict):
            return False
        stamp = record.get('monotonic_s')
        try:
            valid_stamp = (isinstance(stamp, (int, float)) and not isinstance(stamp, bool)
                           and math.isfinite(stamp) and 0 <= now-stamp <= max_age)
        except OverflowError:
            valid_stamp = False
        return (type(record.get('schema_version')) is int and record['schema_version'] == 1
                and record.get('kind') == 'gui_base_trial_input_v1'
                and record.get('boot_id') == self.boot_id and valid_stamp)

    def read(self, path):
        return read(path)

    def write(self, path, record):
        require(Path(path) == self.OUTPUT, 'GUI endpoint can only write its own state file')
        write(path, record)

    def check_request(self, request_id):
        require(isinstance(request_id, str) and bool(request_id), 'Active GUI request ID required')
        record = self.read(self.INPUT)
        require(self.fresh(record), 'GUI F710 input stale or invalid')
        require(record.get('session_id') == self.session_id and record.get('request_id') == request_id,
                'GUI F710 session/request identity changed')
        require(record.get('active') is True and record.get('awaiting_terminal') is True
                and record.get('execution_enabled') is True and record.get('neutral') is True
                and record.get('ready') is True and record.get('manual_armed') is False
                and record.get('arm_resident_owner') is None,
                'GUI F710 cancelled/manual takeover/not ready')
        return record


class MotionPlanEndpoint(GuiTrialEndpoint):
    """Ticket-bound generic motion IPC, independent of manual A and trial IPC."""
    def __init__(self, session_id, ticket_id=None, plan_hash=None, *, run_dir=RUN,
                 boot_id=BOOT, clock=None):
        super().__init__(session_id, run_dir=run_dir, boot_id=boot_id, clock=clock)
        require((ticket_id is None and plan_hash is None) or
                (isinstance(ticket_id, str) and ticket_id and isinstance(plan_hash, str)
                 and len(plan_hash) == 64 and all(c in '0123456789abcdef' for c in plan_hash)),
                'Motion ticket and SHA256 must be provided together')
        self.ticket_id, self.plan_hash = ticket_id, plan_hash
        self.INPUT = Path(run_dir)/'svtrobo-motion-plan-input.json'
        self.OUTPUT = Path(run_dir)/'svtrobo-motion-plan-state.json'
        self.prepared = None
        self.context_fields = {}

    def _time_fresh(self, record, max_age=.25, now=None):
        now = self.clock() if now is None else now
        if not isinstance(record, dict):
            return False
        stamp = record.get('monotonic_s')
        try:
            return (record.get('boot_id') == self.boot_id
                and type(stamp) in (int, float) and math.isfinite(stamp)
                and type(now) in (int, float) and math.isfinite(now)
                and 0 <= now-stamp <= max_age)
        except OverflowError:
            return False

    def fresh(self, record, max_age=.25, now=None):
        return (self._time_fresh(record, max_age, now)
                and type(record.get('schema_version')) is int and record['schema_version'] == 1
                and record.get('kind') == 'gui_motion_plan_input_v1')

    def stamped(self, **fields):
        record = dict(stage='', request_id=None, can_prepare=False, can_execute=False,
            prepared=self.prepared, ticket_id=self.ticket_id, plan_hash=self.plan_hash,
            base_velocity=[0., 0., 0.], steering_prepare_heading=None,
            steering_prepare_headings=None, stop_confirmed=False, result=None)
        record.update(self.context_fields)
        record.update(fields)
        record.update(schema_version=1, kind='gui_motion_plan_v1', boot_id=self.boot_id,
                      session_id=self.session_id, monotonic_s=self.clock())
        return record

    def check_request(self, request_id):
        record = self.read(self.INPUT)
        require(self.fresh(record), 'Motion F710 input stale or invalid')
        require(self.ticket_id is not None and record.get('session_id') == self.session_id
                and record.get('request_id') == request_id and record.get('ticket_id') == self.ticket_id
                and record.get('plan_hash') == self.plan_hash, 'Motion request/ticket/plan identity changed')
        require(record.get('active') is True and record.get('awaiting_terminal') is True
                and record.get('execution_enabled') is True and record.get('neutral') is True
                and record.get('ready') is True and record.get('manual_armed') is False
                and record.get('arm_resident_owner') is None,
                'Motion cancelled/manual takeover/not ready')
        return record

    def check_lease(self, folder, request_id):
        self.check_request(request_id)
        lease = read(Path(folder)/'lease.json')
        require(self._time_fresh(lease) and lease.get('schema_version') == 1
                and lease.get('kind') == 'motion_program_lease_v1'
                and lease.get('session_id') == self.session_id and lease.get('request_id') == request_id
                and lease.get('ticket_id') == self.ticket_id and lease.get('plan_hash') == self.plan_hash
                and lease.get('continue') is True, 'Motion coordinator lease stopped/stale/changed')
        return lease

