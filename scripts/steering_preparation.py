"""Shared passive-roll exception and bounded steering retry state (no hardware IO)."""
import json


class PreparationRollPending(RuntimeError):
    def __init__(self, rpm, travel_m):
        super().__init__('Preparation wheel speed exceeds 1 RPM')
        self.rpm, self.travel_m = float(rpm), float(travel_m)


class PreparationExhausted(RuntimeError):
    pass


class PreparationRecovery:
    """Withdraw steering on passive rolling; retry only after external stop proof.

    The caller still validates feedback, drive zero, cumulative travel and
    odometry on every tick. It must NOT reset a distance monitor on retry.
    """
    def __init__(self, started, *, timeout_s=12., aligned_hold_s=.2):
        self.started, self.timeout_s, self.aligned_hold_s = started, timeout_s, aligned_hold_s
        self.phase = 'aligning'
        self.retries = 0
        self.aligned_since = self.release_since = None
        self.first_roll = None
        self.max_rpm = 0.
        self.reason = 'steering_alignment'

    def observe(self, now, *, rpm, travel_m, rolling, ready, stationary):
        self.max_rpm = max(self.max_rpm, rpm)
        if self.phase in ('done', 'held'):
            return self.snapshot(now, travel_m)
        if now-self.started >= self.timeout_s:
            self.phase, self.reason = 'held', 'steering_preparation_timeout'
        elif rolling:
            if self.first_roll is None:
                self.first_roll = dict(max_prepare_rpm=rpm, observed_prepare_travel_m=travel_m,
                                       monotonic_s=now)
            self.aligned_since = self.release_since = None
            if self.retries >= 2:
                self.phase, self.reason = 'held', 'steering_preparation_retry_limit'
            else:
                self.phase, self.reason = 'settling', 'passive_wheel_roll_wait'
        elif self.phase == 'settling':
            if stationary:
                self.retries += 1
                self.phase, self.reason = 'aligning', 'steering_retry_after_stop'
        elif self.phase == 'aligning':
            self.aligned_since = (now if self.aligned_since is None else self.aligned_since) if ready else None
            if (self.aligned_since is not None and now-self.aligned_since >= self.aligned_hold_s
                    and stationary):
                self.phase, self.reason, self.release_since = 'release', 'steering_release', now
        elif self.phase == 'release':
            if not stationary:
                self.release_since = None
            elif self.release_since is None:
                self.release_since = now
            elif now-self.release_since >= .30:
                self.phase, self.reason = 'done', 'steering_ready_and_stopped'
        return self.snapshot(now, travel_m)

    def snapshot(self, now, travel_m):
        return dict(phase=self.phase, reason=self.reason, retries=self.retries, max_retries=2,
            elapsed_s=now-self.started, timeout_s=self.timeout_s,
            send_headings=self.phase == 'aligning', done=self.phase == 'done', exhausted=self.phase == 'held',
            max_prepare_rpm=self.max_rpm, observed_prepare_travel_m=travel_m,
            first_roll=dict(self.first_roll) if self.first_roll is not None else None)


def write_preparation_sample(log, *, now, source, state, wheels, odometry):
    if log is not None:
        log.write(json.dumps(dict(monotonic_s=now, source=source, preparation=state,
            wheel_feedback=wheels, odometry=odometry), allow_nan=False)+'\n')
