"""Bounded audiovisual programs and future trigger suggestions; no output I/O.

The UI is the sole output owner: it consumes each play command once, starts its
WelfareSession/decoder, acknowledges the session ID, and stops/clears the decoder
before calling session.stop() and media_ended(). Navigation and emotion models
are deliberately not connected here. Trigger suggestions never authorize output.
"""
import copy
import json
import math
from pathlib import Path
import uuid

from welfare_media import (ROOT, SPECIES, SOCIAL_IDS,
                           VOLUME_PERCENT, load_catalog,
                           media_path, resolve_playback)


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def load_programs(root=None):
    root = Path(root) if root is not None else ROOT
    data = json.loads((root/'simulation/config/welfare_programs.json').read_text())
    if not isinstance(data, dict) or data.get('schema_version') != 1 or not isinstance(data.get('programs'), list):
        raise ValueError('Unsupported welfare program library')
    identifiers = set()
    for item in data['programs']:
        if not isinstance(item, dict) or not isinstance(item.get('id'), str) or item['id'] in identifiers:
            raise ValueError('Invalid or duplicate welfare program')
        identifiers.add(item['id'])
        if not isinstance(item.get('species'), list) or not item['species'] or any(s not in SPECIES for s in item['species']):
            raise ValueError('Invalid program species')
        if not isinstance(item.get('requires_social_enable'), bool):
            raise ValueError('Invalid program social flag')
    return data


def resolve_program(program_id, species, root=None):
    """Validate an entire finite program before admitting any of its segments."""
    data = load_programs(root)
    program = next((x for x in data['programs'] if x['id'] == program_id), None)
    if program is None:
        raise ValueError('Unknown welfare program')
    if species not in SPECIES or species not in program['species']:
        raise ValueError('Program is not listed for the selected species')
    program = copy.deepcopy(program)
    steps = program.get('variants', {}).get(species, program.get('steps'))
    if not isinstance(steps, list) or not 1 <= len(steps) <= 8:
        raise ValueError('A program must contain 1–8 finite steps')
    items = {item['id']: item for item in load_catalog(root)['items']}
    total = 0.
    for index, step in enumerate(steps):
        if not isinstance(step, dict) or step.get('kind') not in ('media', 'quiet'):
            raise ValueError('Unknown program step')
        if step['kind'] == 'quiet':
            duration = step.get('duration_s')
            if not _number(duration) or duration <= 0:
                raise ValueError('Program duration must be positive and finite')
            if duration > 300:
                raise ValueError('Explicit quiet observations may not exceed 300 seconds')
            total += duration
            continue
        item = items.get(step.get('media_id'))
        if item is None or item['id'] in ('V02', 'V05') or item.get('gate') == 'review':
            raise ValueError('Unknown, withdrawn or staff-only media in program')
        if species not in item['species']:
            raise ValueError('Program media does not match its species')
        mode, duration = resolve_playback(item, step.get('duration_s'), step.get('playback_mode'))
        step['playback_mode'], step['duration_s'] = mode, duration
        total += duration
        if item['id'] in SOCIAL_IDS and not program['requires_social_enable']:
            raise ValueError('Social media must be explicitly marked for separate enabling')
        if not _number(step.get('volume')) or step['volume'] not in VOLUME_PERCENT:
            raise ValueError('Invalid program gain')
        if not isinstance(step.get('muted'), bool):
            raise ValueError('Invalid program mute setting')
        still = items.get(step.get('still_id'))
        if still is None or still['kind'] != 'still':
            raise ValueError('Invalid program static image')
        media_path(item, root)
        media_path(still, root)
    if not math.isfinite(total):
        raise ValueError('Welfare program duration must be finite')
    program.pop('variants', None)
    program['steps'] = copy.deepcopy(steps)
    program['species_id'] = species
    program['nominal_duration_s'] = total
    return program


class WelfareProgram:
    """One explicitly started program. All commands are emitted at most once."""
    NORMAL_ENDS = frozenset(('file_ended', 'time_limit', 'ended'))

    def __init__(self, session, root=None):
        self.session = session
        self.root = Path(root) if root is not None else session.root
        self.clock = session.clock
        self.program = None
        self.run_id = None
        self.phase = 'idle'
        self.step_index = 0
        self.context = {}
        self.social_enabled = False
        self.session_id = None
        self.reason = ''
        self._quiet_until = 0.
        self.started_monotonic_s = None

    @property
    def running(self):
        return self.phase in ('ready', 'awaiting_media', 'playing', 'quiet')

    def start(self, program_id, species, *, operator_requested=False,
              social_enabled=False, context=None):
        if operator_requested is not True:
            raise ValueError('A program needs an explicit operator start')
        if self.running or self.session.active is not None:
            raise ValueError('Stop the active media/program before starting another')
        program = resolve_program(program_id, species, self.root)
        if program['requires_social_enable'] and social_enabled is not True:
            raise ValueError('Enable the social imagery program for this run')
        if context is not None and not isinstance(context, dict):
            raise ValueError('Program context must be an object')
        context = json.loads(json.dumps(context or {}, allow_nan=False))
        if len(json.dumps(context)) > 24_000:
            raise ValueError('Program context is too large')
        self.program, self.context = program, context
        self.run_id = uuid.uuid4().hex
        self.phase, self.step_index, self.reason = 'ready', 0, ''
        self.started_monotonic_s = self.clock()
        self.social_enabled = bool(social_enabled)
        self.session_id = None
        self._quiet_until = 0.
        self._record('program_start')
        return self.status()

    def _record(self, event, **extra):
        if self.run_id is None:
            return
        # Uses the existing local event journal; it never resumes output.
        self.session.record_observation(dict(self.context, session_id=None,
            event=event, program_run_id=self.run_id,
            program_id=self.program['id'], species=self.program['species_id'],
            operator_requested=True, choice_observed=False, **extra))

    def tick(self):
        if not self.running:
            return None
        if self.phase == 'playing':
            if self.session.active is None or self.session.active['session_id'] != self.session_id:
                self.cancel('session_state_lost')
            return None
        if self.phase == 'awaiting_media':
            return None
        # Adjacent media steps advance directly. Quiet exists only when it is
        # authored as an explicit choice, never inserted as a hidden cooldown.
        if self.phase == 'quiet':
            if self.clock() < self._quiet_until:
                return None
            self.step_index += 1
            self.phase = 'ready'
        if self.step_index >= len(self.program['steps']):
            self.phase = 'completed'
            self._record('program_completed')
            return {'action': 'completed', 'program_run_id': self.run_id}
        step = self.program['steps'][self.step_index]
        if step['kind'] == 'quiet':
            self.phase = 'quiet'
            self._quiet_until = self.clock()+step['duration_s']
            return {'action': 'quiet', 'duration_s': step['duration_s'], 'program_run_id': self.run_id}
        self.phase = 'awaiting_media'
        context = dict(self.context, program_id=self.program['id'], program_run_id=self.run_id,
                       program_step=self.step_index, operator_requested=True, choice_observed=False)
        return {'action': 'play', 'step': copy.deepcopy(step), 'context': context,
                'initiation': 'program', 'social_enabled': self.social_enabled,
                'program_run_id': self.run_id}

    def media_started(self, session_id):
        if self.phase != 'awaiting_media':
            raise ValueError('Program is not awaiting a media start')
        active = self.session.active
        expected = self.program['steps'][self.step_index]
        if active is None or active['session_id'] != session_id or active['media_id'] != expected['media_id']:
            raise ValueError('Media acknowledgement does not match the program')
        self.session_id, self.phase = session_id, 'playing'

    def media_ended(self, reason):
        """Call only after clearing decoder outputs and stopping the session."""
        if not self.running:
            return self.status()
        if self.session.active is not None:
            raise ValueError('Stop the media session before advancing the program')
        if (reason=='time_limit' and self.phase=='playing' and
                self.program['steps'][self.step_index].get('playback_mode')=='full'):
            return self.cancel('unexpected_time_limit')
        if reason not in self.NORMAL_ENDS or self.phase != 'playing':
            return self.cancel(reason)
        self.step_index += 1
        self.phase = 'ready'
        self.session_id = None
        return self.status()

    def cancel(self, reason='operator_stop'):
        """Forget all future steps; the UI separately owns decoder/session stop."""
        if self.running:
            self.phase, self.reason = 'cancelled', str(reason)[:200]
            self._record('program_cancelled', reason=self.reason)
        self.session_id = None
        return self.status()

    def status(self):
        program = self.program or {}
        steps = program.get('steps', [])
        current = steps[self.step_index] if self.step_index < len(steps) else None
        remaining = (max(0., self._quiet_until-self.clock()) if self.phase == 'quiet' else
                     self.session.status()['remaining_s'] if self.phase == 'playing' else 0.)
        next_media = next((s['media_id'] for s in steps[self.step_index+(self.phase=='playing'):]
                           if s['kind']=='media'), None)
        if not self.running:
            total_remaining = 0.
        else:
            current_remaining = remaining if self.phase in ('playing', 'quiet') else current['duration_s'] if current else 0.
            total_remaining = current_remaining + sum(s['duration_s'] for s in steps[self.step_index+1:])
        return {'phase': self.phase, 'running': self.running, 'program_id': program.get('id'),
                'title': program.get('title'), 'program_run_id': self.run_id,
                'step_index': self.step_index, 'step_count': len(steps),
                'step': copy.deepcopy(current), 'remaining_s': remaining,
                'quiet_remaining_s': remaining if self.phase=='quiet' else 0.,
                'next_media_id': next_media, 'reason': self.reason,
                'total_remaining_s': total_remaining,
                'elapsed_s': max(0., self.clock()-self.started_monotonic_s) if self.started_monotonic_s is not None else 0.,
                'nominal_duration_s': program.get('nominal_duration_s', 0.)}


class WelfareTriggerSuggestions:
    """In-process suggestion API for future arrival/observation adapters.

    It neither recognizes emotions nor subscribes to sensors/navigation. Inputs
    carry their provenance; duplicates/stale or uncertain observations cannot
    start playback. Even a valid suggestion requires an operator action.
    """
    def __init__(self, clock, root=None):
        self.clock, self.root = clock, root
        self.seen = []

    def suggest(self, event):
        if not isinstance(event, dict):
            raise ValueError('Trigger event must be an object')
        identifier = event.get('event_id')
        source = event.get('source')
        species = event.get('species')
        if not isinstance(identifier, str) or not 1 <= len(identifier) <= 160:
            raise ValueError('Trigger event needs a bounded identifier')
        if source not in ('navigation_arrival', 'operator_observation', 'perception_observation') or species not in SPECIES:
            raise ValueError('Unknown trigger source or species')
        stamp, confidence = event.get('observed_monotonic_s'), event.get('confidence')
        if not _number(stamp) or not _number(confidence) or not 0 <= confidence <= 1:
            raise ValueError('Trigger timestamp/confidence must be finite')
        base = dict(kind='welfare_program_suggestion', event_id=identifier, source=source,
                    species=species, auto_play=False, requires_operator_action=True,
                    perception_connected=False, motion_requested=False)
        if identifier in self.seen:
            return dict(base, status='duplicate', program_id=None)
        self.seen.append(identifier)
        del self.seen[:-128]
        age = self.clock()-stamp
        if not 0 <= age <= 15:
            return dict(base, status='stale', program_id=None)
        observed = event.get('observed_context', 'uncertain')
        if not isinstance(observed, str):
            raise ValueError('Observed context must be a label')
        if observed in ('alert', 'distress', 'uncertain') or confidence < .8:
            program_id, review = 'quiet_recovery', True
        elif observed in ('calm', 'routine', 'settled'):
            program_id, review = 'calm_listening', False
        elif observed in ('curious', 'visual_interest'):
            program_id, review = 'visual_curiosity', False
        elif observed in ('familiar', 'repeat_preference'):
            program_id, review = 'familiar_environment', False
        elif observed in ('exploring', 'nature'):
            program_id, review = 'nature_exploration', False
        else:
            program_id, review = 'quiet_recovery', True
        resolve_program(program_id, species, self.root)
        return dict(base, status='suggested', program_id=program_id, caregiver_review=review,
                    observed_context=observed, observation_confidence=confidence,
                    emotion_diagnosis=False, treatment_claim=False)
