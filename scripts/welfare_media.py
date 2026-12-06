#!/usr/bin/env python3
"""Local animal welfare media catalog and explicitly started sessions.

This module never opens an audio device, robot connection, or network. A UI owns
decoding/output and must stop its player whenever ``tick`` or ``stop`` returns a
record. Full-file sessions finish on decoder EOF; explicitly timed sessions use
a monotonic clock, independent of media timestamps.
"""
import copy
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import tempfile
import time
import uuid
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
# User-selected policy: no automatic delay after a segment. An explicitly
# selected quiet-observation program is modeled separately in welfare_program.
QUIET_DURATION_S = 0.0
VOLUME_PERCENT = (5, 10, 20)
SPECIES = ('rhesus', 'cynomolgus', 'beagle')
SOCIAL_IDS = frozenset(('V01', 'V03', 'V04'))
# These identifiers belong to the supplied, checksummed source ZIP. Later local
# additions use new identifiers and may explicitly declare source_archive=None.
ORIGINAL_MEDIA_IDS = frozenset(
    [f'A{i:02d}' for i in range(1, 11)] +
    ['V01', 'V02', 'V03', 'V04', 'V06', 'V07', 'V08', 'V09', 'S00', 'S01', 'S02'])


def _archive_name(value, *, nullable=False):
    if value is None and nullable:
        return None
    if (not isinstance(value, str) or not value or value != value.strip()
            or '/' in value or '\\' in value or '\x00' in value
            or not value.lower().endswith('.zip')):
        raise ValueError('Media source_archive must be a ZIP basename or explicit null for a local addition')
    return value


def _source_archive(item, catalog):
    source = _archive_name(item.get('source_archive', catalog['source_archive']), nullable=True)
    if item['id'] in ORIGINAL_MEDIA_IDS and source != catalog['source_archive']:
        raise ValueError('Original media cannot be excluded from its source ZIP restoration')
    return source


def load_catalog(root=None):
    """Return a fresh catalog; source metadata does not grant playback rights."""
    root = Path(root) if root is not None else ROOT
    catalog = json.loads((root / 'simulation/config/welfare_media.json').read_text())
    if not isinstance(catalog, dict) or catalog.get('schema_version') != 1 or not isinstance(catalog.get('items'), list):
        raise ValueError('Unsupported welfare media catalog')
    _archive_name(catalog.get('source_archive'))
    seen = set()
    for item in catalog['items']:
        if not isinstance(item, dict) or not isinstance(item.get('id'), str) or not item['id']:
            raise ValueError('Invalid media entry or identifier')
        identifier = item.get('id')
        if identifier in seen or identifier == 'V05':
            raise ValueError('Duplicate or withdrawn media identifier')
        seen.add(identifier)
        if not isinstance(item.get('path'), str):
            raise ValueError('Unsafe media path')
        relative = PurePosixPath(item['path'])
        if relative.is_absolute() or len(relative.parts) != 2 or relative.parts[0] != 'media' or '..' in relative.parts:
            raise ValueError('Unsafe media path')
        _source_archive(item, catalog)
    return catalog


def media_path(item_or_id, root=None):
    """Resolve one local, existing media file without allowing path traversal."""
    root = Path(root) if root is not None else ROOT
    if isinstance(item_or_id, str):
        item = next((x for x in load_catalog(root)['items'] if x['id'] == item_or_id), None)
        if item is None:
            raise ValueError('Unknown media identifier')
    else:
        item = item_or_id
    relative = PurePosixPath(item['path'])
    if relative.is_absolute() or len(relative.parts) != 2 or relative.parts[0] != 'media' or '..' in relative.parts:
        raise ValueError('Unsafe media path')
    base = (root / 'assets/welfare').resolve()
    path = (base / str(relative)).resolve()
    if not path.is_relative_to(base):
        raise ValueError('Media path escapes its local directory')
    if not path.is_file():
        raise FileNotFoundError(f'Media unavailable: {item["id"]}; expected {path}')
    return path


def install_media(archive, root=None):
    """Restore the catalog's default source ZIP; no arbitrary archive paths.

    All input files are checked before any output is written. Existing matching
    media are reused; different files are not silently overwritten. Local
    additions with explicit source_archive=None, or entries assigned to another
    ZIP, are preserved and are not required to exist in this original archive.
    The source ZIP may be renamed on disk; its media size/hash checks identify it.
    """
    root = Path(root) if root is not None else ROOT
    catalog = load_catalog(root)
    items = [item for item in catalog['items']
             if _source_archive(item, catalog) == catalog['source_archive']]
    base = (root / 'assets/welfare').resolve()
    targets = []
    with ZipFile(archive) as zipped:
        names = zipped.namelist()
        for item in items:
            name = item['path']
            if names.count(name) != 1:
                raise ValueError(f'Missing or duplicated archive entry: {name}')
            info = zipped.getinfo(name)
            if info.file_size != item['size_bytes'] or info.file_size > 64 * 1024 * 1024:
                raise ValueError(f'Unexpected media size: {name}')
            data = zipped.read(name)
            if hashlib.sha256(data).hexdigest() != item['sha256']:
                raise ValueError(f'Media checksum mismatch: {name}')
            target = (base / name).resolve()
            if not target.is_relative_to(base):
                raise ValueError('Media destination escapes its directory')
            if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest() != item['sha256']:
                raise FileExistsError(f'Existing media differs: {target}')
            targets.append((target, data))
    installed = []
    for target, data in targets:
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=target.parent, prefix='.welfare-', delete=False) as stream:
                temporary = Path(stream.name)
                try:
                    stream.write(data)
                    stream.flush()
                    os.fsync(stream.fileno())
                    temporary.replace(target)
                finally:
                    if temporary.exists():
                        temporary.unlink()
        installed.append(str(target))
    return installed


def _finite_number(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def resolve_playback(item, duration_s=None, playback_mode=None):
    """Return mode and nominal duration without imposing a file-length cutoff.

    Full playback needs a finite catalog duration for timeline display, but the
    decoder's EOF is authoritative. An explicitly supplied duration retains the
    legacy timed API; callers selecting full playback pass ``playback_mode``.
    """
    if duration_s is not None and (not _finite_number(duration_s) or duration_s <= 0):
        raise ValueError('Session duration must be positive and finite')
    if playback_mode is None:
        playback_mode = 'timed' if item['kind']=='still' or duration_s is not None else 'full'
    if playback_mode not in ('full', 'timed'):
        raise ValueError('Playback mode must be full or timed')
    if playback_mode == 'full':
        if item['kind'] not in ('audio', 'video'):
            raise ValueError('Full playback applies only to audio or video files')
        duration_s = item.get('duration_s')
        if not _finite_number(duration_s) or duration_s <= 0:
            raise ValueError('Full playback requires a positive finite catalog duration')
    elif duration_s is None:
        if item['kind'] != 'still':
            raise ValueError('Timed audio/video playback needs an explicit duration')
        duration_s = 60.
    return playback_mode, float(duration_s)


class WelfareSession:
    """One explicitly initiated segment with accurate provenance and no cooldown.

    ``start`` records an explicit operator decision; it never plays media itself.
    Rejected starts leave active state unchanged. Output errors must call
    ``stop('media_error')``. Closing the viewer calls ``stop('window_closed')``.
    An operator may authorize one segment or a bounded WelfareProgram; neither
    action is recorded as animal choice unless it was separately observed.
    """

    def __init__(self, root=None, state_dir=None, clock=time.monotonic, wall_clock=time.time):
        self.root = Path(root) if root is not None else ROOT
        self.catalog = load_catalog(self.root)
        self.items = {item['id']: item for item in self.catalog['items']}
        self.state_dir = Path(state_dir) if state_dir is not None else Path.home() / '.local/state/dengo/welfare'
        self.clock, self.wall_clock = clock, wall_clock
        self.active = None
        self.last = None
        self._deadline = None
        self.logging_error = ''
        self._read_saved_state()

    def _read_saved_state(self):
        """Check old state without restoring playback or an obsolete quiet gate."""
        try:
            path = self.state_dir / 'session_state.json'
            if not path.exists():
                return
            with path.open() as stream:
                raw = stream.read(100_001)
            if len(raw) > 100_000:
                raise ValueError('Saved welfare state is too large')
            state = json.loads(raw)
            if not isinstance(state, dict):
                raise ValueError('Saved welfare state must be an object')
            # Old quiet timestamps and interrupted-playing flags are historical
            # metadata only. This version always opens idle, ready for a new
            # explicit operator request, with no replay or inherited countdown.
        except (OSError, ValueError, TypeError) as exc:
            self.logging_error = f'Could not read welfare state: {exc}'

    def _persist(self, record):
        try:
            self.state_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
            line = json.dumps(record, ensure_ascii=False, allow_nan=False)
            with (self.state_dir / 'sessions.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(line + '\n')
            state = {'schema_version': 1, 'playing': self.active is not None,
                     'quiet_until_unix_s': 0, 'quiet_duration_s': 0}
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.state_dir,
                                             prefix='.session-', delete=False) as stream:
                temporary = Path(stream.name)
                try:
                    json.dump(state, stream, allow_nan=False)
                    stream.flush()
                    os.fsync(stream.fileno())
                    temporary.replace(self.state_dir / 'session_state.json')
                finally:
                    if temporary.exists():
                        temporary.unlink()
            self.logging_error = ''
        except (OSError, ValueError, TypeError) as exc:
            # A logging error must never prevent the player being stopped.
            self.logging_error = f'Welfare record not fully saved: {exc}'

    def available(self, species, include_review=False):
        if species not in SPECIES:
            raise ValueError('Unknown species')
        return [copy.deepcopy(item) for item in self.items.values()
                if species in item['species'] and (include_review or
                    (item['id'] != 'V02' and item.get('gate') != 'review'))]

    def start(self, media_id, species, *, consent=False, social_enabled=False,
              volume=20, muted=False, still_id='S00', duration_s=None, context=None,
              initiation=None, playback_mode=None):
        if self.active is not None:
            raise ValueError('A media session is already active')
        item = self.items.get(media_id)
        if item is None or media_id == 'V05':
            raise ValueError('Unknown or withdrawn media')
        if species not in SPECIES or species not in item['species']:
            raise ValueError('This media is not listed for the selected species')
        if media_id == 'V02' or item.get('gate') == 'review':
            raise ValueError('V02 is staff review only and cannot be presented to animals')
        if media_id in SOCIAL_IDS and social_enabled is not True:
            raise ValueError('Enable this social video explicitly for this session')
        if initiation not in (None, 'operator', 'program'):
            raise ValueError('Unknown media initiation source')
        if not isinstance(consent, bool):
            raise ValueError('Observed choice must be true or false')
        if consent is not True and initiation not in ('operator', 'program'):
            raise ValueError('Explicit operator playback or an observed choice is required')
        if not _finite_number(volume) or volume not in VOLUME_PERCENT:
            raise ValueError('Player gain must be 5, 10 or 20 percent')
        playback_mode, duration_s = resolve_playback(item, duration_s, playback_mode)
        if not isinstance(muted, bool):
            raise ValueError('Video mute must be true or false')
        if context is not None and not isinstance(context, dict):
            raise ValueError('Session context must be an object')
        # Validate serializability before changing state, keeping UI failures
        # observable instead of creating an unrecordable half-started session.
        context = json.loads(json.dumps(context or {}, ensure_ascii=False, allow_nan=False))
        if len(json.dumps(context)) > 32_000:
            raise ValueError('Session context is too large')
        path = media_path(item, self.root)
        if item['kind'] == 'still':
            still_id = media_id
        elif item['kind'] == 'video':
            still_id = 'S00'
        still = self.items.get(still_id)
        if still is None or still['kind'] != 'still':
            raise ValueError('Choose a valid static image')
        still_path = media_path(still, self.root)
        now = self.clock()
        self.active = {
            'session_id': uuid.uuid4().hex, 'media_id': media_id, 'species': species,
            'kind': item['kind'], 'title': item['title'], 'path': str(path),
            'still_id': still_id, 'still_path': str(still_path), 'volume': int(volume),
            'muted': bool(muted or item['kind'] == 'still'),
            'duration_s': duration_s, 'playback_mode': playback_mode,
            'decoder_position_s': 0., 'decoder_duration_s': None,
            'started_monotonic_s': now,
            'started_unix_s': self.wall_clock(), 'context': context,
            # An operator click authorizes output; it is not evidence that an
            # animal selected it. Preserve the old field for existing readers.
            'consent': consent, 'choice_observed': consent,
            'initiation': initiation or 'observed_choice',
            'social_enabled': bool(media_id in SOCIAL_IDS),
        }
        self._deadline = now + duration_s if playback_mode=='timed' else None
        self._persist({'event': 'start', **copy.deepcopy(self.active)})
        return copy.deepcopy(self.active)

    def stop(self, reason='manual', observation=''):
        if self.active is None:
            return None
        record = copy.deepcopy(self.active)
        record.update(event='end', reason=str(reason)[:200], observation=str(observation)[:8000],
                      ended_unix_s=self.wall_clock(),
                      elapsed_s=max(0.0, self.clock() - self.active['started_monotonic_s']))
        self.active = None
        self._deadline = None
        self.last = record
        self._persist(record)
        return copy.deepcopy(record)

    def tick(self):
        if self.active is not None and self._deadline is not None and self.clock() >= self._deadline:
            return self.stop('time_limit')
        return None

    def update_playback(self, position_s, duration_s=None):
        """Accept decoder progress in memory only; never ends or journals media.

        Loading/stalls do not consume full-file playback time. A reported final
        position also does not imply EOF: the owner still waits for the decoder.
        """
        if not _finite_number(position_s) or position_s < 0:
            raise ValueError('Decoder position must be nonnegative and finite')
        if duration_s is not None and (not _finite_number(duration_s) or duration_s <= 0):
            raise ValueError('Decoder duration must be positive and finite')
        if self.active is None:
            return
        self.active['decoder_position_s'] = float(position_s)
        if duration_s is not None:
            self.active['decoder_duration_s'] = float(duration_s)
            if self.active['playback_mode']=='full':
                self.active['duration_s'] = float(duration_s)

    def status(self):
        """Read state only; call tick from the output owner's periodic timer."""
        remaining = 0.
        if self.active is not None:
            remaining = (self._deadline-self.clock() if self._deadline is not None else
                         self.active['duration_s']-self.active['decoder_position_s'])
        return {'phase': 'playing' if self.active is not None else 'idle',
                'remaining_s': max(0., remaining),
                'time_limit_reached': bool(self.active is not None and self._deadline is not None
                                           and self.clock() >= self._deadline),
                'quiet_remaining_s': 0.0, 'active': copy.deepcopy(self.active),
                'last': copy.deepcopy(self.last), 'logging_error': self.logging_error}

    def record_observation(self, context):
        """Record observed behavior or no-choice without triggering playback."""
        if not isinstance(context, dict):
            raise ValueError('Observation must be an object')
        context = json.loads(json.dumps(context, ensure_ascii=False, allow_nan=False))
        if len(json.dumps(context)) > 32_000:
            raise ValueError('Observation is too large')
        session = self.active or self.last or {}
        record = {'event': 'observation', 'recorded_unix_s': self.wall_clock(),
                  'session_id': context['session_id'] if 'session_id' in context else session.get('session_id'),
                  'context': context}
        self._persist(record)
        return copy.deepcopy(record)

    def recent_history(self, limit=8):
        """Read a bounded tail, newest first; no large-file reads in UI refresh."""
        if not isinstance(limit, int) or isinstance(limit, bool) or not 1 <= limit <= 100:
            raise ValueError('History limit must be from 1 to 100')
        try:
            with (self.state_dir / 'sessions.jsonl').open('rb') as stream:
                stream.seek(0, os.SEEK_END)
                size = stream.tell()
                offset = max(0, size - 256 * 1024)
                stream.seek(offset)
                if offset:
                    stream.readline()  # Discard a possibly partial first record.
                lines = stream.read(256 * 1024).decode('utf-8', errors='replace').splitlines()
            result = []
            for line in reversed(lines):
                try:
                    record = json.loads(line)
                except ValueError:
                    continue
                if isinstance(record, dict):
                    result.append(record)
                    if len(result) >= limit:
                        break
            return result
        except FileNotFoundError:
            return []
        except OSError as exc:
            self.logging_error = f'Could not read welfare history: {exc}'
            return []
