"""Bounded, private application memory for simulation planning decisions.

This module uses no network, robot interface or model API. A remembered plan is
not an execution result. Cached selections must be compiled and validated again
against current state; stored flags never confer permission to move hardware.
"""
from __future__ import annotations

from collections.abc import Mapping
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import stat
import threading
import time
import uuid


MAX_RESULT_BYTES = 2 * 1024 * 1024
MAX_EPISODES = 1000
_PRIVATE_KEYS = frozenset({
    'api_key', 'apikey', 'openrouter_api_key', 'authorization', 'password',
    'secret', 'access_token', 'refresh_token', 'bearer', 'headers', 'env',
    'environment', 'prompt', 'system_prompt', 'messages', 'raw_image',
    'raw_images', 'image', 'images', 'image_url', 'image_base64', 'b64_json',
    'raw_rgb', 'raw_depth', 'raw_thermal', 'raw_frames', 'image_data',
})
_FALSE_FLAGS = frozenset({
    'physical_execution_performed', 'hardware_execution_eligible',
    'hardware_execution_allowed', 'hardware_authorized', 'execution_authorized',
})
_INITIAL_STATES = frozenset({'planned', 'needs_input', 'unresolved', 'error'})
_OUTCOME_STATES = _INITIAL_STATES | frozenset({
    'previewed', 'simulated', 'simulation_completed', 'failed', 'cancelled',
    'superseded', 'rejected',
})
_SECRET = re.compile(r'\bsk-[A-Za-z0-9_-]{8,}|\bBearer\s+\S+', re.IGNORECASE)
_PATH = re.compile(
    r'file://[^\s\"\'<>]+|(?:~/|/[A-Za-z0-9_.~-]+/)[^\s\"\'<>]*'
    r'|[A-Za-z]:\\[^\s\"\'<>]+')
_IMAGE_DATA = re.compile(r'data:image/[^\s]+', re.IGNORECASE)
_BASE64 = re.compile(r'^[A-Za-z0-9+/=\r\n]{2048,}$')


def _text(value, limit):
    """Redact credentials, embedded images and local paths before persistence."""
    if not isinstance(value, str):
        raise ValueError('Memory text fields must be strings')
    if _BASE64.fullmatch(value):
        return '[binary data omitted]'
    value = _IMAGE_DATA.sub('[image omitted]', value)
    value = _SECRET.sub('[credential omitted]', value)
    value = _PATH.sub('[path omitted]', value)
    return value[:limit]


def _clean_result(result):
    if not isinstance(result, Mapping):
        raise ValueError('Memory result must be a JSON object')
    count = 0

    def clean(value, depth=0):
        nonlocal count
        count += 1
        if count > 100000 or depth > 24:
            raise ValueError('Memory result exceeds nesting or item limit')
        if isinstance(value, Mapping):
            output = {}
            for key, item in value.items():
                if not isinstance(key, str) or len(key) > 200:
                    raise ValueError('Invalid memory result field name')
                normalized = key.lower().replace('-', '_')
                if normalized in _PRIVATE_KEYS or normalized.endswith(('_api_key', '_password', '_secret')):
                    continue
                if normalized in _FALSE_FLAGS:
                    output[key] = False
                elif normalized in {'path', 'file', 'filename', 'filepath', 'file_path'} and isinstance(item, str):
                    output[key] = '[path omitted]'
                else:
                    output[key] = clean(item, depth + 1)
            return output
        if isinstance(value, (list, tuple)):
            if len(value) > 10000:
                raise ValueError('Memory list exceeds item limit')
            return [clean(item, depth + 1) for item in value]
        if isinstance(value, str):
            return _text(value, 16384)
        if value is None or isinstance(value, (bool, int)):
            return value
        if isinstance(value, float) and math.isfinite(value):
            return value
        raise ValueError('Memory result contains unsupported or non-finite data')

    result = clean(result)
    # source describes the planner (local/cloud/memory), not physical evidence.
    result['provenance'] = 'simulation'
    result['physical_execution_performed'] = False
    result['hardware_execution_eligible'] = False
    result['hardware_execution_allowed'] = False
    result['status'] = result.get('status', 'unresolved')
    if not isinstance(result['status'], str) or result['status'] not in _INITIAL_STATES:
        result['status'] = 'unresolved'
    encoded = json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    if len(encoded.encode('utf-8')) > MAX_RESULT_BYTES:
        raise ValueError('Memory result exceeds 2 MiB')
    return result, encoded


def _number(value, name, minimum=0):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < minimum:
        raise ValueError(f'{name} must be a finite number >= {minimum}')
    return float(value)


def _fingerprint(value):
    # Never truncate an identifier: otherwise distinct contexts could alias.
    if not isinstance(value, str) or not value or len(value) > 256 or _text(value, 256) != value:
        raise ValueError('Fingerprint must be a nonempty, non-sensitive identifier of at most 256 characters')
    return value


class AgentMemory:
    """SQLite decision episodes and atomic, persistent cloud-call budgeting.

    A single DB path coordinates workers on this host. Cloud reservations are
    consumed even if the API later fails, so process restarts cannot reset the
    hourly budget. The timeout is one second; lock contention never retries in
    an unbounded loop. Only records still in ``planned`` state are cacheable.
    """

    def __init__(self, path=None):
        self.path = Path(path).expanduser() if path is not None else (
            Path.home() / '.local/share/dengo/agent/memory.sqlite3')
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.path.parent.is_symlink():
            raise ValueError('Memory directory must not be a symlink')
        self.path.parent.chmod(0o700)
        flags = os.O_CREAT | os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0)
        fd = os.open(self.path, flags, 0o600)
        try:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
                raise ValueError('Memory database must be a regular unshared file')
            os.fchmod(fd, 0o600)
        finally:
            os.close(fd)
        self._lock = threading.RLock()
        self._connection = sqlite3.connect(str(self.path), timeout=1, check_same_thread=False)
        self._connection.row_factory = sqlite3.Row
        try:
            self._connection.execute('PRAGMA journal_mode=DELETE')
            self._connection.execute('PRAGMA busy_timeout=1000')
            self._connection.execute('PRAGMA secure_delete=ON')
            with self._connection:
                self._connection.executescript('''
                    CREATE TABLE IF NOT EXISTS episodes (
                        task_id TEXT PRIMARY KEY, created_at REAL NOT NULL,
                        updated_at REAL NOT NULL, scenario TEXT NOT NULL,
                        scene_hash TEXT NOT NULL, intent TEXT NOT NULL,
                        fingerprint TEXT NOT NULL, state TEXT NOT NULL,
                        summary TEXT NOT NULL DEFAULT '', result_json TEXT NOT NULL
                    );
                    CREATE INDEX IF NOT EXISTS episodes_created ON episodes(created_at);
                    CREATE INDEX IF NOT EXISTS episodes_fingerprint ON episodes(fingerprint, created_at);
                    CREATE TABLE IF NOT EXISTS escalations (
                        id INTEGER PRIMARY KEY, fingerprint TEXT NOT NULL,
                        claimed_at REAL NOT NULL
                    );
                    CREATE INDEX IF NOT EXISTS escalation_time ON escalations(claimed_at);
                    CREATE INDEX IF NOT EXISTS escalation_fingerprint ON escalations(fingerprint, claimed_at);
                ''')
        except Exception:
            self._connection.close()
            raise

    def remember(self, scenario, scene_hash, intent, fingerprint, result):
        """Store a planning decision, never infer successful physical execution."""
        scenario, scene_hash, intent, fingerprint = (
            _text(scenario, 100), _text(scene_hash, 256),
            _text(intent, 2000), _fingerprint(fingerprint))
        result, encoded = _clean_result(result)
        now, task_id = time.time(), uuid.uuid4().hex
        with self._lock, self._connection:
            self._connection.execute(
                'INSERT INTO episodes VALUES (?,?,?,?,?,?,?,?,?,?)',
                (task_id, now, now, scenario, scene_hash, intent, fingerprint,
                 result['status'], '', encoded))
            self._connection.execute('''DELETE FROM episodes WHERE task_id NOT IN
                (SELECT task_id FROM episodes ORDER BY created_at DESC, rowid DESC LIMIT ?)''',
                (MAX_EPISODES,))
        return task_id

    def recall(self, query='', scenario='', scene_hash='', limit=4):
        """Return compact context, not raw plans, images, prompts or credentials."""
        if isinstance(limit, bool) or not isinstance(limit, int):
            raise ValueError('Recall limit must be an integer')
        limit = max(0, min(limit, 20))
        if not limit:
            return []
        clauses, parameters = [], []
        for field, value, size in (('scenario', scenario, 100), ('scene_hash', scene_hash, 256)):
            value = _text(value, size)
            if value:
                clauses.append(f'{field} = ?')
                parameters.append(value)
        query = _text(query, 200).strip()
        if query:
            clauses.append('(instr(lower(intent), lower(?)) > 0 OR instr(lower(summary), lower(?)) > 0)')
            parameters.extend((query, query))
        where = ' WHERE ' + ' AND '.join(clauses) if clauses else ''
        with self._lock:
            rows = self._connection.execute(
                'SELECT * FROM episodes' + where + ' ORDER BY created_at DESC, rowid DESC LIMIT ?',
                parameters + [limit]).fetchall()
        episodes = []
        for row in rows:
            result = json.loads(row['result_json'])
            summary = row['summary'] or next((result[key] for key in ('summary', 'reason', 'message')
                                            if isinstance(result.get(key), str)), '')
            compact = {key: row[key] for key in (
                'task_id', 'created_at', 'updated_at', 'scenario', 'scene_hash', 'fingerprint', 'state')}
            compact.update(intent=row['intent'][:600], summary=summary[:600],
                           source=result.get('source', ''), provenance='simulation',
                           physical_execution_performed=False)
            decision = result.get('decision')
            targets = (decision.get('target_ids') if isinstance(decision, dict) else None)
            if targets is None:
                targets = result.get('target_ids', [])
            if isinstance(targets, list):
                compact['target_ids'] = [x[:100] for x in targets[:12] if isinstance(x, str)]
            episodes.append(compact)
        return episodes

    def cached(self, fingerprint, max_age_s=120):
        """Return only an unexecuted planning decision for the exact context."""
        fingerprint = _fingerprint(fingerprint)
        age = _number(max_age_s, 'max_age_s')
        now = time.time()
        with self._lock:
            row = self._connection.execute('''SELECT result_json, state, created_at FROM episodes
                WHERE fingerprint = ? ORDER BY created_at DESC, rowid DESC LIMIT 1''',
                (fingerprint,)).fetchone()
        if row and row['state'] == 'planned' and now-age <= row['created_at'] <= now:
            return json.loads(row['result_json'])
        return None

    def claim_escalation(self, fingerprint, cooldown_s=30, max_per_hour=12):
        """Atomically reserve a cloud escalation across processes and restarts."""
        fingerprint = _fingerprint(fingerprint)
        cooldown = _number(cooldown_s, 'cooldown_s')
        if cooldown > 3600:
            raise ValueError('cooldown_s must not exceed one hour')
        if isinstance(max_per_hour, bool) or not isinstance(max_per_hour, int) or not 1 <= max_per_hour <= 1000:
            raise ValueError('max_per_hour must be an integer between 1 and 1000')
        now = time.time()
        with self._lock:
            try:
                self._connection.execute('BEGIN IMMEDIATE')
                self._connection.execute('DELETE FROM escalations WHERE claimed_at < ?', (now-3600,))
                last = self._connection.execute(
                    'SELECT max(claimed_at) FROM escalations WHERE fingerprint = ?', (fingerprint,)).fetchone()[0]
                if last is not None and now-last < cooldown:
                    self._connection.rollback()
                    return False, 'cooldown'
                count = self._connection.execute('SELECT count(*) FROM escalations').fetchone()[0]
                if count >= max_per_hour:
                    self._connection.rollback()
                    return False, 'hourly_budget'
                self._connection.execute('INSERT INTO escalations(fingerprint, claimed_at) VALUES (?,?)',
                                         (fingerprint, now))
                self._connection.commit()
                return True, 'allowed'
            except sqlite3.OperationalError as exc:
                self._connection.rollback()
                if 'locked' in str(exc).lower() or 'busy' in str(exc).lower():
                    return False, 'memory_busy'
                raise
            except Exception:
                self._connection.rollback()
                raise

    def record_outcome(self, task_id, state, summary=''):
        """Record explicit simulation/UI feedback; physical success is unsupported."""
        if state not in _OUTCOME_STATES:
            raise ValueError('Outcome must be an explicit planning or simulation state')
        with self._lock, self._connection:
            cursor = self._connection.execute('''UPDATE episodes SET state=?, summary=?, updated_at=?
                WHERE task_id=?''', (state, _text(summary, 2000), time.time(), _text(task_id, 100)))
        return cursor.rowcount == 1

    def close(self):
        with self._lock:
            self._connection.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
