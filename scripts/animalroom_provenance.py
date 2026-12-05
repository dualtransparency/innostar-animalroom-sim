"""Offline identity checks for pinned Git or vendored InnoStar sources.

The merged repository carries its original scene snapshot as ordinary files,
not a submodule pointing back to itself. Vendored identity requires the pinned
origin/commit and SHA-256 checks, not merely a revision string in a marker file.
No Git process, network, model, device or control interface is opened here.
"""
from collections import OrderedDict
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat
import threading


EXPECTED_COMMIT = '10c19679c8c9ff21efa1e45ae65de66c75efb38b'
REPOSITORY = 'https://github.com/dualtransparency/innostar-animalroom-sim.git'
MANIFEST_NAME = 'DENGO_UPSTREAM.json'
REQUIRED_FILES = frozenset((
    'assets/environment.xml', 'assets/scene.json',
    'assets/dogroom/environment.xml', 'assets/dogroom/scene.json',
    'sim/agents.py', 'sim/animal_motion.py',
))
_VERIFIED = OrderedDict()
_CACHE_LIMIT = 4
_LOCK = threading.RLock()


def _identity(info):
    return (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns,
            info.st_ctime_ns, info.st_mode)


def _relative_path(value):
    if not isinstance(value, str) or not value or '\\' in value or '\x00' in value:
        raise ValueError('Invalid vendored source path')
    path = PurePosixPath(value)
    if (not path.parts or path.is_absolute() or path.as_posix() != value or
            any(part in ('', '.', '..', '.git') for part in path.parts) or
            value == MANIFEST_NAME):
        raise ValueError('Vendored source path leaves the allowed source tree')
    return path


def _file_identity(root, relative):
    """Reject every symlink component, directories, and non-regular files."""
    current = root
    parts = PurePosixPath(relative).parts
    for index, part in enumerate(parts):
        current = current / part
        info = current.lstat()
        if stat.S_ISLNK(info.st_mode):
            raise ValueError('Vendored source symlinks are not allowed: '+relative)
        expected = stat.S_ISREG if index == len(parts)-1 else stat.S_ISDIR
        if not expected(info.st_mode):
            raise ValueError('Invalid vendored source file type: '+relative)
    return _identity(info)


def _sha256_file(path, expected_identity):
    descriptor = os.open(path, os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0))
    with os.fdopen(descriptor, 'rb') as stream:
        if _identity(os.fstat(stream.fileno())) != expected_identity:
            raise ValueError('Vendored source changed during verification')
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            digest.update(chunk)
        if _identity(os.fstat(stream.fileno())) != expected_identity:
            raise ValueError('Vendored source changed during verification')
    return digest.hexdigest()


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('Duplicate key in vendored source manifest')
        result[key] = value
    return result


def verify_vendored(repository):
    """Return a verified manifest, retaining the immutable original source pin.

    Successful inventory signatures are cached for at most four checkouts.
    Every call rechecks all file identities (inode, size, nanosecond mtime and
    ctime, mode), so replacement or same-size/mtime-preserving edits invalidate
    the cache. The 70 MB source tree is not rehashed on ordinary repeated reads.
    """
    root = Path(repository).absolute()
    if root.is_symlink() or not root.is_dir():
        raise ValueError('Vendored source root must be a real directory')
    if (root/'.git').exists() or (root/'.git').is_symlink():
        raise ValueError('Vendored source tree must not contain Git metadata')
    manifest_path = root / MANIFEST_NAME
    manifest_identity = _file_identity(root, MANIFEST_NAME)
    if manifest_identity[2] > 2*1024*1024:
        raise ValueError('Vendored source manifest is too large')
    manifest = json.loads(manifest_path.read_text(), object_pairs_hook=_unique_object)
    if _file_identity(root, MANIFEST_NAME) != manifest_identity:
        raise ValueError('Vendored source manifest changed during verification')
    if (not isinstance(manifest, dict) or type(manifest.get('schema_version')) is not int or
            manifest.get('schema_version') != 1 or manifest.get('repository') != REPOSITORY or
            manifest.get('commit') != EXPECTED_COMMIT):
        raise ValueError('Vendored source identity differs from the pinned InnoStar revision')
    files = manifest.get('files')
    if not isinstance(files, dict) or not 1 <= len(files) <= 10000 or not REQUIRED_FILES.issubset(files):
        raise ValueError('Vendored source manifest lacks required runtime files')
    for name, digest in files.items():
        _relative_path(name)
        if not isinstance(digest, str) or re.fullmatch(r'[0-9a-f]{64}', digest) is None:
            raise ValueError('Invalid vendored SHA-256: '+name)
    names = sorted(files)
    inventory = tuple((name, _file_identity(root, name)) for name in names)
    signature = (manifest_identity, inventory)
    key = str(root)
    with _LOCK:
        if _VERIFIED.get(key) == signature:
            _VERIFIED.move_to_end(key)
            return manifest
        for name, info in inventory:
            if _sha256_file(root/name, info) != files[name]:
                raise ValueError('Vendored source hash mismatch: '+name)
        if (_file_identity(root, MANIFEST_NAME) != manifest_identity or
                tuple((name, _file_identity(root, name)) for name in names) != inventory):
            raise ValueError('Vendored source changed during verification; retry after edits finish')
        _VERIFIED[key] = signature
        _VERIFIED.move_to_end(key)
        while len(_VERIFIED) > _CACHE_LIMIT:
            _VERIFIED.popitem(last=False)
    return manifest


def read_revision(repository):
    """Read pinned source identity from a verified vendor tree or Git metadata."""
    repo = Path(repository)
    marker = repo / MANIFEST_NAME
    if marker.exists() or marker.is_symlink():
        return verify_vendored(repo)['commit']
    directory = repo / '.git'
    if directory.is_file():
        pointer = directory.read_text().strip()
        if not pointer.startswith('gitdir: ') or '\n' in pointer:
            raise ValueError('Invalid InnoStar gitdir pointer')
        target = pointer[len('gitdir: '):]
        if not target or '\x00' in target:
            raise ValueError('Invalid InnoStar gitdir pointer')
        directory = (directory.parent / target).resolve()
    if not directory.is_dir():
        raise ValueError('Pinned InnoStar sources are missing; restore the repository source files')
    head = (directory / 'HEAD').read_text().strip()

    def commit_id(value):
        if len(value) != 40 or any(c not in '0123456789abcdef' for c in value):
            raise ValueError('Invalid InnoStar commit identifier')
        return value

    if not head.startswith('ref: '):
        return commit_id(head)
    ref = head[5:]
    if not ref.startswith('refs/') or '..' in Path(ref).parts or '\n' in ref or '\\' in ref:
        raise ValueError('Invalid InnoStar git reference')
    directories = [directory]
    common = directory / 'commondir'
    if common.is_file():
        value = common.read_text().strip()
        if not value or '\n' in value or '\x00' in value:
            raise ValueError('Invalid InnoStar common git directory')
        directories.append((directory / value).resolve())
    for metadata in directories:
        path = metadata / ref
        if path.is_file():
            return commit_id(path.read_text().strip())
        packed = metadata / 'packed-refs'
        if packed.is_file():
            for row in packed.read_text().splitlines():
                if row and not row.startswith(('#', '^')):
                    commit, _, name = row.partition(' ')
                    if name == ref:
                        return commit_id(commit)
    raise ValueError('Unable to resolve InnoStar git reference')
