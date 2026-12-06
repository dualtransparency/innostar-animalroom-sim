# Restore Welfare stimulus media

The public source includes the player, program catalog, generated interface artwork and [MEDIA_MANIFEST.json](MEDIA_MANIFEST.json). The 23 stimulus files under `assets/welfare/media/` are supplied separately. They are not robot recordings. Source publication does not grant redistribution rights to third-party music, images or videos; the two locally supplied large dog videos are not uploaded publicly.

A clone can open the UI before restoration, but programs referencing absent media cannot play. The repository ignores the entire media directory, independently of file extension. Keep the versioned manifest from this snapshot; it defines the expected filenames, sizes and SHA-256 hashes.

## Option 1: copy an existing authorized local media directory

Run from the new checkout, replacing the source path with the directory holding the original files:

```bash
cd ~/svtrobo_4ws
mkdir -p assets/welfare/media
cp -a /path/to/original/assets/welfare/media/. assets/welfare/media/
```

On the original robot host, `/home/openarm/svtrobo_4ws/assets/welfare/media` is the original source directory. Copy into a separate checkout; do not copy a directory onto itself. Then run the verification command below.

## Option 2: restore the known local pre-maintenance archive

The backup on the original host is:

`/home/openarm/dengo-backups/20261206-pre-canfix/dengo-welfare-media-20261206.tar`

It is a local backup, not a GitHub download. Transfer it privately if restoring another host. The following command accepts only manifest-listed regular media files from that archive, rejects links and other unexpected entries, and verifies content before installing each file. It does not replace the versioned manifest.

```bash
cd ~/svtrobo_4ws
python3 - /home/openarm/dengo-backups/20261206-pre-canfix/dengo-welfare-media-20261206.tar <<'PY'
import hashlib
import json
from pathlib import Path, PurePosixPath
import sys
import tarfile

root = Path.cwd().resolve()
manifest_path = 'assets/welfare/MEDIA_MANIFEST.json'
items = json.loads((root / manifest_path).read_text())['files']
expected = {item['path']: item for item in items}
assert len(expected) == len(items), 'Duplicate manifest entries'
seen = set()
with tarfile.open(sys.argv[1], 'r:') as archive:
    for member in archive:
        name = member.name
        if name == manifest_path and member.isfile():
            continue  # Keep this checkout's trusted manifest.
        rel = PurePosixPath(name)
        if (name not in expected or not member.isfile()
                or rel.is_absolute() or '..' in rel.parts or name in seen):
            raise SystemExit('Unexpected archive member: ' + name)
        if rel.parts[:3] != ('assets', 'welfare', 'media'):
            raise SystemExit('Unexpected manifest path: ' + name)
        item = expected[name]
        if member.size != item['size_bytes']:
            raise SystemExit('Size mismatch: ' + name)
        content = archive.extractfile(member).read()
        if hashlib.sha256(content).hexdigest() != item['sha256']:
            raise SystemExit('SHA-256 mismatch: ' + name)
        target = root / name
        if any(p.is_symlink() for p in [target, *target.parents]):
            raise SystemExit('Refusing symlink destination: ' + name)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
        seen.add(name)
if seen != set(expected):
    raise SystemExit('Archive is incomplete: ' + str(sorted(set(expected) - seen)))
print('Restored and verified', len(seen), 'media files')
PY
```

## Verify either restoration method

```bash
cd ~/svtrobo_4ws
python3 - <<'PY'
import hashlib
import json
from pathlib import Path, PurePosixPath

root = Path.cwd().resolve()
items = json.loads((root / 'assets/welfare/MEDIA_MANIFEST.json').read_text())['files']
failures = []
for item in items:
    rel = PurePosixPath(item['path'])
    if rel.is_absolute() or '..' in rel.parts or rel.parts[:3] != ('assets', 'welfare', 'media'):
        raise SystemExit('Invalid manifest path: ' + str(rel))
    path = root / str(rel)
    if any(p.is_symlink() for p in [path, *path.parents]) or not path.is_file():
        failures.append(str(rel) + ': missing file or symlink')
        continue
    sha = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            sha.update(block)
    if path.stat().st_size != item['size_bytes'] or sha.hexdigest() != item['sha256']:
        failures.append(str(rel) + ': size/hash mismatch')
if failures:
    raise SystemExit('\n'.join(failures))
print('Verified', len(items), 'media files; playback dependencies may now be tested.')
PY
```

This verifies file identity, not audio-device routing or playback codecs. Use the Welfare studio to check playback after installing the pinned GUI requirements. Restoring media or running these checks does not start robot motion.
