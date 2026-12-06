#!/usr/bin/env python3
"""Export a reviewed source snapshot. No Git push, services or device operations.

Default is a manifest summary only. --write copies into a NEW empty directory
outside this workspace. Source credentials and runtime files are never changed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
DIRECTORIES = ('src','scripts','docs','deploy','assets','fabrication','URDF','simulation','2DOFMotors')
INTEGRATED_DIRECTORIES = ('sim','robot','config','tests','examples','.github')
ROOT_FILES = ('.gitattributes','AGENTS.md','openarm_execute_report_trajectory.py',
              'openarm_real_moveit_plan_execute.py')
INTEGRATED_ROOT_FILES = ('Makefile','NOTICE.md','requirements.txt','requirements-build.txt',
                         'constraints.txt','pyproject.toml','setup.cfg')
EXTERNAL = ('external/zed_depth_research','external/tiny1c_sdk',
            'external/engineer_speech','external/welfare_mirror')
MAINTENANCE = ('maintenance/peak_usb_20261205/source','maintenance/peak_usb_20261205/tests',
               'maintenance/peak_usb_20261205/bundle','maintenance/peak_usb_livepatch_20261205')
SKIP_PARTS = {'.git','node_modules','__pycache__','.pytest_cache','generated','__MACOSX',
              'downloads','toolchain','build','install','log','.secrets','.ssh',
              'artifacts','release-assets'}
SKIP_SUFFIXES = {'.pyc','.pyo','.o','.ko','.a','.so','.exe','.dll','.zip','.7z','.rar',
                 '.gz','.xz','.bz2','.obj','.hex','.axf','.elf','.pdb','.ilk',
                 '.pcbdoc','.schdoc','.step','.stp','.bak','.tmp','.log',
                 '.pem','.key','.db','.sqlite','.sqlite3','.mp4','.avi','.mkv'}
PASSWORD_FILE = 'src/linker_hand_ros2_sdk/linker_hand_ros2_sdk/LinkerHand/config/setting.yaml'
UPSTREAM = dict(path='external/innostar-animalroom-sim',
                url='https://github.com/dualtransparency/innostar-animalroom-sim.git',
                commit='10c19679c8c9ff21efa1e45ae65de66c75efb38b')
VENDOR_MANIFEST = 'DENGO_UPSTREAM.json'


def vendored_manifest():
    """Return verified provenance, or None for the legacy standalone export."""
    target=ROOT/UPSTREAM['path']
    marker=target/VENDOR_MANIFEST
    if not marker.exists() and not marker.is_symlink():return None
    from animalroom_provenance import verify_vendored
    return verify_vendored(target)


def _excluded(rel):
    # Stimulus media are distributed separately, regardless of file extension.
    # Keep their manifest, restore instructions and generated UI art in source.
    if rel.parts[:3] == ('assets', 'welfare', 'media'):
        return True
    # .obj is also Wavefront geometry. Keep reviewed model trees, while still
    # excluding Windows/compiler objects elsewhere in the vendor toolchains.
    mesh_obj=rel.suffix.lower()=='.obj' and rel.parts[0] in ('robot','assets','URDF')
    return (any(part in SKIP_PARTS or part.startswith('.venv') for part in rel.parts)
            or rel.suffix.lower() in SKIP_SUFFIXES and not mesh_obj
            or rel.name.startswith('.env')
            or rel.name in ('.DS_Store','baseline_mock','patched_mock')
            or rel.name.startswith('.') and (rel.name.endswith('.cmd') or rel.name=='tmp_versions'))


def selected_files():
    result = []
    vendor=vendored_manifest()
    directories=(*DIRECTORIES,*EXTERNAL,*MAINTENANCE,
                 *(INTEGRATED_DIRECTORIES if vendor else ()))
    for directory in directories:
        for path in (ROOT/directory).rglob('*'):
            rel=path.relative_to(ROOT)
            if _excluded(rel):continue
            if path.is_symlink():raise ValueError('Review symbolic link before export: '+str(rel))
            if not path.is_file():continue
            result.append(rel)
    root_files=(*ROOT_FILES,*(INTEGRATED_ROOT_FILES if vendor else ()))
    for name in root_files:
        path=ROOT/name
        if path.is_symlink():raise ValueError('Review symbolic link before export: '+name)
        if path.is_file():result.append(Path(name))
    if vendor:
        # Include exactly the verified snapshot, not arbitrary runtime files
        # created under it. Preserve bytes so its provenance remains valid.
        for name in (*vendor['files'],VENDOR_MANIFEST):
            rel=Path(UPSTREAM['path'])/name
            if _excluded(Path(name)):
                raise ValueError('Vendored manifest contains excluded release content: '+name)
            result.append(rel)
    return sorted(set(result))


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def export(destination):
    destination=destination.resolve()
    if destination==ROOT or ROOT in destination.parents:
        raise ValueError('Export must be outside the active robot workspace')
    if destination.exists() and any(destination.iterdir()):
        raise ValueError('Destination must be a new empty directory')
    vendor=vendored_manifest()
    files=selected_files();destination.mkdir(parents=True,exist_ok=True)
    entries=[]
    for rel in files:
        source,target=ROOT/rel,destination/rel;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source,target)
        normalized = False
        if target.suffix in ('.py','.sh') and not str(rel).startswith(UPSTREAM['path']+'/'):
            raw=target.read_bytes(); normalized=b'\r\n' in raw
            if normalized:target.write_bytes(raw.replace(b'\r\n',b'\n'))
        if str(rel)==PASSWORD_FILE:
            text=source.read_text()
            text,count=re.subn(r'(?m)^PASSWORD\s*:.*$', 'PASSWORD: ""  # Supply locally only if using legacy SDK CAN setup.',text)
            if count!=1:raise ValueError('Expected one legacy password setting')
            target.write_text(text)
        entries.append(dict(path=str(rel),sha256=digest(target),bytes=target.stat().st_size,
                            source_modified_for_release=str(rel)==PASSWORD_FILE or normalized))
    original=destination/'docs/vendor_chassis_README.md'
    previous_vendor=ROOT/'docs/vendor_chassis_README.md'
    shutil.copy2(previous_vendor if previous_vendor.is_file() else ROOT/'README.md',original)
    readme=destination/'README.md'
    shutil.copy2(ROOT/'README.md' if vendor else ROOT/'docs/release_README.md',readme)
    # Root ignore rules apply even to formerly tracked vendor dependencies.
    ignore='''# Runtime, credentials, dependency caches and generated artifacts
build/
install/
log/
.venv*/
__pycache__/
*.py[cod]
.pytest_cache/
node_modules/
.env
.env.*
!.env.example
*.pem
*.key
*.log
*.sqlite*
*.db
/simulation/generated/
/deploy/generated/
/external/tiny1c_sdk/libiruvc.so
/assets/welfare/media/
*.o
*.ko
*.exe
*.dll
'''
    if vendor and (ROOT/'.gitignore').is_file():
        ignore=(ROOT/'.gitignore').read_text().rstrip()+'\n\n'+ignore
    (destination/'.gitignore').write_text(ignore)
    generated=['README.md','docs/vendor_chassis_README.md','.gitignore']
    if not vendor:
        (destination/'.gitmodules').write_text('[submodule "external/innostar-animalroom-sim"]\n'
            '\tpath = external/innostar-animalroom-sim\n'
            '\turl = '+UPSTREAM['url']+'\n')
        generated.append('.gitmodules')
    else:
        from animalroom_provenance import verify_vendored
        verify_vendored(destination/UPSTREAM['path'])
    for rel in generated:
        p=destination/rel;entries.append(dict(path=rel,sha256=digest(p),bytes=p.stat().st_size,
                                            source_modified_for_release=True))
    report=dict(schema_version=1,version='dengo-pre-canfix-2026-12-06' if vendor else 'stable-2026-12-06',kind='dengo_source_snapshot',
        source_vendor_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_history_imported=False,source_workspace_modified=False,
        submodules=[] if vendor else [UPSTREAM],
        vendored_dependencies=[dict(UPSTREAM,manifest=VENDOR_MANIFEST)] if vendor else [],
        files=list({entry['path']:entry for entry in entries}.values()),
        excluded=['runtime logs and recordings','build/install/virtualenv/cache/node_modules',
                  'duplicate archives and Windows installers','kernel binaries/toolchains/downloads',
                  'optional Tiny1-C SDK binary: restore from pinned source with hash verification',
                  'Welfare stimulus media: restore separately using assets/welfare/MEDIA_MANIFEST.json',
                  'legacy configured password: empty in release copy','cloud API keys and agent private memory'],
        validation_scope='Pre-CAN-fix software snapshot; laboratory physical workflow still requires attended validation; peak_usb log storm unresolved')
    (destination/'RELEASE_MANIFEST.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    return report


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--destination',type=Path)
    parser.add_argument('--write',action='store_true')
    args=parser.parse_args(argv)
    if args.write:
        if args.destination is None:parser.error('--write requires --destination')
        report=export(args.destination)
        print(json.dumps({'destination':str(args.destination),'files':len(report['files']),
                          'bytes':sum(r['bytes'] for r in report['files']),'submodules':report['submodules']}))
    else:
        files=selected_files()
        vendor=vendored_manifest()
        print(json.dumps({'read_only':True,'files':len(files),
                          'bytes':sum((ROOT/p).stat().st_size for p in files),
                          'submodules':[] if vendor else [UPSTREAM],
                          'vendored_dependencies':[UPSTREAM] if vendor else []}))
    return 0


if __name__=='__main__':raise SystemExit(main())
