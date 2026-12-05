#!/usr/bin/env python3
"""Check a release checkout; fetch pinned external files only with explicit flags.

Default/--check is offline and read-only. This tool never builds or loads an
SDK, opens a robot/camera interface, changes CAN, installs a service or runs a
viewer. SDK acquisition does not establish permission to redistribute binaries.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import urllib.request
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
ANIMAL_REPO='https://github.com/dualtransparency/innostar-animalroom-sim.git'
ANIMAL_COMMIT='10c19679c8c9ff21efa1e45ae65de66c75efb38b'
SDK_COMMIT='6485cdafe0a0a8dd1fbe1ebab4be0d1fd58abcac'
SDK_SHA256='0d787f248e606d83dc428376c76b4f17fe3dafe4178ebeb3a7e9c4e970f9fbc9'
SDK_URL=('https://raw.githubusercontent.com/matbeedotcom/Tiny-1C-Python-Bindings/'
         +SDK_COMMIT+'/libs/linux/x86-linux_libs/libiruvc.so')


def sha256(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()


def _inside(root,path):
    if not path.resolve().is_relative_to(root.resolve()):
        raise ValueError('Dependency path resolves outside the requested checkout')


def check(root):
    """Inspect files only; credential files and live telemetry are never read."""
    from animalroom_scene import _read_revision
    required=[
        'URDF/mobile_robot_original/mujoco/scene_floating.xml',
        'URDF/mobile_robot_original/config/hand_mimic.json',
        'simulation/config/whole_robot_mapping.json',
        'simulation/config/facility_execution_profiles.json',
        'simulation/requirements-whole-robot.txt',
        'simulation/requirements-agent-lock.txt',
        'src/svtrobo_swerve/CMakeLists.txt',
    ]
    missing=[name for name in required if not (root/name).is_file()]
    model=root/required[0];asset_count=0
    if model.is_file():
        tree=ET.parse(model).getroot();compiler=tree.find('compiler')
        meshdir=compiler.get('meshdir','') if compiler is not None else ''
        for mesh in tree.findall('./asset/mesh'):
            name=mesh.get('file')
            if name:
                asset_count+=1
                if not (model.parent/meshdir/name).is_file():missing.append(str((model.parent/meshdir/name).relative_to(root)))
    target=root/'external/innostar-animalroom-sim'
    vendored=(target/'DENGO_UPSTREAM.json').exists() or (target/'DENGO_UPSTREAM.json').is_symlink()
    animal={'available':False,'expected_commit':ANIMAL_COMMIT,
            'storage':'vendored' if vendored else 'git_checkout'}
    try:
        revision=_read_revision(target)
        resources=['assets/environment.xml','assets/scene.json','assets/dogroom/environment.xml',
                   'assets/dogroom/scene.json','sim/animal_motion.py']
        animal.update(actual_commit=revision,available=revision==ANIMAL_COMMIT and all((target/p).is_file() for p in resources))
    except (OSError,ValueError):
        animal['reason']='Pinned scene snapshot is absent or its provenance is invalid'
    animal['restore_command']=(None if vendored else
                              'python3 scripts/restore_release_dependencies.py --fetch-animalroom')
    if vendored:
        animal['restore_note']='Scene sources are included in this repository. Restore changed/missing files from the matching Git revision; this helper never clones over them.'
    sdk=root/'external/tiny1c_sdk/libiruvc.so'
    thermal={'available':sdk.is_file() and sha256(sdk)==SDK_SHA256,
             'optional_for_simulation':True,'expected_sha256':SDK_SHA256,
             'restore_command':'python3 scripts/restore_release_dependencies.py --fetch-tiny1c-sdk',
             'license_note':'Review the applicable vendor SDK license before use or redistribution; downloading does not verify redistribution rights.'}
    return dict(schema_version=1,kind='dengo_release_dependency_check',read_only=True,
                core_files_ready=not missing,missing_core_files=missing,model_mesh_count=asset_count,
                animalroom=animal,tiny1c_sdk=thermal,
                python_environments='Install pinned requirements separately; this checker does not install packages.',
                host_specific='Preserved CAN/encoder/camera calibrations belong to the original robot and require verification on another robot.',
                credentials='Configure credentials separately; no credential file was inspected or copied.')


def _git(args):
    # Deliberately avoid shell expansion and avoid echoing credential-helper
    # output on failures. All invoked commands operate only on this checkout.
    result=subprocess.run(['git',*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=300)
    if result.returncode:
        raise RuntimeError('Git dependency restore failed; check network and repository access')


def fetch_animalroom(root):
    from animalroom_scene import _read_revision
    target=root/'external/innostar-animalroom-sim';_inside(root,target)
    if target.exists() and any(target.iterdir()):
        # _read_revision verifies a vendor manifest and all pinned bytes when
        # present. A valid vendor tree needs no Git/network action; a damaged
        # one fails here and is never replaced with a clone of the same repo.
        if _read_revision(target)!=ANIMAL_COMMIT:
            raise ValueError('Existing animal-room checkout differs from the pin; it was not changed')
        return
    target.parent.mkdir(parents=True,exist_ok=True)
    if (root/'.git').exists() and (root/'.gitmodules').is_file():
        _git(['-C',str(root),'submodule','update','--init','--checkout','--','external/innostar-animalroom-sim'])
        if _read_revision(target)!=ANIMAL_COMMIT:
            raise ValueError('Restored submodule differs from the application pin')
        return
    # A GitHub source archive has no .git metadata. Restore an ordinary pinned
    # clone there; an existing nonempty directory is never overwritten.
    folder=Path(tempfile.mkdtemp(prefix='.animalroom-restore-',dir=target.parent))
    try:
        checkout=folder/'checkout'
        _git(['clone','--no-checkout','--filter=blob:none',ANIMAL_REPO,str(checkout)])
        _git(['-C',str(checkout),'checkout','--detach',ANIMAL_COMMIT])
        if _read_revision(checkout)!=ANIMAL_COMMIT:raise ValueError('Downloaded checkout differs from the application pin')
        if target.exists():target.rmdir()
        checkout.rename(target)
    finally:shutil.rmtree(folder)


def _download_verified(url,target,expected,*,opener=None):
    if target.exists():
        if sha256(target)!=expected:raise ValueError('Existing SDK differs from its pinned hash; it was not changed')
        return
    target.parent.mkdir(parents=True,exist_ok=True)
    opener=opener or urllib.request.urlopen
    fd,name=tempfile.mkstemp(prefix='.sdk-download-',dir=target.parent)
    temporary=Path(name)
    try:
        digest=hashlib.sha256();size=0
        with os.fdopen(fd,'wb') as stream, opener(url,timeout=30) as response:
            for chunk in iter(lambda:response.read(65536),b''):
                size+=len(chunk)
                if size>8*1024*1024:raise ValueError('SDK download exceeds the size limit')
                digest.update(chunk);stream.write(chunk)
        if digest.hexdigest()!=expected:raise ValueError('Downloaded SDK hash does not match the pinned binary')
        os.chmod(temporary,0o644)
        # Do not overwrite a file another process created during the download.
        os.link(temporary,target)
    finally:temporary.unlink(missing_ok=True)


def fetch_tiny1c_sdk(root):
    folder=root/'external/tiny1c_sdk';target=folder/'libiruvc.so';_inside(root,target)
    manifest=json.loads((folder/'SHA256SUMS.json').read_text())
    if (manifest.get('libiruvc.so')!=SDK_SHA256 or (folder/'UPSTREAM_COMMIT').read_text().strip()!=SDK_COMMIT):
        raise ValueError('SDK provenance metadata differs from this release')
    _download_verified(SDK_URL,target,SDK_SHA256)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=ROOT,help='Release checkout directory')
    parser.add_argument('--check',action='store_true',help='Offline/read-only dependency report (the default)')
    parser.add_argument('--fetch-animalroom',action='store_true',help='Verify included scene sources, or explicitly restore a missing legacy pinned submodule/clone; never overwrite existing sources or launch it')
    parser.add_argument('--fetch-tiny1c-sdk',action='store_true',help='Explicitly download the pinned optional SDK binary; review the vendor license separately before use or redistribution')
    args=parser.parse_args(argv);root=args.root.resolve()
    if args.check and (args.fetch_animalroom or args.fetch_tiny1c_sdk):parser.error('--check cannot be combined with fetch flags')
    if not root.is_dir():parser.error('Release checkout directory does not exist')
    try:
        if args.fetch_animalroom:fetch_animalroom(root)
        if args.fetch_tiny1c_sdk:fetch_tiny1c_sdk(root)
        report=check(root);report['read_only']=not(args.fetch_animalroom or args.fetch_tiny1c_sdk)
        print(json.dumps(report,ensure_ascii=False,indent=2))
        return 0 if report['core_files_ready'] and report['animalroom']['available'] else 1
    except (OSError,ValueError,RuntimeError,subprocess.TimeoutExpired) as exc:
        print(json.dumps({'error':str(exc),'robot_interfaces_opened':False},ensure_ascii=False))
        return 1


if __name__=='__main__':raise SystemExit(main())
