"""Copy only distributable files to a fresh directory, install and validate.

The test directory is retained and printed for diagnosis; no original files or
environments are changed. Needs network access to install pinned dependencies.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rebuild',action='store_true')
    args=parser.parse_args()
    target=Path(tempfile.mkdtemp(prefix='innostar-portable-'))/'project'
    shutil.copytree(ROOT,target,ignore=shutil.ignore_patterns('.git','.venv','__pycache__','artifacts','release-assets','*.pyc','*.log','MUJOCO_LOG.TXT'))
    print(f'Relocated to: {target}',flush=True)
    env=dict(os.environ)
    for key in ['PYTHONPATH','PYTHONHOME','VIRTUAL_ENV']:
        env.pop(key,None)
    env['MUJOCO_GL']=env.get('MUJOCO_GL','egl')
    python=target/'.venv/bin/python'
    def run(command):
        print('RUN:', ' '.join(map(str,command)),flush=True)
        subprocess.run(list(map(str,command)),cwd=target,env=env,check=True)
    run([sys._base_executable,'-m','venv',target/'.venv'])
    run([python,'-m','pip','--isolated','install','-r','requirements-build.txt' if args.rebuild else 'requirements.txt','-c','constraints.txt'])
    run([python,'-m','pip','check'])
    run([python,'-m','sim.doctor','--render'])
    run([python,'-m','unittest','discover','-s','tests','-v'])
    for module,name in [('sim.run_inspection','monkey'),('sim.run_dog_inspection','dog')]:
        run([python,'-m',module,'--headless','--max-targets','2','--capture-evidence','--output',f'artifacts/smoke-{name}'])
        run([python,'examples/compose_robot.py','--scenario',name])
    if args.rebuild:
        for script in ['robot/build_robot.py','scripts/build_scene.py','scripts/build_dog_scene.py','scripts/export_environments.py']:
            run([python,script])
        run([python,'-m','sim.doctor','--render'])
        run([python,'-m','unittest','discover','-s','tests','-v'])
    report={'status':'passed','relocated_directory':str(target),'rebuild':args.rebuild,'python':sys.version.split()[0]}
    (ROOT/'artifacts').mkdir(exist_ok=True)
    (ROOT/'artifacts/relocation-validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)

if __name__=='__main__':
    main()
