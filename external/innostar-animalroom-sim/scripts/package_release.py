"""Package allowlisted current native/source assets; never include backup history.

Usage: python scripts/package_release.py --source-root /path/to/original/project
No source files are changed. Existing named archives in --output are refused.
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]

def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--output',type=Path,default=ROOT/'release-assets')
    args = parser.parse_args()
    source=args.source_root.resolve(strict=True)
    args.output.mkdir(parents=True,exist_ok=True)
    groups = {
        'blender-current.zip': {
            'assets/animalroom_v4.blend':'blender/monkey.blend',
            'assets/dogroom/dogroom_v1.blend':'blender/dog.blend',
        },
        'source-inputs.zip': {
            rel:rel for rel in json.loads((ROOT/'config/source_provenance.json').read_text())
        },
        'gimbal-concept-current.zip': {
            'artifacts/gimbal_zed2i_v2/01_assembly_photoreal.png':'gimbal-concept/assembly.png',
            'artifacts/gimbal_zed2i_v2/02_drive_bearing_cutaway.png':'gimbal-concept/cutaway.png',
        },
    }
    manifest={'scope':'Current native designs and original inputs only; no old models or recordings','files':{}}
    for archive,mapping in groups.items():
        target=args.output/archive
        if target.exists():
            raise FileExistsError(f'Refusing to overwrite {target}')
        with zipfile.ZipFile(target,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as bundle:
            if archive=='gimbal-concept-current.zip':
                bundle.write(ROOT/'docs/GIMBAL_CONCEPT.md','gimbal-concept/README.md')
            for rel,member in mapping.items():
                path=source/rel
                bundle.write(path,member)
                manifest['files'][member]={'sha256':digest(path),'bytes':path.stat().st_size,'archive':archive}
        print(f'{archive}: {target.stat().st_size/1024**2:.1f} MiB')
    (args.output/'asset-manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    lines=[f'{digest(args.output/name)}  {name}' for name in [*groups,'asset-manifest.json']]
    (args.output/'SHA256SUMS.txt').write_text('\n'.join(lines)+'\n')

if __name__=='__main__':
    main()
