"""Content-checked binary cache for the self-contained Studio display XML.

Unsupported include/asset-directory layouts use the original MuJoCo loader.
The XML, meshes, joint definitions and hardware mapping are never modified.
"""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def model_key(path, version):
    path = Path(path).resolve(strict=True)
    raw = path.read_bytes()
    root = ET.fromstring(raw)
    compiler = root.find('compiler')
    if root.find('.//include') is not None or (compiler is not None and any(
            compiler.get(k) for k in ('assetdir', 'meshdir', 'texturedir'))):
        return None, None
    from animalroom_scene import _file_sha256
    assets = {}
    for node in root.iter():
        if node.get('file'):
            asset = Path(node.get('file'))
            if not asset.is_absolute():
                asset = path.parent/asset
            asset = asset.resolve(strict=True)
            assets[str(asset)] = _file_sha256(asset)
    manifest = {'kind': 'studio-model', 'version': 1, 'mujoco': version,
                'xml_path': str(path), 'xml_sha256': hashlib.sha256(raw).hexdigest(),
                'assets': assets}
    key = hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()
    return key, manifest


def load_model(path, mj, cache_dir=None):
    from animalroom_scene import _load_cached_model, _save_cached_model, release_display_memory
    directory = Path(cache_dir or Path.home()/'.cache/dengo/studio-models')
    key, manifest = model_key(path, mj.__version__)
    if key:
        model = _load_cached_model(directory, key)
        if model is not None:
            return model, {'cache_hit': True, 'key': key}
    model = mj.MjModel.from_xml_path(str(path))
    release_display_memory()
    info = {'cache_hit': False, 'key': key}
    if key:
        saved = False
        try:
            _save_cached_model(directory, key, model, manifest)
            saved = True
        except OSError as exc:
            info['cache_write_error'] = str(exc)
        if saved:
            # The XML loader retains source-mesh workspaces with its model.
            # A fresh verified binary keeps the identical compiled arrays
            # without that multi-GB compiler residency.
            del model
            release_display_memory()
            model = _load_cached_model(directory, key)
            info['cold_binary_reload'] = model is not None
            if model is None:
                model = mj.MjModel.from_xml_path(str(path))
                info['cache_write_error'] = 'Cache changed before binary reload; using source model'
        release_display_memory()
    return model, info
