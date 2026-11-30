"""Resolve an entity's graph relationships and inspection tasks by stable ID."""
import argparse,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('entity_id');p.add_argument('--scenario',choices=['monkey','dog'],default='monkey');a=p.parse_args()
directory=ROOT/('assets/dogroom' if a.scenario=='dog' else 'assets')
g=json.loads((directory/'scene_graph.json').read_text());s=json.loads((directory/'scene.json').read_text())
node=next((n for n in g['nodes'] if n['id']==a.entity_id),None)
if not node:raise SystemExit('Unknown semantic ID: '+a.entity_id)
edges=[e for e in g['edges'] if a.entity_id in (e['source'],e['target'])]
targets=[t for t in s['inspection_targets'] if a.entity_id in (t['id'],t['room_id'],t['cage_id'],t['compartment_id'])]
print(json.dumps(dict(entity=node,relations=edges,inspection_targets=targets),ensure_ascii=False,indent=2))
