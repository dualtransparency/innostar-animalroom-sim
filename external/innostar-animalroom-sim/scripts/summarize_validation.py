"""Summarize successful full-run evidence without publishing large histories."""
import argparse
import json
from pathlib import Path
import platform
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mujoco
import numpy as np
from sim.scenarios import ROOT, get_scenario

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs',type=Path,default=ROOT/'artifacts/validation')
    parser.add_argument('--output',type=Path,default=ROOT/'docs/validation-results.json')
    args=parser.parse_args()
    report={'python':platform.python_version(),'mujoco':mujoco.__version__,'platform':platform.platform(),
            'scope':'Fresh portable worktree, current source; not a target real-robot certification', 'full_runs':{}}
    for name in ['monkey','dog']:
        folder=args.runs/(name+'-full')
        result=json.loads((folder/'inspection_results.json').read_text())
        scene=get_scenario(name)
        wanted={t['id'] for t in scene.scene['inspection_targets']}
        visited={r['target_id'] for r in result['records']}
        assert result['status']=='completed' and wanted==visited
        assert len(result['records'])==len(wanted)
        assert not result['failures'] and not result['unexpected_contact_pairs'] and not result['robot_self_contact_pairs']
        assert result['solver_warning_count']==0
        assert all(d['state']=='CLOSED' for d in result['door_final_states'].values())
        trajectory=np.asarray(json.loads((folder/'trajectory.json').read_text())['samples'])
        measured=float(np.linalg.norm(np.diff(trajectory[:,1:3],axis=0),axis=1).sum())
        report['full_runs'][name]={key:result[key] for key in [
            'status','targets_requested','targets_visited','dwell_seconds_per_compartment','simulation_time_s',
            'wall_time_s','localization_rmse_m','unexpected_contact_pairs','robot_self_contact_pairs','solver_warning_count',
            'scene_sha256','model_sha256']}
        report['full_runs'][name].update(distance_from_sampled_truth_trace_m=measured,
            all_doors_closed=True,unique_target_coverage='complete',
            first_compartment=result['records'][0]['compartment_id'])
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':
    main()
