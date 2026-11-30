"""Independent dog scenario entrypoint; shared controls and 10-second dwell."""
from pathlib import Path
import sys
from .run_inspection import main
from .mission_options import RestartRequest

ROOT=Path(__file__).resolve().parents[1]

def run():
    asset=ROOT/'assets/dogroom'
    argv=['--scene',str(asset/'scene.json'),'--model',str(asset/'dogroom.xml'),
          '--graph',str(asset/'scene_graph.json'),'--robot-spec',str(asset/'robot_spec.json'),
          '--output',str(ROOT/'artifacts/dogroom/inspection'),*sys.argv[1:]]
    override=None
    while True:
        result=main(argv,mission_override=override)
        if isinstance(result,RestartRequest):override=result.options;continue
        if result or '--loop' not in argv:return result

if __name__=='__main__':raise SystemExit(run())
