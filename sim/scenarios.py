"""Stable, repository-relative scenario resource entry points."""
from dataclasses import dataclass
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[1]

@dataclass(frozen=True)
class Scenario:
    name: str
    directory: Path
    model: Path
    robot_spec: Path

    @property
    def environment(self):
        return self.directory / 'environment.xml'

    @property
    def scene(self):
        return json.loads((self.directory / 'scene.json').read_text())

    @property
    def graph(self):
        return json.loads((self.directory / 'scene_graph.json').read_text())

def get_scenario(name):
    if name == 'monkey':
        return Scenario(name, ROOT/'assets', ROOT/'assets/animalroom.xml', ROOT/'robot/robot_spec.json')
    if name == 'dog':
        return Scenario(name, ROOT/'assets/dogroom', ROOT/'assets/dogroom/dogroom.xml', ROOT/'assets/dogroom/robot_spec.json')
    raise ValueError(f'Unknown scenario {name!r}; choose monkey or dog')
