# Repository ownership and robot integration — 2026-12-05

Canonical repository: **https://github.com/dualtransparency/innostar-animalroom-sim**.
The owner is **dualtransparency**. This repository already existed and retains
its original animal-room history. The earlier `On-The-Ways/Dengo` copy was
created under another developer's host login; it is not the canonical project.
This migration does not delete or modify that other account's repository.

## History and layout

The integration is an additive merge of:

- Original animal-room revision `10c19679c8c9ff21efa1e45ae65de66c75efb38b`.
- Reviewed robot snapshot `48c219e2de0f55687fc91185d615def8d4796354`, including
  the camera-refresh, thermal-display and screen-hotplug fixes.

The original `sim/`, `robot/`, `config/`, `assets/`, `tests/` and independent
scene launchers remain. The Dengo `src/`, `URDF/`, `simulation/`, `deploy/`,
robot scripts, telemetry and unified UI are added at the same root to preserve
their existing relative paths. Only the README, ignore rules and attributes
overlapped; they were combined explicitly. The original README is retained in
`docs/animalroom_original_README.md` as a historical guide.

The whole-robot UI consumes a fixed original scene snapshot under
`external/innostar-animalroom-sim`. Its `DENGO_UPSTREAM.json` records the
repository, commit and SHA-256 of each file. It contains no Git checkout or
self-referencing submodule. A normal clone is sufficient, and changing the
parent repository HEAD does not change the adapter's scene revision. Editing
the original root scene files does not silently alter the fixed robot adapter;
a deliberate revalidation and snapshot update is required.

The two software environments stay separate:

| Entry | Environment | Purpose |
| --- | --- | --- |
| `scripts/launch.sh monkey` / `dog` | Original `.venv`, Python 3.12 | Original standalone scene simulation |
| `scripts/start_digital_twin.sh --simulation-only --scenario lab --windowed` | `.venv-whole-robot`, Python 3.10 | Integrated Dengo UI and whole-robot simulation |
| `src/svtrobo_swerve` | Ubuntu robot host, ROS 2 Humble | Existing hardware packages; separate deployment |

## Verify a fresh checkout without operating hardware

Use a new directory, not the running robot workspace:

```bash
git clone https://github.com/dualtransparency/innostar-animalroom-sim.git
cd innostar-animalroom-sim
python3 scripts/restore_release_dependencies.py --check
python3 -m venv .venv-whole-robot
.venv-whole-robot/bin/python -m pip install -r simulation/requirements-whole-robot.txt
bash scripts/start_digital_twin.sh --simulation-only --scenario lab --windowed
```

The optional thermal SDK binary is restored separately with its pinned hash;
its absence does not prevent simulation. Local credentials, captured images,
runtime telemetry, caches, generated artifacts and private agent memory are
not uploaded. Hardware calibration records describe the original robot and
must be checked on any other machine.

This Git migration neither rebuilds nor restarts any controller, sensor, CAN
interface or viewer, and does not issue robot commands. The active host
workspace remains `/home/openarm/svtrobo_4ws`; the publication checkout is
`/home/openarm/innostar-integration-20261205`.

## Validation

172 offline tests passed (162 in the isolated GUI environment, 10 in the system/controller environment). The core file checker found all 110 robot meshes, and all 486 bundled original source files match the provenance manifest. Offline monkey and dog inspection plans both succeeded. A complete isolated export retained the original scene files and did not generate a self-submodule. No native model or physical controller was invoked for these migration tests. See `integrated_validation_20261205.json`.

## Host account correction

The old GitHub CLI login and the persistent `GITHUB_TOKEN` assignment in
`~/.bashrc` were removed. Login shells now discard an inherited old token;
GitHub CLI stores the new device login locally with owner-only permissions.
No credential is committed to this repository.

For an already-running terminal/process that may still hold the old variable,
verify the stored login without the inherited override:

```bash
unset GITHUB_TOKEN GH_TOKEN
gh api user --jq .login
# Expected: dualtransparency
gh api repos/dualtransparency/innostar-animalroom-sim --jq .permissions.push
# Expected: true
```

The publication checkout's Git credential helper also removes these inherited
overrides. New merge commits use dualtransparency's GitHub noreply identity;
original commit authors and history are preserved.
