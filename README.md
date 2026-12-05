# Dengo · Innostar Animal Care

Robot control, multimodal observation, MuJoCo simulation and task planning for a dual-arm mobile robot. The application keeps the existing Dengo desktop UI for both animal-room simulation and measured robot state.

This is the **2026-12-05 stable software snapshot**. Existing robot functions have accumulated on-host testing; the new laboratory execution strategy has passed offline and simulation validation. Its new physical mission workflow still requires attended testing and deployment of the corresponding controller updates. A successful simulation is not a claim of verified physical dynamics or absolute localization.

Repository: <https://github.com/dualtransparency/innostar-animalroom-sim> · stable branch: `stable/dengo-integrated-2026-12-05` · tag: `dengo-integrated-2026-12-05`.

## Original simulation and integrated robot

This repository preserves the original animal-room commit and files (`sim/`, `assets/`, `robot/`, `config/`, `tests/`) and adds the robot project without replacing their history. The integrated UI is the existing Dengo desktop. The independent original simulation remains available via `bash scripts/launch.sh monkey` or `dog`, using its own Python 3.12 environment. See [the original scene guide](docs/animalroom_original_README.md) and [the migration record](docs/repository_integration_20261205.md).

## Included capabilities

- Four-wheel steering chassis control, F710 joystick control, saved routes and odometry feedback.
- Dual-arm and O6 hand control, qualified gesture primitives and coordinated navigation tasks; lift interfaces and calibration records.
- ZED RGB, CPU stereo depth, relative IMU data, Tiny-1C thermal images/temperature and four-direction distance telemetry, with explicit freshness and provenance.
- A whole-robot MuJoCo model, integrated sensor cards, route map, fullscreen observation display and task controls.
- Dog and monkey animal-room scenes from a pinned upstream repository, route planning, inspection workflows, simulation obstacles and saved missions.
- A configurable laboratory environment, manual map-to-odometry starting alignment, shared simulation/execution task steps, bounded local recovery and measured completion tracking.
- A local-first PydanticAI harness using OpenRouter for selected semantic planning requests, structured context, bounded tools and scoped memory. Cloud models do not issue direct motor commands.

Some ROS package, service and telemetry identifiers retain `svtrobo` for compatibility with the installed robot stack. The application is branded Dengo / Innostar Animal Care.

## Target platform

- Linux robot host, Ubuntu 22.04 or compatible; ROS 2 Humble.
- Python 3.10 and separate virtual environments for the GUI and agent.
- A working desktop/OpenGL environment for the MuJoCo GUI.
- The optional bundled-SDK thermal backend targets Linux x86-64.

Do not install the GUI or agent dependencies into the ROS system Python. Do not build this project in a Windows/Cursor workspace. Robot-specific CAN topology, encoder zeroes, sensor addresses, camera calibration and lift limits must be reviewed before using this snapshot on another robot.

## Clone the saved version

Use a new directory. Do not clone over, reset or replace a workspace that currently controls a robot. The following conventional destination assumes `~/svtrobo_4ws` does not already exist:

```bash
git clone --branch stable/dengo-integrated-2026-12-05 \
  https://github.com/dualtransparency/innostar-animalroom-sim.git ~/svtrobo_4ws
cd ~/svtrobo_4ws
python3 scripts/restore_release_dependencies.py --check
```

The repository is public at https://github.com/dualtransparency/innostar-animalroom-sim. Anyone can read or clone it; the owner and authorized collaborators can push changes. The animal-room source is included at `external/innostar-animalroom-sim` with a verified provenance manifest, pinned to `dualtransparency/innostar-animalroom-sim` commit `10c19679c8c9ff21efa1e45ae65de66c75efb38b`. Do not update it to a moving branch without reviewing adapter compatibility.

The exploded whole-robot models are versioned as ordinary files. The model/source resource set is roughly a few hundred megabytes; no individual release file needs Git LFS. Duplicate CAD archives, generated models, recordings, caches and local virtual environments are excluded.

## Prepare the isolated GUI

With ROS and the host's desktop/OpenGL dependencies already installed:

```bash
cd ~/svtrobo_4ws
python3 -m venv .venv-whole-robot
.venv-whole-robot/bin/python -m pip install \
  -r simulation/requirements-whole-robot.txt
```

For optional agent planning, install the separately pinned environment:

```bash
bash scripts/setup_facility_agent.sh
bash scripts/setup_facility_agent.sh --check
```

The default cloud credential file is `~/.config/dengo/openrouter.env`. Create it locally, keep it readable only by its owner (`0600`), and configure `OPENROUTER_API_KEY` there. Credentials and local agent memory are not part of this repository. See [the agent harness guide](docs/facility_agent_harness.md) for policy and model configuration.

## Open simulation only

Close any existing MuJoCo window first; loading two large models simultaneously can exhaust the robot host's memory.

```bash
cd ~/svtrobo_4ws
bash scripts/start_digital_twin.sh \
  --simulation-only --scenario lab --windowed
```

This command opens the UI without constructing a physical execution client. It does not restart robot services or run a motion plan. The `dog` and `monkey` scenarios use the bundled, hash-verified animal-room snapshot; no recursive submodule clone is needed.

In Plan, use **Execution environment & starting alignment** to inspect the laboratory dimensions, shelf side and doorway reference. Build a workflow, rehearse its strategy, then use **Preview** or **Run simulation**. The default lab workflow visits upper/lower shelf checkpoints at two positions and returns, covering approximately 9 m in 27 operations within the configured 3 × 8 m template.

The template dimensions are assumptions until measured. A physical starting alignment uses the robot base centre and body forward direction, not an individual wheel angle. It establishes a rigid initial correspondence; wheel odometry can still drift. **Real animal room** remains preparation-only in this snapshot.

## Build packages on the Linux robot host

Building does not deploy systemd units or start a controller. Review the deployment and calibration documentation before any attended physical test.

```bash
cd ~/svtrobo_4ws
source /opt/ros/humble/setup.bash
colcon build --packages-select svtrobo_swerve
source install/setup.bash

# Software review: open only the isolated simulation interface.
bash scripts/start_digital_twin.sh \
  --simulation-only --scenario lab --windowed
```

The Tiny-1C helper is optional. The release retains its source, headers and provenance but omits the local vendor SDK binary. To retrieve the exact pinned Linux SDK dependency after reviewing its provenance and applicable terms:

```bash
cd ~/svtrobo_4ws
python3 scripts/restore_release_dependencies.py --fetch-tiny1c-sdk
python3 scripts/restore_release_dependencies.py --check
```

The restore script verifies the pinned file hash. This does not establish an independent vendor-binary redistribution license. If the SDK or libusb development dependency is unavailable, CMake skips the optional thermal capture target without blocking the chassis build.

The exported legacy LinkerHand `setting.yaml` has an empty `PASSWORD` field. It does not contain the host's sudo password. The legacy SDK's CAN setup is separate from the current host's CAN naming and startup configuration; do not use it to automatically reconfigure the running robot.

## Validation and documentation

The saved laboratory preview completed, including simulated pedestrian pause/resume. The loaded MuJoCo model passed a 189-pose static geometry screening with no collision candidates. New task runner, adapter, UI and related regression tests passed using fake physical feedback. No physical movement or control-service reload was performed for that laboratory software update.

Run the main offline checks without a second native MuJoCo model:

```bash
cd ~/svtrobo_4ws
QT_QPA_PLATFORM=offscreen OPENBLAS_NUM_THREADS=1 \
  .venv-whole-robot/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p 'test_facility_execution*.py'
/usr/bin/python3 -m unittest discover \
  -s src/svtrobo_swerve/test -p 'test_motion_environment.py'
```

- [Stable snapshot notes](docs/stable_release_20261205.md)
- [Laboratory execution and starting alignment SOP](docs/laboratory_execution_sop.md)
- [Digital twin quickstart](docs/digital_twin_quickstart.txt)
- [Agent harness architecture](docs/facility_agent_harness.md)
- [CAN interface mapping](docs/can_interface_mapping.md)
- [Chassis startup](docs/base_autostart.md)
- [Peripheral telemetry](docs/peripheral_telemetry.md)
- [Tiny-1C integration](docs/tiny1c_integration.md)
- [Laboratory development handoff](docs/resume_20261205_laboratory.txt)
- [Original supplier chassis README](docs/vendor_chassis_README.md)

Third-party notices, font licenses, SDK provenance and model-source records remain with their corresponding assets. Raw logs, local recordings, API credentials, machine-generated deployment files and inactive driver build products are not published as source.
