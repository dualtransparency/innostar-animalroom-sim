# Dengo · Innostar Animal Care

Robot control, multimodal observation, MuJoCo simulation and task planning for a dual-arm mobile robot. The application keeps the existing Dengo desktop UI for both animal-room simulation and measured robot state.

This is the **2026-12-06 pre-CAN-fix software snapshot**. It saves the latest Welfare interaction, engineer speech and camera-preview controls before USB-CAN maintenance. Existing robot functions have accumulated on-host testing; the new laboratory execution strategy has passed offline and simulation validation. Its new physical mission workflow still requires attended testing and deployment of the corresponding controller updates. A successful simulation is not a claim of verified physical dynamics or absolute localization. The recurring `peak_usb` kernel log storm is **not fixed by this snapshot**; the previously prepared logging-only driver bundle has not been applied.

Repository: <https://github.com/dualtransparency/innostar-animalroom-sim> · snapshot branch: `stable/dengo-2026-12-06-pre-canfix` · tag: `dengo-pre-canfix-2026-12-06`.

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
- Welfare media programs with fullscreen video/audio, animated dog/monkey music displays, and a circular thermal-grayscale mirror game with optional lightweight face effects.
- Local Mandarin engineer speech for task steps, progress, observation, obstacles and completion, with cached fixed messages and concise Dengo wording.
- A persistent **Camera preview** switch that pauses GUI image decoding and display for RGB, depth and thermal cards. It does not turn off shared capture, safety inputs or Welfare camera consumers.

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
git clone --branch stable/dengo-2026-12-06-pre-canfix \
  https://github.com/dualtransparency/innostar-animalroom-sim.git ~/svtrobo_4ws
cd ~/svtrobo_4ws
python3 scripts/restore_release_dependencies.py --check
```

The repository is public at https://github.com/dualtransparency/innostar-animalroom-sim. Anyone can read or clone it; the owner and authorized collaborators can push changes. The animal-room source is included at `external/innostar-animalroom-sim` with a verified provenance manifest, pinned to `dualtransparency/innostar-animalroom-sim` commit `10c19679c8c9ff21efa1e45ae65de66c75efb38b`. Do not update it to a moving branch without reviewing adapter compatibility.

The exploded whole-robot models are versioned as ordinary files. The model/source resource set is roughly a few hundred megabytes; no individual release file needs Git LFS. Duplicate CAD archives, generated models, recordings, caches and local virtual environments are excluded. Welfare stimulus videos, music and still images are supplied separately: restore the 23 files listed in [the media manifest](assets/welfare/MEDIA_MANIFEST.json) using [the restoration guide](assets/welfare/RESTORE_MEDIA.md). A fresh clone includes the player, programs and UI artwork, but cannot play those media until restored.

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

Optional local speech and mirror detection use their own environments under `~/.local/share/dengo/`; these commands do not play audio, open a camera or access robot devices:

```bash
bash scripts/setup_engineer_speech.sh
bash scripts/setup_welfare_mirror.sh
```

Speech setup downloads the pinned voice model, verifies its hash and prepares fixed-message audio caches. Mirror setup verifies the included small YuNet model and installs its isolated CPU dependencies. The GUI requirements include Qt Multimedia (`PySide6-Addons`) for the Welfare player; reinstall the pinned requirements when updating an older GUI environment.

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

The saved laboratory preview completed, including simulated pedestrian pause/resume. The loaded MuJoCo model previously passed a 189-pose static geometry screening with no collision candidates. This update adds 164 passing engineer-speech checks, 14 laboratory/preview checks and five camera-toggle checks. Four offline mission scenarios and an audible dog-room run exercised the production simulation workflow. No robot movement was performed for this snapshot. See the release notes for validation limits and separately restored dependencies.

Run the main offline checks without a second native MuJoCo model:

```bash
cd ~/svtrobo_4ws
QT_QPA_PLATFORM=offscreen OPENBLAS_NUM_THREADS=1 \
  .venv-whole-robot/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p 'test_facility_execution*.py'
/usr/bin/python3 -m unittest discover \
  -s src/svtrobo_swerve/test -p 'test_motion_environment.py'
```

- [Current snapshot notes and validation scope](docs/stable_release_20261206.md)
- [Previous integrated snapshot notes](docs/stable_release_20261205.md)
- [Welfare player and programs](docs/welfare_media_player.md)
- [Thermal mirror game](docs/welfare_mirror_game.md)
- [Engineer voice setup](docs/engineer_voice.md) and [language rules](docs/engineer_voice_language.md)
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
