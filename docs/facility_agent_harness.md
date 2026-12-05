# Facility agent harness — Dengo / Innostar Animal Care

Implemented on the Ubuntu robot host, 2026-12-05. The existing MuJoCo/Qt UI,
local route planner, simulations, telemetry display and robot control programs
remain separate. This addition produces **simulation proposals**; it does not
open CAN, publish ROS commands, enable actuators or execute physical motion.

## Why this harness

Before this change, Facility's apparent agent roles were deterministic local
planning/rule logic. Separate legacy workflows could invoke Codex CLI, but that
was not a cloud reasoning integration for animal-room missions.

This integration uses **PydanticAI Slim 2.54.0**, isolated in `.venv-agent`.
It supplies typed decisions, explicit function tools, multimodal messages and
bounded usage without introducing a second UI or a code-executing agent.
Version 2.54.0 supports this host's Python 3.10; newer releases require Python
3.11. Exact installed dependencies are recorded in
`simulation/requirements-agent-lock.txt`.

LangGraph's larger graph orchestration is unnecessary for this short decision
loop. A general code agent would introduce tools this application does not need.
Local mission and perception code remains responsible for geometry and state.

References:

- PydanticAI OpenRouter integration: https://pydantic.dev/docs/ai/models/openrouter/
- Usage controls: https://pydantic.dev/docs/ai/api/pydantic-ai/usage/
- Provider selection: https://openrouter.ai/docs/guides/routing/provider-selection

## Model selection

Configuration: `simulation/config/facility_agent.json`.

| Role | Model | Policy |
| --- | --- | --- |
| Normal semantic goal | `qwen/qwen3.5-9b` | Default; reasoning disabled for short tool decisions |
| Exhausted local recovery / failed local route | `qwen/qwen3.8-27b` | Direct stronger review using the same bounded budget |
| Small-model comparison | `mistralai/ministral-3b-2512` | Available explicitly; not the default |

Extended reasoning is disabled for both Qwen tiers to keep these structured
tool decisions within the latency/token envelope; the stronger tier uses larger
model capacity. Ministral does not receive an unsupported reasoning parameter.

Observed full-harness probes on this host (small sample, not a latency guarantee):

| Probe | Result |
| --- | --- |
| Qwen 9B, Chinese single-target goal | Correct target + local route evaluation, 5.705 s |
| Qwen 9B, ordered two-target goal | Correct right → left sequence, 2.712 s |
| Qwen 27B, ordered two-target goal | Correct sequence, 6.656 s |
| Ministral 3B, complete tool loop | Token-budget exhaustion / provider timeout; not selected |
| Exact local target via real GUI worker | 1.367 s, zero API calls, GUI continued refreshing |

The earlier one-shot 3B probe was faster (about 1.6 s) but did not predict full
tool-loop reliability. Initial SDK proxy/provider-parameter failures were fixed
before the successful Qwen probes. Failure artifacts remain in the log folder
for traceability. Subsequent failed requests report their actual attempt count.

Qwen 3.5 9B has dense feed-forward layers and a hybrid of linear GatedDeltaNet
and periodic full attention. It is not a purely linear model. API speed depends
on serving, routing and prompt length as well as parameter count. The current
default was exercised on this project's Chinese goals and actual route tools.

Only these explicit model IDs are accepted. There is no automatic router that
could select Claude, GPT or Gemini. `require_parameters=true` and latency-based
provider routing are enabled. Unsupported provider parameters are omitted;
local semantic tools execute sequentially in the harness.

- https://openrouter.ai/qwen/qwen3.5-9b
- https://huggingface.co/Qwen/Qwen3.5-9B/blob/main/config.json
- https://openrouter.ai/qwen/qwen3.8-27b
- https://openrouter.ai/mistralai/ministral-3b-2512

## Local-first decision policy

1. Parse exact known target IDs, selected targets, or a supported room/tier/count
   command. Compile these locally with **zero API requests**.
2. Otherwise check a recent matching semantic decision in local memory. Always
   recompile its route for the current context before reuse.
3. Escalate an unresolved semantic goal, a failed local plan, or a blocked
   mission after the existing local recovery has exhausted its attempts.
4. Choose the normal or stronger model from that explicit reason, not a model's
   self-reported confidence. A valid clarification/hold is shown to the user;
   it does not trigger an endless chain of larger models.
5. The model selects known targets/order and calls useful local tools. A proposed
   queue must have been evaluated in exactly that order. The existing local
   planner creates all waypoints, door actions, timing and simulation gestures.
6. Present the proposal in the UI. Explicit **Load proposal for preview** locally
   validates it again. Existing **Preview / Run simulation** controls start it.

Ordinary simulation ticks, rendering and normal local replanning make no cloud
calls. Opening the app makes no cloud call. Automatic blocked-task assistance
is armed only after an explicit agent goal in that UI session, and requests a
proposal; it never applies one or resumes a run by itself.

Changing scenes disarms assistance. Changed run identity, state, targets,
obstacles, doors, plan or starting pose invalidate an outstanding result. A
blocked recovery cannot silently discard unfinished targets. Ambiguous intent,
unsupported camera views or failed geometric checks remain explicit limitations.

## Data representation and tools

The model receives compact JSON rather than per-frame raw telemetry:

- Scenario, map frame, scene hash, current simulated XY/yaw and mission stage.
- Room bounds, door connectivity/state, dynamic obstacle shapes.
- Nearby candidate IDs, room/side/tier, approach point and proxy camera
  visibility. A tool can retrieve candidates in a particular room.
- Remaining target queue, local failure reason and recovery counters.
- Fresh measured range channels in **robot-body frame**, relative IMU heading
  only when bias-ready, angular velocity, local odometry, depth availability /
  matching fraction, thermal min/max/center and calibration flags.
- Missing, stale, uncalibrated and unregistered data labels are preserved.

Physical telemetry is explicitly **not registered to the simulated facility**.
It cannot be used as an invented obstacle position in that map. Temperature
summary is not an animal-health diagnosis. Depth is a stereo estimate, not a
verified obstacle map.

Only a goal explicitly asking about an image/visual scene attaches a cached,
recent simulation JPEG. The UI sends at most one image, at most 640 pixels per
side / 60 KiB, captured within three seconds. The underlying SDK accepts up to
180 KiB, while the UI worker's total JSON envelope is capped at 128 KiB. There
is no continuous video upload or cloud capture of the physical cameras. Image
content hashes participate in cache identity; image bytes are not stored in
task memory.

| Tool | Local operation |
| --- | --- |
| `list_targets(room_id)` | Known target catalog, bounded and source-labelled |
| `evaluate_targets(target_ids)` | Local inflated-map planner; distance, duration, feasibility |
| `inspect_scene(question)` | Compact semantic geometry, capabilities and sensor evidence |
| `recall_tasks(query)` | Relevant past plans and observed simulation outcomes |

No shell, arbitrary file, URL fetch, Python execution, CAN or robot-motion tool
is exposed. Model-generated waypoints or motor positions are never trusted.
The local geometry remains the existing kinematic/static proxy, not a new
physical collision or dynamics certification.

## Memory and task management

Local SQLite: `~/.local/share/dengo/agent/memory.sqlite3` (0600; directory 0700).
Up to 1,000 bounded episodes; no key, raw image or sensor stream is saved.
Each episode retains scenario/scene hash, intent, context fingerprint, model
decision, reason, metrics and outcome. Cloud/local/memory source is retained;
all these execution outcomes have simulation provenance.

States distinguish planned, previewed, simulated, simulation_completed, failed
and cancelled. The UI associates outcomes with the loaded task ID, plan hash,
scenario and actual run ID. Merely creating/loading a plan cannot count as
execution. History writes run in a small local-only asynchronous worker.

Recent decision reuse lasts at most 120 seconds and requires the same context.
Changed images/geometry/mission/pose invalidate it. Failed/cancelled outcomes
are not replayed as a successful plan. Semantic memory informs a model; it is
never proof that a location remains traversable.

If the database is unavailable, exact local goals still work. Cloud assistance
waits for persistent budget state rather than bypassing the rate limit. Recovery
of a patrol with more than eight remaining targets requests an explicit smaller
queue; it never truncates the unfinished mission silently.

## Bounded work and responsiveness

- One UI cloud job at a time, isolated process and independent Qt worker.
- Cloud deliberation: 20-second deadline; at most 3 HTTP attempts, 4 tool
  attempts, 12,000 reported input tokens and 1,800 output tokens total.
- At most one availability/output-validation fallback, sharing those limits.
- Local tool timeout: 3 seconds. Worker process: 35-second outer deadline,
  bounded output, cancellable process group owned by this request only.
- Persistent cooldown: 30 seconds for an identical unresolved request;
  at most **12 escalations/hour**, each with up to 3 HTTP attempts (36/hour
  maximum at that layer). Local planning and cache hits do not consume that quota.
- SDK automatic retries are disabled. GUI rendering does not wait for cloud
  inference. A synchronous tool thread cannot itself be forcibly killed; the
  outer worker process deadline bounds that case.

Limits protect latency/cost and avoid unbounded loops; they do not alter the
robot's existing motor/control limits. A failed model request does not stop or
reconfigure the physical robot.

## Credentials and installation

The authorized OpenRouter key is in `~/.config/dengo/openrouter.env`, mode 0600,
outside the repository. The worker reads it directly; no key is passed in
command-line arguments, UI JSON, model prompts or committed files. The credential
file must be user-owned, regular and not a symlink. An explicit environment
variable is also supported for standalone SDK use.

```bash
cd ~/svtrobo_4ws
bash scripts/setup_facility_agent.sh --check
# On another Ubuntu host / after copying this project:
bash scripts/setup_facility_agent.sh
```

Provision the other host's own authorized credential through a local editor and
set the file mode to 0600. The setup script only changes `.venv-agent`; it does
not install into ROS or `.venv-whole-robot`, change services or start a robot.

The desktop's HTTPS proxy is selected for the fixed OpenRouter endpoint. The
client respects NO_PROXY, does not mutate global proxy variables, and avoids
letting an unrelated legacy ALL_PROXY `socks://` entry break SDK construction.

## UI workflow and examples

Open the existing animal-room workspace, **Plan → Agent Task Planning** at the
bottom of the scrollable Plan panel, below the existing mission controls.

1. Enter a goal, optionally leave **Assist complex decisions** enabled.
2. Click **Plan with agent**. Read LOCAL / CLOUD / MEMORY, reason and metrics.
3. Click **Load proposal for preview** after a valid result.
4. Use the existing Preview / Run simulation controls.

Zero-cloud examples:

```text
inspect OBS-1308-L-U-1
inspect selected
巡检1308房间上层2个笼位
```

Semantic examples:

```text
先检查1308房间左边第一个上层笼位，确认路线可以通行后给我方案。
请先去1308右侧第一个上层，再去左侧第一个上层；保持这个顺序，先评估路线。
结合当前画面和房间信息，帮我选择一个可见的上层笼位进行巡检。
```

The initial scope is grounded animal-room inspection and patrol target selection,
ordering and recovery proposals. It is not arbitrary whole-body action synthesis,
animal recognition/tracking, physical scene registration, or autonomous real-world
navigation. Existing locally configured arm/hand cues remain in compiled missions.

## Verification and source map

```bash
cd ~/svtrobo_4ws
OPENBLAS_NUM_THREADS=1 .venv-agent/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p test_facility_agent_core.py -v
.venv-agent/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p test_facility_agent_memory.py -v
.venv-agent/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p test_facility_agent_worker.py -v
# UI test requires Qt in the existing GUI environment:
QT_QPA_PLATFORM=offscreen .venv-whole-robot/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p test_facility_agent_ui.py -v
.venv-agent/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p test_cloud_harness.py -v
```

Run the core/memory tests individually in the agent environment if Qt is not
installed there; Qt intentionally remains in the GUI environment.

- `facility_agent_core.py`: local-first gate, representations, target validation.
- `facility_agent_cloud.py`: PydanticAI tools, schema, OpenRouter and limits.
- `facility_agent_memory.py`: persistent task/decision/outcome storage.
- `facility_agent_worker.py`: bounded JSON process protocol.
- `animalroom_agent_ui.py`: asynchronous UI, explicit load, lifecycle records.
- `animalroom_workspace.py`: small integration hooks in existing UI/run lifecycle.
- `log/agent_harness_20261205/`: API benchmark and native UI check artifacts.

Native MuJoCo checks must run serially because each model instance uses substantial
memory. They use a simulation-only context with physical client construction
explicitly forbidden. Do not run multiple native viewers/tests simultaneously.
