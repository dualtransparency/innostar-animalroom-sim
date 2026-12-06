# Dengo software snapshot — 2026-12-06, before CAN maintenance

Repository: <https://github.com/dualtransparency/innostar-animalroom-sim>

- Tag: `dengo-pre-canfix-2026-12-06`
- Snapshot branch: `stable/dengo-2026-12-06-pre-canfix`
- The same update is published on `main`; use the tag for a fixed checkout.

This snapshot preserves the current robot application before work on the recurring `peak_usb` kernel log flood. It does not fix that fault, replace a driver, deploy controller services or qualify a new physical mission. The previously prepared logging-only driver bundle remains unapplied. Driver sources and maintenance notes in the repository are preparation artifacts, not evidence of installation.

## Included application changes

The existing chassis/joystick, dual-arm/O6 hand, odometry, route execution, laboratory alignment, RGB/depth/thermal/range telemetry, MuJoCo UI and bounded agent harness remain in the project. Original animal-room source and history remain at the repository root; the integrated adapter also retains its hash-verified pinned scene snapshot. There is no recursive submodule dependency.

The latest work adds:

- Welfare programs for dog and monkey interaction, full-length media playback, animated fullscreen music displays and a circular thermal mirror game. Face detection and visual effects are optional; the thermal image is not an animal-emotion classifier.
- Local Mandarin speech using an isolated Piper worker. Announcements cover task starts, walking, doors, room/cage arrival, observation, pause/resume, obstacles, progress and completion. Spoken messages use Dengo when helpful and omit the words “simulation” and “real robot”; the UI and event metadata still identify their execution context.
- Cached fixed messages, concise distance/status updates and limited conversational phrases while walking. This is speech output, not microphone input or a voice-to-motor control interface.
- A persistent Camera preview switch for normal and fullscreen observation cards. Turning it off stops GUI image reads/decoding and clears RGB/depth/thermal previews. Shared capture, telemetry, safety inputs, Welfare consumers and mission evidence acquisition retain their separate behavior.

## Dependencies and restored media

Use the [root README](../README.md) for isolated GUI installation and simulation-only launch. Optional setup commands are:

```bash
cd ~/svtrobo_4ws
bash scripts/setup_engineer_speech.sh
bash scripts/setup_welfare_mirror.sh
```

They install separate dependencies under `~/.local/share/dengo/`, verify pinned models and do not start robot motion. Speech model weights and audio caches are downloaded/generated locally rather than stored in Git. The small YuNet model and its provenance are included. The optional Tiny-1C SDK binary still uses the existing hash-checked dependency restoration flow.

All 23 Welfare stimulus files are deliberately outside Git, including music and JPEGs as well as video. The player code, catalog/program configuration, generated UI art and hashes are included. See [RESTORE_MEDIA.md](../assets/welfare/RESTORE_MEDIA.md). In particular, the locally supplied dog videos retain their publishers' rights and are not uploaded publicly as part of this source snapshot. A fresh clone requires separately restored media before those programs can play.

Credentials, local task memory, runtime state, recordings, calibration exports generated after this snapshot, virtual environments and machine deployment state are not a portable installation. Review robot-specific configuration before using another robot.

## Validation evidence and limits

The latest development checks recorded:

- 164 engineer-speech tests, 14 laboratory/preview tests and five camera-toggle tests passed.
- Existing stream/modality/display checks and an offscreen dashboard check passed during development.
- 64 fixed speech messages were synthesized into local caches.
- Production offline scenarios completed for dog-room navigation (7.1727 m), monkey-room navigation (8.0743 m), a two-cage dog patrol (8.0727 m), and the laboratory template (9.0 m). Tests exercised interruption/resume and temporary pedestrian blockage.
- An audible dog-room simulation completed approximately 7.1727 m with 21 fully played announcements, in approximately 135 seconds of wall-clock time. It constructed no physical execution client.

These distances are simulation/test outputs, not tape-measured robot motion. No robot movement was performed for this snapshot. Physical laboratory execution still requires attended validation of starting pose alignment, actual geometry, stopping/recovery behavior, sensors and coordinated gestures. Full facility mission distance narration on physical hardware is not yet qualified. A successful preview does not establish physical collision or dynamics guarantees.

To inspect the saved UI without creating a physical execution client:

```bash
cd ~/svtrobo_4ws
bash scripts/start_digital_twin.sh --simulation-only --scenario lab --windowed
```

Do not reconnect CAN merely because this source snapshot has been published. USB/CAN isolation testing and any driver change are a separate maintenance task.
