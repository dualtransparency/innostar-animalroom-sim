# Camera refresh and display orientation — 2026-12-05

## Findings

The sources were healthy during the initial 15-second read-only audit: ZED RGB
14.96 Hz, Tiny-1C image publication 8.35 Hz (25 Hz capture), CPU stereo depth
5.01 Hz. There were no source outages or immediate JPEG checksum failures.

The Facility UI started a new reader thread at most twice per second. Image
files use two alternating slots: metadata references delayed by 250 ms no
longer matched RGB/thermal bytes; after 500 ms depth references also failed.
The GUI discarded failed frames and waited for its next render-driven read.

## Changes

- One read-only worker polls existing telemetry files at 20 Hz and decodes
  images immediately. It has one latest-result mailbox, no frame/event queue.
- The UI consumes measurements on a separate 50 ms timer. Native 3D rendering
  remains on the GUI thread. The worker does not renew any physical control
  lease or open devices, buses, ROS publishers, or execution clients.
- A failed image hash/decode triggers one bounded fresh-metadata retry.
  Matching hashes reuse decoded images. Depth and rectified RGB remain paired.
- Original source timestamps, temperature records and freshness limits remain
  intact. A stalled reader invalidates the mailbox after 250 ms; it does not
  make cached measurements appear current. A failed source cannot remove a
  healthy independent RGB/thermal stream.
- Thermal display QImages rotate 90 degrees clockwise once, before caching.
  Raw JPEGs, temperature matrices, calibration and source hashes are unchanged.
  Pixel-coordinate temperature tools must account for the display transform;
  the current minimum/maximum/center statistics do not change.
- Screen recovery now permits a cloned ToDesk virtual output while rotating
  only the identified DP-1 physical panel and matching physical touchscreen.
  A user-session watcher checks every 2 seconds and writes only on mismatch.
  The installed login autostart uses this watcher.

## Validation and limits

The post-change 15-second latest-worker test measured RGB 14.37 Hz, thermal
8.05 Hz and depth 4.92 Hz. There were no hash/stamp/pair mismatches; thermal
output was 192 × 256 after rotating the 256 × 192 source. Reader/decode p95
was 22.65 ms and worker shutdown was under 1 ms. These are reader-consumer
measurements, **not measured on-screen repaint rates**.

Offline tests cover overwriting slots, bounded retry, failed source isolation,
paired depth, source timestamp preservation, temperature consistency, thermal
rotation, stalled worker invalidation/recovery, cached image ownership and
display/touch hotplug recovery. The physical control heartbeat stays on the
existing GUI event loop; execution cancellation precedes image-worker join.

After the host rebooted during follow-up, both cameras were absent from USB
enumeration. The UI was reopened in simulation-only mode, but live on-screen
camera verification awaits their reconnection. This is separate from the
earlier low-refresh consumer issue. No USB/CAN resets or actuator operations
were performed. DP-1 and touch rotation persisted after the reboot.

## Run on the Ubuntu host

These Python/display changes require no ROS compilation. Do not launch a
second native MuJoCo model; the launcher below shares the normal viewer lock.

```bash
cd ~/svtrobo_4ws
# Display only, no physical motion client:
bash scripts/start_digital_twin.sh --simulation-only --scenario lab --windowed

# Optional immediate physical-screen/touch correction inside the desktop:
bash scripts/set_touchscreen_orientation.sh inverted

# Offline tests; no devices or native robot model:
.venv-whole-robot/bin/python -m unittest discover \
  -s src/svtrobo_swerve/test -p 'test_twin_measurement_stream.py' -v
```

The stable tag `stable-2026-12-05` remains the original baseline. Subsequent
camera/display fixes are separate commits and do not rewrite that tag.
