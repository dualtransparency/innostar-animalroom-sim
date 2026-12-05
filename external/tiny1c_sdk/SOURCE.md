# Tiny1-C Linux SDK provenance

Retrieved 2026-11-29 for this robot's connected `0bda:5840` Tiny1-C development board.

Upstream repository: <https://github.com/matbeedotcom/Tiny-1C-Python-Bindings>

Pinned commit: `6485cdafe0a0a8dd1fbe1ebab4be0d1fd58abcac`.

Files retained without modification:

- `libiruvc.so` from `libs/linux/x86-linux_libs/libiruvc.so` (ELF64 x86-64).
- `all_config.h`, `libiruvc.h`, `thermal_cam_cmd.h` from `include/`.
- `UPSTREAM_LICENSE` from repository `LICENSE`.
- `UPSTREAM_README_CN.md` and `libs_version.txt`.

SHA-256 digests are in `SHA256SUMS.json`. The download from moving `main` was
compared byte-for-byte against the pinned commit before use.

The repository publishes an MIT license, retained verbatim. The included
InfiRay SDK binary is precompiled and has no separate binary license notice
in these retrieved files. Do not describe this as independently verified
permission to redistribute InfiRay binaries; obtain the vendor's applicable
SDK license before packaging these binaries for external distribution.
This copy is for integration on the user's robot.

SDK runtime dependencies (from ELF DT_NEEDED): `libusb-1.0.so.0`, `libc.so.6`.
The helper also links system libusb and libdl for target-only kernel-driver
restoration and optional transport-frame diagnostics.
No downloaded `libusb` replacement or system-wide library installation is used.

## Current live validation: replacement camera, 2026-11-29

After the user replaced the initial Tiny1-C with another unit, the existing
standard capture flow produced real scene images and temperatures without
adding camera-side initialization commands. The replacement was USB bus 1,
address 31 in this session; the old unit was address 24 during rechecking.
These addresses are temporary. Both share VID/PID `0bda:5840` and a generic
serial, so those identifiers cannot establish which physical unit is present.

`log/tiny1c_20261129/replacement/validation_summary.json` and
`sequence_01/manifest.json` verify 848 recorded frames over 33.88046 seconds
(24.99966 fps), 623 temperature-valid frames following 225 warmup frames, and
zero source-sequence gaps. The complete recording contains 256x192 image and
256x192 raw-temperature planes. `export_1fps/` contains 34 PNG/raw-NPY/Celsius-NPY
samples and CSV, exported at stride 25. Absolute temperature accuracy remains
unverified (`calibration_verified=false`).

`svtrobo-thermal-telemetry.service` is installed, enabled and active as of the
final verification (started 20:55:43 local time); it publishes
`/run/svtrobo-telemetry/thermal.json` without continuous disk recording by
default. MuJoCo overview and fullscreen thermal views were visually verified.
`replacement/final_live_health.json` records approximately 0.087 s frame age,
25 fps, zero source gaps, and matching image/temperature hashes. Stop only this
thermal service before manual capture or information queries, then restore it.

The old-unit investigation below is historical. Replacement success confirms
this host's software capture path works; it does not identify which part of the
old camera or its associated components caused its missing output. No robot
motion was commanded; the base/social services' prior USB-disconnection state
was not recovered as part of this camera task.

## Capture helper

`scripts/tiny1c_sdk_capture.c` selects exactly one device with VID/PID
`0bda:5840`, then requires `YUY2 256x384 @25fps`. It never falls back to ZED
or to the first enumerated camera. Multiple matching devices are rejected.

Build on this Linux robot host:

```bash
cd ~/svtrobo_4ws
gcc -std=c11 -D_DEFAULT_SOURCE -O2 -Wall -Wextra -Werror -pthread \
  -Iexternal/tiny1c_sdk -I/usr/include/libusb-1.0 scripts/tiny1c_sdk_capture.c \
  -Lexternal/tiny1c_sdk -liruvc -lusb-1.0 -ldl -Wl,--export-dynamic \
  '-Wl,-rpath,$ORIGIN/../external/tiny1c_sdk' -o build/tiny1c_capture
```

`--help` does not call any camera API. `--duration 0` is continuous capture;
positive seconds limit stream duration. `--start-preview` additionally issues
the SDK's camera-side `preview_start` using path0/sensor0/256x192/25fps/DVP.
Default capture sends no proprietary preview, calibration, or persistent writes.
The optional preview mode requires a live test with this specific firmware.

`--info` only opens the selected device and reads chip ID, compile date,
qualification, project, firmware, IR information and serial number through the
documented SDK APIs, prints text and hex to stderr, and cleans up without
starting a stream. It cannot be combined with `--start-preview`. All-zero
information returns a failing exit code even if the SDK reports success: a
successful USB transfer is not proof of communication with the thermal sensor.
`--info-during-stream` performs the same queries one second after starting the
normal UVC stream, then continues capture until the duration or frame timeout.
It is mutually exclusive with `--info` and `--start-preview`. This isolates a
possible stream-dependent command-transport initialization without adding power,
reset or preview writes. The idea is a cross-device diagnostic lead from the
[P2Pro viewer author's Windows notes](https://github.com/LeoDJ/P2Pro-Viewer#installation),
not an assumption that the P2 Pro and Tiny1-C hardware/protocols are identical.
`--debug-frames` records the first five incoming libuvc frames and then every
100th frame, before the SDK's size filter, with byte count and dimensions. Its
process-local `uvc_start_streaming` symbol wrapper only forwards callbacks and
does not modify frame content or global USB state.
`--debug-packets` additionally interposes this process's libusb IN iso/bulk
completion callbacks for the unique selected VID/PID, USB bus and address.
It preserves the SDK callback and user data, logs the first five completions
and up to 16 bytes of their first nonempty packet, and prints cumulative
statistics once per second and on close. No transfer endpoint, alternate
setting, requested length, payload, or device command is changed by tracing.
Status arrays follow libusb order: completed, error, timeout, cancelled,
stall, no-device, overflow. ISO packet status is counted separately from the
overall transfer status. `bytes` counts received packet bytes (including UVC
headers); `payload_bytes` subtracts plausible headers. Header/FID/EOF analysis
is diagnostic: a bulk continuation may not itself begin with a UVC header.
`USB_TOTAL completions>0 bytes=0` distinguishes empty USB transfers from
frame-parser rejection; `bytes>0 transport_frames=0` needs inspection of
headers, packet errors, framing and negotiated format. No callback at all
requires checking successful submissions and host/device transport behavior.

`--debug-control` records the actual return values, USB handle, setup fields
and up to 32 data bytes from target-camera `libusb_control_transfer` calls.
The first 30 vendor and first 30 standard/class calls have separate budgets;
failed calls are also shown. It additionally records actual interface-claim
results and does not change arguments or return values. This differentiates
zero bytes returned by the device from a failed request or a short transfer.
Static inspection confirms the information-read chain propagates negative
returns; `uvc_control_cmd` returns success only when the libusb byte count
equals its requested length. `vdcmd_init` registers function pointers and
does not open a second USB handle.

For Linux's "did not claim interface" diagnostic, examine the associated
transfer result rather than treating the warning itself as a failed read.
The kernel's `checkintf` warns and then attempts to claim the interface;
`check_ctrlrecip` bypasses that check for vendor-type control requests.
Source: [Linux USB devio.c](https://github.com/torvalds/linux/blob/master/drivers/usb/core/devio.c).

By default stdout contains only complete 196608-byte raw frames. With `--framed`
each payload is preceded by a 40-byte little-endian header (`<8sIIQQQ`):
`T1CFRM01`, payload size 196608, flags 0, source sequence, callback monotonic
nanoseconds, and callback realtime nanoseconds. The sequence starts at 1 on
each helper launch; skipped frames can produce sequence gaps. Timestamp and
pixel copy happen under the same callback mutex using `CLOCK_MONOTONIC` and
`CLOCK_REALTIME`. Pipe buffering or slow downstream processing must not replace
these timestamps with later receive times when calculating freshness.
All SDK `printf` and helper messages are redirected to stderr before SDK initialization. The helper
uses the SDK callback API with a mutex-protected copy; static inspection of
the pinned library's callback `cb` verifies that the SDK rejects an incoming
frame unless its byte count matches the requested buffer size. It keeps the
latest frame if the consumer is slower, rather than accumulating stale frames.

Initial full-frame timeout: 15 s. After the first frame: 3 s. Output pipe
stall timeout: 2 s. SIGINT/SIGTERM request cleanup. The SDK's `uvc_release_if`
releases its claimed interfaces and calls `libusb_attach_kernel_driver` on
those interfaces. Initial live testing showed that this did not restore the
kernel's video nodes. A likely cause is reattaching a grouped Video interface
while another interface is still claimed; this cause is not yet proven.
The helper now remembers the original single matching `libusb_device` before
opening the SDK, and after all SDK claims are released it opens that same
device reference, reattaches only its Video interfaces, and checks whether
their kernel driver is active (at most three passes). It does not rescan for
a replacement device, reset a USB device/hub, or unload uvcvideo.
Live testing confirmed that this additional target-only cleanup restored both
`/dev/video2` and `/dev/video3` on this robot after SDK use.
Physical disconnection or SIGKILL may prevent normal cleanup.

The helper uses `/run/svtrobo-telemetry/tiny1c-sdk-capture.lock` when that
canonical service directory exists, keeping manual and service launches on
the same lock. Otherwise it uses `XDG_RUNTIME_DIR`, falling back to
`/run/user/<UID>`. The service manager should create its runtime directory
before launch; no login session is required when the service directory exists.

## Historical old-camera diagnostics and Windows compatibility review

The supplied `Tiny1C_Driver_Win10_x64.zip` contains an INF explicitly matching
`USB\\VID_0BDA&PID_5840`, using libusbK. This agrees with the connected bridge's
VID/PID and the Linux SDK sample; it does not prove that the thermal sensor
behind the bridge is responding.

Static inspection only (the Windows executables were not run) compared the
provided `FalconApplication_0.5.0dev` DLL with this Linux library. Both default
`vdcmd_init` paths use USB vendor control requests, not UVC Extension Unit 3/4:

| Operation | bmRequestType | bRequest | wValue | wIndex |
| --- | --- | --- | --- | --- |
| Read I2C bridge | `0xc1` | `0x44` | `0x78` | Sensor register |
| Write I2C bridge | `0x41` | `0x45` | `0x78` | Sensor register |

`0x78` is the 8-bit form of the documented sensor I2C address `0x3c`.
The command-status polling treats an all-zero status byte as completion;
all-zero returned data can therefore still accompany SDK result 0. On the old
camera the initial chip/date/project/firmware/IR/SN queries all returned zero,
and no complete frames arrived through either V4L2 or the SDK. These facts do
not distinguish a sensor/bridge connection fault from firmware incompatibility.

The old Windows `get_device_info` reads 8 bytes for each information type,
whereas the Linux library uses type-dependent lengths. The helper includes
the old shared 8-byte fields to distinguish this API difference from a real
response. The Windows application's normal Connect → Start path opens the
camera, initializes the command transport, reads its parameter panel, then
starts the selected UVC stream. No extra proprietary start command was found
on that inspected path; `y16_preview_start` is wired to a separate UI switch.
The Windows DLL's internal init/open paths were also inspected: allocation,
USB open, descriptor parsing, claiming the VideoControl interface and starting
its status interrupt endpoint were found; no GPIO/power initialization command
was identified on those paths.
This is a limited static finding, not a guarantee that every board/firmware
variant works with the pinned SDK. No speculative register writes, resets,
power cycling, persistent setting changes, or firmware updates were added.

Further old-camera packet tracing on 2026-11-29 (`log/tiny1c_20261129/recheck/packets.log`)
received 96030 nonempty ISO packets in 12 seconds, totaling 1152360 bytes:
exactly 12 bytes per packet. All were UVC headers, with zero pixel payload,
no EOF or FID transitions, and no transfer/header/UVC-error indication while
streaming. This confirms an active USB bridge stream lacking image payload
in that test; it does not prove which internal image-source fault caused it.
Initial example header: `0c8c000000007f1f1600c507` (PTS zero, SCR present).

## Temperature and interpretation

The SDK sample `temperature.cpp::temp_value_converter` converts raw unsigned
temperature by `raw / 64.0 - 273.15`. Source:
<https://github.com/matbeedotcom/Tiny-1C-Python-Bindings/blob/6485cdafe0a0a8dd1fbe1ebab4be0d1fd58abcac/temperature.cpp>.

Independent same-VID/PID implementation:
<https://github.com/ithesk/termica-tiny1c> (author tested macOS; its Linux path
was untested by that author). It describes the 256x384 frame as top 256x192
YUYV image and bottom 256x192 little-endian unsigned temperature samples.
This source was initially a protocol lead. The replacement-camera recording
above has now validated the image/temperature layout on this Linux host.
Exact whole-frame repeating `00 80` startup data is explicitly rejected: its
lower plane of `0x8000` is a placeholder, not a measured 238.85 degrees Celsius.
The default 9-second warmup remains excluded from available temperature data.

Absolute measurement depends on stored calibration, emissivity, reflected
temperature, distance, and atmospheric settings. The conversion alone is not
a fresh radiometric calibration. Do not feed converted RGB/JPEG pixels into
the raw-temperature decoder.
