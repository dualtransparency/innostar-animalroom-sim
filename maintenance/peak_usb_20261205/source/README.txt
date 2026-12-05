Exact-source PEAK USB logging-only backport — prepared offline 2026-12-05

No module has been installed, loaded or unloaded by this build task. No CAN
interface, ROS process, USB device, driver service or robot actuator was changed.

Source provenance
Source package linux-hwe-6.8, version6.8.0-149.149~22.04.1, matches installed
linux-modules/headers-6.8.0-149-generic. source.dsc was obtained from the official
Ubuntu archive over HTTPS and independently matched the USTC mirror. orig.tar.gz
and Ubuntu diff.gz SHA256 values were verified against this descriptor. Only
the drivers/net/can/usb/peak_usb subtree was extracted; the corresponding three
Ubuntu diff sections were applied to form source/baseline/.

The DSC signature is cryptographically valid for fingerprint
726221222C0F68DFF21B8EC78A986318F1D44369, Ian Whitfield. Its public key was fetched
from the Ubuntu keyserver; local web-of-trust is undefined and is not claimed as
an independent key-identity certification. Exact driver matching is additionally
established by the rebuilt baseline srcversion63D6FC7BB14A7436209EBE5 matching the
installed stock module. See provenance.json and artifacts/module_verification.json.

Compiler
Matching GCC12.3.0-1ubuntu1~22.04.3 packages were downloaded with SHA256 checks
against apt metadata and extracted into toolchain/. No package installation or
system compiler replacement occurred. This is an external-module-only build
against existing running-kernel headers, not a full kernel build.

Patch scope
peak_usb-log-ratelimit.patch is a clean exact-context backport of the logging
changes in upstream posted v9 10/14, with a small local logging-only refinement.
Reference: https://lists.openwall.net/linux-kernel/2026/11/26/1054
- Remove duplicate receive-error dumps in FD and Pro decoders.
- Dump only urb->actual_length, not the entire allocated buffer.
- Rate-limit descriptive decoder errors through the upstream net_ratelimit.
- Local refinement: the core dump/summary has a separate module-wide ratelimit
  state, at most2 accepted diagnostic events per5-second kernel limiter window.
  Each includes callback netdevice context, errno and received length, followed
  by one actual-length dump. Standard __ratelimit suppressed-callback reports
  are retained. This limit is event-based, not a guarantee of2 log lines.
- The callback netdevice identifies the receiving adapter context; it does not
  necessarily identify the malformed record's channel or a faulty motor.
- CAN/USB decoding, record sizes, channel mapping, return errors, motor commands,
  USB resubmission and interface activation are unchanged. The separate Pro
  command-response diagnostic dump remains unchanged; it was not the observed
  asynchronous receive flood.

Validation
Both baseline and patched modules build successfully. vermagic and common
imported-symbol CRCs match the installed kernel/module. Baseline srcversion
matches the stock module exactly. External-module machine code is not byte-for-
byte identical to the distribution's in-tree build (different inlining/layout).
This is source/ABI validation, not a claim of identical binaries.

tests/callback_harness.py extracts the actual core callback and compiles it with
userspace mocks; it never opens USB/CAN. Seven scenarios preserve decoding,
resubmission, anchoring and detachment behavior. A1,000-error burst generates
2 bounded dumps/72 bytes after the patch, versus1,000/2,048,000 bytes before,
under the mocked limiter. The Linux limiter timing and live error behavior must
be checked after a separately approved maintenance deployment/reboot.

Outputs
build/baseline/peak_usb.ko — unsigned baseline
build/patched/peak_usb.ko — unsigned candidate; srcversionF74F6EA19A9D2E2F3784EE9
artifacts/*build.log, module_verification.json, callback_harness.json
No BTF was generated because no matching vmlinux image is available; module
compilation/linking/modpost succeeded. No signature/trust or live-load test is
claimed. Runtime rollout and rollback are owned by the parent maintenance task.

Rebuild on this Ubuntu host, from the repository root:
make -C /lib/modules/6.8.0-149-generic/build \
  M="$PWD/maintenance/peak_usb_20261205/build/patched" \
  CC="$PWD/maintenance/peak_usb_20261205/toolchain/usr/bin/x86_64-linux-gnu-gcc-12" \
  CONFIG_CAN_PEAK_USB=m -j2 modules
python3 maintenance/peak_usb_20261205/tests/callback_harness.py
