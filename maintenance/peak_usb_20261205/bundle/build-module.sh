#!/usr/bin/env bash
# Optional reproducible build in a fresh local directory; never installs/loads.
set -euo pipefail
bundle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
kernel_release=6.8.0-149-generic
if [[ -n "${CC:-}" ]]; then
    compiler="$CC"
elif [[ -x "$bundle_dir/../toolchain/usr/bin/x86_64-linux-gnu-gcc-12" ]]; then
    compiler="$bundle_dir/../toolchain/usr/bin/x86_64-linux-gnu-gcc-12"
else
    compiler="$(command -v gcc-12 || true)"
fi
[[ -n "$compiler" && -x "$compiler" ]] || { echo 'Provide GCC12 via CC=/absolute/path/to/gcc-12.' >&2; exit 1; }
[[ -f "/lib/modules/$kernel_release/build/Module.symvers" ]] || { echo 'Matching kernel headers are required.' >&2; exit 1; }
build_dir="$(mktemp -d "$bundle_dir/rebuild.XXXXXX")"
cp -- "$bundle_dir/source_patched/"*.c "$bundle_dir/source_patched/"*.h "$bundle_dir/source_patched/Makefile" "$build_dir/"
"$compiler" --version | head -1
make -C "/lib/modules/$kernel_release/build" M="$build_dir" CC="$compiler" CONFIG_CAN_PEAK_USB=m -j2 modules
modinfo -F vermagic "$build_dir/peak_usb.ko"
modinfo -F srcversion "$build_dir/peak_usb.ko"
sha256sum "$build_dir/peak_usb.ko"
echo 'Build-only output; the supplied verified deployment artifact was not replaced.'
