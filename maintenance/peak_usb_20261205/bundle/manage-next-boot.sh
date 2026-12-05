#!/usr/bin/env bash
# Stage/undo a version-pinned logging-only driver override. Never reload CAN.
set -euo pipefail
bundle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
action="${1:-check}"
case "$action" in check|stage|rollback) ;; *) echo 'Usage: manage-next-boot.sh [check|stage|rollback]' >&2; exit 2;; esac
cd -- "$bundle_dir"
python_value() { python3 -c 'import json,sys; print(json.load(open("manifest.json"))[sys.argv[1]])' "$1"; }
kernel_release="$(python_value kernel_release)"
stock_sha="$(python_value stock_sha256)"
patched_sha="$(python_value patched_sha256)"
expected_magic="$(python_value vermagic)"
[[ "$kernel_release" =~ ^[0-9]+\.[0-9]+\.[0-9]+-[0-9]+-generic$ ]] || { echo 'Invalid kernel pin' >&2; exit 1; }
[[ "$(uname -r)" == "$kernel_release" ]] || { echo 'Kernel changed; rebuild and review for this kernel first.' >&2; exit 1; }
sha256sum --check --quiet SHA256SUMS
stock="/lib/modules/$kernel_release/kernel/drivers/net/can/usb/peak_usb/peak_usb.ko"
target="/lib/modules/$kernel_release/updates/dengo-logfix/peak_usb.ko"
[[ "$(sha256sum -- "$stock" | cut -d' ' -f1)" == "$stock_sha" ]] || { echo 'Stock module changed; do not overwrite this host configuration.' >&2; exit 1; }
[[ "$(sha256sum peak_usb.ko | cut -d' ' -f1)" == "$patched_sha" ]] || exit 1
[[ "$(modinfo -F name ./peak_usb.ko)" == peak_usb ]] || exit 1
[[ "$(modinfo -F vermagic ./peak_usb.ko | sed 's/[[:space:]]*$//')" == "$expected_magic" ]] || { echo 'Module ABI mismatch' >&2; exit 1; }
if [[ -e "$target" || -L "$target" ]]; then
    [[ ! -L "$target" && "$(sha256sum -- "$target" | cut -d' ' -f1)" == "$patched_sha" ]] || {
        echo 'A different override exists at the target; refusing to replace/remove it.' >&2; exit 1;
    }
fi
printf 'Pinned kernel: %s\nCurrent module selection: %s\n' "$kernel_release" "$(modinfo -k "$kernel_release" -n peak_usb)"
printf 'Currently loaded srcversion: %s\n' "$(cat /sys/module/peak_usb/srcversion 2>/dev/null || true)"
if [[ "$action" == check ]]; then
    echo 'Bundle verified. Check is read-only. stage/rollback change next-boot selection only.'
    exit 0
fi
[[ "$EUID" == 0 ]] || { echo 'Run stage/rollback with sudo, after reviewing README.txt.' >&2; exit 1; }
if [[ "$action" == stage && -d /sys/firmware/efi ]]; then
    mokutil --sb-state | grep -q '^SecureBoot disabled$' || {
        echo 'Unsigned local module: Secure Boot is enabled or unknown; use a reviewed signing/enrolment procedure.' >&2; exit 1;
    }
fi
initrd="/boot/initrd.img-$kernel_release"
needs_initrd=0
if [[ -f "$initrd" ]]; then
    listing="$(lsinitramfs "$initrd")"
    if grep -Eq '(^|/)peak_usb\.ko(\.(xz|zst|gz))?$' <<< "$listing"; then needs_initrd=1; fi
fi
had_override=0
[[ -f "$target" ]] && had_override=1
restore_on_error() {
    rc=$?
    trap - ERR
    echo 'Staging failed. Restoring the previous on-disk module selection; running CAN was not reloaded.' >&2
    if [[ "$had_override" == 1 ]]; then
        install -D -m 0644 -- ./peak_usb.ko "$target" || true
    else
        rm -f -- "$target" "$target.tmp"
    fi
    depmod -a "$kernel_release" || true
    if [[ "$needs_initrd" == 1 ]]; then update-initramfs -u -k "$kernel_release" || true; fi
    exit "$rc"
}
trap restore_on_error ERR
if [[ "$action" == stage ]]; then
    install -D -m 0644 -- ./peak_usb.ko "$target.tmp"
    mv -f -- "$target.tmp" "$target"
else
    rm -f -- "$target"
fi
depmod -a "$kernel_release"
selected="$(modinfo -k "$kernel_release" -n peak_usb)"
expected="$stock"
[[ "$action" == stage ]] && expected="$target"
if [[ "$(readlink -f -- "$selected")" != "$(readlink -f -- "$expected")" ]]; then
    echo 'Unexpected module selection after depmod.' >&2
    false
fi
if [[ "$needs_initrd" == 1 ]]; then update-initramfs -u -k "$kernel_release"; fi
trap - ERR
printf 'Next-boot module selection: %s\n' "$selected"
echo 'No driver unload/load, CAN operation, robot service restart or reboot was performed.'
echo 'Activation requires a separate supervised maintenance reboot; collect audit.py before/after.'
