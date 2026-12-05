#!/usr/bin/env python3
"""Restore this robot's physical panel after X11 hotplug; leave ToDesk alone.

Poll at 2 s, but mutate X11 state only when orientation actually differs.
No ROS, camera, CAN, USB resets, or robot-control interfaces are used.
"""
import argparse
import fcntl
import os
from pathlib import Path
import re
import subprocess
import time

PANEL = "DP-1"
# Header + manufacturer/product/serial bytes of this installed panel's EDID.
PANEL_ID = "00ffffffffffff0012e50021502d3101"
MATRICES = {
    "normal": (1, 0, 0, 0, 1, 0, 0, 0, 1),
    "inverted": (-1, 0, 1, 0, -1, 1, 0, 0, 1),
}


def run(*args):
    return subprocess.check_output(args, text=True, stderr=subprocess.STDOUT, timeout=3)


def parse_layout(text):
    """Parse connected output geometry, actual rotation and EDID identity."""
    outputs = {}
    current = None
    edid = False
    screen = re.search(r"current (\d+) x (\d+)", text)
    for line in text.splitlines():
        match = re.match(r"^(\S+) (connected|disconnected)\b(.*)$", line)
        if match:
            current = None
            edid = False
            if match[2] != "connected":
                continue
            geometry = re.search(r"(\d+x\d+\+\d+\+\d+)", match[3])
            actual = match[3].split("(", 1)[0].split()
            current = {
                "geometry": geometry[1] if geometry else None,
                "rotation": next((r for r in ("inverted", "left", "right") if r in actual), "normal"),
                "edid": None,
            }
            outputs[match[1]] = current
        elif current is not None and line.strip() == "EDID:":
            edid = True
        elif edid:
            if re.fullmatch(r"[0-9a-fA-F]{32}", line.strip()):
                current["edid"] = line.strip().lower()
            edid = False
    return outputs, tuple(map(int, screen.groups())) if screen else None


def validate_panel(outputs, screen):
    panel = outputs.get(PANEL)
    if not panel or panel["edid"] != PANEL_ID:
        raise ValueError("Waiting for the identified DP-1 physical panel")
    if not screen or panel["geometry"] != f"{screen[0]}x{screen[1]}+0+0":
        raise ValueError("Panel must cover the desktop; changed layout requires review")
    for name, output in outputs.items():
        if name == PANEL:
            continue
        # ToDesk creates a cloned Virtual-* output. Never rotate or remap it.
        if not name.startswith("Virtual-") or output["geometry"] != panel["geometry"]:
            raise ValueError("Additional/non-cloned output requires mapping review")
    return panel


def physical_touch(properties):
    return bool(re.search(r"Device Product ID.*\b10176,\s*2137\b", properties)
                and re.search(r'Device Node.*"/dev/input/event\d+"', properties))


def parse_matrix(properties):
    match = re.search(r"Coordinate Transformation Matrix\s*\(\d+\):\s*([^\n]+)", properties)
    return tuple(float(v.strip()) for v in match[1].split(",")) if match else ()


def reconcile(rotation):
    outputs, screen = parse_layout(run("xrandr", "--props"))
    panel = validate_panel(outputs, screen)
    touches = []
    for line in run("xinput", "list", "--short").splitlines():
        match = re.search(r"wch\.cn TouchScreen\s+id=(\d+)\b", line)
        if match:
            properties = run("xinput", "list-props", match[1])
            if physical_touch(properties):
                touches.append((match[1], parse_matrix(properties)))
    if not touches:
        raise ValueError("Waiting for the identified physical touchscreen")
    changed = []
    rotate = panel["rotation"] != rotation
    if rotate:
        run("xrandr", "--output", PANEL, "--rotate", rotation)
        changed.append(f"{PANEL}={rotation}")
    for device, matrix in touches:
        if rotate or matrix != MATRICES[rotation]:
            run("xinput", "set-prop", device, "Coordinate Transformation Matrix",
                *(str(v) for v in MATRICES[rotation]))
            changed.append(f"touch={device}")
    return ", ".join(changed) if changed else "orientation already correct"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rotation", choices=MATRICES, default="inverted")
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()
    if os.environ.get("XDG_SESSION_TYPE", "x11") != "x11" or not os.environ.get("DISPLAY"):
        parser.error("Run inside the logged-in X11 desktop session")
    if args.once:
        print(reconcile(args.rotation), flush=True)
        return
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
    with (runtime / "dengo-touchscreen-orientation.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        previous = None
        while True:
            try:
                status = reconcile(args.rotation)
            except (ValueError, subprocess.SubprocessError, OSError) as error:
                status = str(error)
            if status != previous:
                print(status, flush=True)
                previous = status
            time.sleep(2)


if __name__ == "__main__":
    main()
