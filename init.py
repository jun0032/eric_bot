#!/usr/bin/env python3
"""Set the robot arm's port and id for every script in this repo. Never moves the arm.

  python init.py                         choose from the detected ports and calibrations
  python init.py --port P --id ID        set them without prompts

The values are saved to robot.json. Run this again to change them.
"""
import argparse
import os
import pathlib

from robot_config import CONFIG_FILE, save_config


def find_ports():
    """Serial ports, using the /dev/serial/by-id name where there is one, as it survives replugging."""
    by_id = sorted(pathlib.Path("/dev/serial/by-id").glob("*"))
    named = {p.resolve() for p in by_id}
    dev = pathlib.Path("/dev")
    plain = sorted([*dev.glob("ttyACM*"), *dev.glob("ttyUSB*")])
    return [str(p) for p in by_id] + [str(p) for p in plain if p not in named]


def calibration_dir():
    """Where LeRobot keeps SO-101 follower calibrations, one <id>.json per arm."""
    env = os.environ
    hf = env.get("HF_HOME") or pathlib.Path(env.get("XDG_CACHE_HOME") or "~/.cache") / "huggingface"
    lerobot = env.get("HF_LEROBOT_HOME") or pathlib.Path(hf) / "lerobot"
    root = env.get("HF_LEROBOT_CALIBRATION") or pathlib.Path(lerobot) / "calibration"
    return pathlib.Path(root).expanduser() / "robots" / "so_follower"


def choose(label, options):
    """Pick a numbered option or type a value. Enter takes the first option."""
    print(f"\n{label}:")
    for i, o in enumerate(options, 1):
        print(f"  {i}. {o}")
    if not options:
        print("  (none found)")
    prompt = "Number, or type a value [1]: " if options else "Type a value: "
    while True:
        s = input(prompt).strip()
        if not s and options:
            return options[0]
        if s.isdigit() and 1 <= int(s) <= len(options):
            return options[int(s) - 1]
        if s and not (s.isdigit() and options):
            return s
        print("Not a valid choice.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="serial port, e.g. /dev/ttyACM0")
    p.add_argument("--id", help="the id you calibrated with")
    a = p.parse_args()

    cal = calibration_dir()
    port = a.port or choose("Serial port", find_ports())
    robot_id = a.id or choose("Robot id (saved calibrations)", sorted(f.stem for f in cal.glob("*.json")))

    save_config(port, robot_id)
    print(f"\nSaved to {CONFIG_FILE}\n  port: {port}\n  id:   {robot_id}")
    if not pathlib.Path(port).exists():
        print(f"Warning: {port} does not exist right now. Is the arm plugged in?")
    elif not os.access(port, os.R_OK | os.W_OK):
        print(f"Warning: no permission to use {port}. See Troubleshooting in README.md.")
    if not (cal / f"{robot_id}.json").exists():
        print(f"Warning: no calibration for '{robot_id}' in {cal}. Run lerobot-calibrate with this id.")


if __name__ == "__main__":
    main()
