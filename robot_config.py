"""The arm's port and id, shared by every script. Written by init.py."""
import json
import pathlib

CONFIG_FILE = pathlib.Path(__file__).resolve().parent / "robot.json"


def load_config():
    """Return (port, id), or exit with instructions if init.py hasn't been run."""
    try:
        d = json.loads(CONFIG_FILE.read_text())
        return d["port"], d["id"]
    except FileNotFoundError:
        raise SystemExit("Robot port and id are not set. Run: python init.py")
    except (json.JSONDecodeError, KeyError, TypeError):
        raise SystemExit(f"{CONFIG_FILE} is not valid. Run: python init.py")


def save_config(port, robot_id):
    CONFIG_FILE.write_text(json.dumps({"port": port, "id": robot_id}, indent=2) + "\n")
