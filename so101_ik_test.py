#!/usr/bin/env python3
"""SO-101 inverse kinematics test on a chessboard. No camera needed.

  python so101_ik_test.py reach                            no arm needed: which squares can it reach?
  python so101_ik_test.py where                            arm goes limp: move by hand, read tip position
  python so101_ik_test.py teach                            arm goes limp: touch 4 corner squares, saves board.json
  python so101_ik_test.py goto e4                          hover, lower to the square, report the error
  python so101_ik_test.py pick e2 e4                       pick up from e2, put down on e4

Run python init.py first to set the arm's port and id. --port and --id override them for one run.

Coordinates are metres in the robot base frame: +x forward, +y to the arm's left, z=0 at the base underside.
The arm plays White from its own side: rank 1 nearest, file a on its left. Add --black to flip.
"""
import argparse, json, pathlib, time
import numpy as np
from lerobot.model.kinematics import RobotKinematics

from robot_config import load_config

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
PAN_X = 0.0388            # shoulder rotation axis, from the URDF
TIP_DROP = 0.006          # the fingertips extend 6 mm past the point the IK controls
JAW_MARGIN = 0.003        # gap between the fixed finger and the piece on the way down
BOARD_FILE = pathlib.Path("board.json")
SEEDS = [np.array(s, float) for s in ([0, 0, 0, 90, 0], [0, 30, 0, 60, 0], [0, -40, 50, 80, 0], [0, 50, -30, 60, 0])]
FPS = 30


class Reach(Exception):
    pass


class Arm:
    """Maths only. Never moves anything."""

    def __init__(self, urdf):
        self.kin = RobotKinematics(urdf, "gripper_frame_link", JOINTS)

    def tip(self, q):
        return self.kin.forward_kinematics(np.asarray(q[:5], float))[:3, 3].copy()

    def solve(self, xyz, start=None, tilt=None):
        """Joint angles (deg) and tilt that put the tip at xyz, as close to straight down as possible."""
        xyz = np.asarray(xyz, float)
        az = np.arctan2(xyz[1], xyz[0] - PAN_X)
        out, left, up = np.array([np.cos(az), np.sin(az), 0]), np.array([-np.sin(az), np.cos(az), 0]), np.array([0, 0, 1.0])
        for t in ([tilt] if tilt is not None else range(0, 61, 5)):
            a = np.radians(t)
            approach = -np.cos(a) * up + np.sin(a) * out
            T = np.eye(4)
            T[:3, 1], T[:3, 2] = left, approach   # jaws open away from the robot
            T[:3, 0] = np.cross(T[:3, 1], T[:3, 2])
            T[:3, 3] = xyz
            for seed in ([start] if start is not None else []) + SEEDS:
                q = np.array(seed[:5], float)
                if seed is not start:
                    q[0] = -np.degrees(az)
                for _ in range(12):
                    q = self.kin.inverse_kinematics(q, T, 1.0, 0.1)
                F = self.kin.forward_kinematics(q)
                angle = np.degrees(np.arccos(np.clip(F[:3, 2] @ approach, -1, 1)))
                if np.linalg.norm(F[:3, 3] - xyz) < 0.001 and angle < 3:
                    return q, t
        raise Reach(f"no solution for x={xyz[0]:.3f} y={xyz[1]:.3f} z={xyz[2]:.3f}")


class Board:
    def __init__(self, a):
        self.black, self.size = a.black, a.size
        if BOARD_FILE.exists() and a.cmd != "teach" and not a.ignore_taught:
            d = json.loads(BOARD_FILE.read_text())
            self.c, self.black = {k: np.array(v) for k, v in d["corners"].items()}, d["black"]
            print(f"Using taught board from {BOARD_FILE}")
        else:
            half, sq = a.size / 2, a.size / 8
            near, far = PAN_X + a.gap + sq / 2, PAN_X + a.gap + a.size - sq / 2
            y = half - sq / 2
            names = ["h8", "a8", "h1", "a1"] if a.black else ["a1", "h1", "a8", "h8"]
            pts = [(near, y), (near, -y), (far, y), (far, -y)]
            self.c = {n: np.array([px, py, a.board_z]) for n, (px, py) in zip(names, pts)}

    def xyz(self, square):
        """Centre of a square, interpolated from the four corner squares."""
        if len(square) != 2 or square[0] not in "abcdefgh" or square[1] not in "12345678":
            raise SystemExit(f"'{square}' is not a square, e.g. e4")
        u, v = "abcdefgh".index(square[0]) / 7, (int(square[1]) - 1) / 7
        c = self.c
        return (1-u)*(1-v)*c["a1"] + u*(1-v)*c["h1"] + (1-u)*v*c["a8"] + u*v*c["h8"]


class Real:
    """The physical arm."""

    def __init__(self, a, limp=False):
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
        self.r = SO101Follower(SO101FollowerConfig(port=a.port, id=a.id, use_degrees=True))
        self.r.connect(calibrate=False)
        if not self.r.is_calibrated:
            self.r.disconnect()
            raise SystemExit("Not calibrated under this --id. Run python init.py and choose the id you calibrated with in LeRobot.")
        self.speed = a.speed
        if limp:
            self.r.bus.disable_torque()

    def read(self):
        o = self.r.get_observation()
        return np.array([o[f"{j}.pos"] for j in JOINTS + ["gripper"]])

    def move(self, q, grip=None):
        """Smooth joint move at a limited speed (deg/s)."""
        s = self.read() if not hasattr(self, "last") else self.last
        e = np.append(q[:5], s[5] if grip is None else grip)
        n = max(2, int(np.abs(e - s).max() / self.speed * FPS * 1.5))
        for k in range(1, n + 1):
            f = k / n
            p = s + (e - s) * f * f * (3 - 2 * f)
            self.r.send_action({f"{j}.pos": float(v) for j, v in zip(JOINTS + ["gripper"], p)})
            time.sleep(1 / FPS)
        self.last = e


def line(arm, p0, p1, q, tilt):
    """Straight-line path in 5 mm steps. Solved completely before anything moves."""
    n, path = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / 0.005))), []
    for k in range(1, n + 1):
        q_new, _ = arm.solve(p0 + (p1 - p0) * k / n, start=q, tilt=tilt)
        if np.abs(q_new - q).max() > 20:
            raise Reach("path would make a joint jump")
        q = q_new
        path.append(q)
    return path


def plan(arm, low, clear):
    """Hover pose plus straight descent, using one gripper tilt for both."""
    high = low + [0, 0, clear]
    for t in range(0, 61, 5):
        try:
            q, _ = arm.solve(high, tilt=t)
            return q, line(arm, high, low, q, t), t
        except Reach:
            continue
    raise Reach(f"can't hover and descend at x={low[0]:.3f} y={low[1]:.3f}")


def beside(p, inset):
    """The IK point is on the FIXED finger's face, not between the jaws, so aim `inset` nearer the robot."""
    v = np.array([p[0] - PAN_X, p[1], 0])
    return p - v / np.linalg.norm(v) * inset


def confirm(text):
    if input(f"{text} Hand near the power switch. Type y to move: ").strip().lower() != "y":
        raise SystemExit("Cancelled")


def cmd_reach(a, arm):
    b, files, worst, ok = Board(a), "abcdefgh", 0, 0
    print("Gripper tilt from vertical in degrees, lowering from hover to the piece (-- = can't reach)\n")
    print("     " + "".join(f"{f:>4}" for f in files))
    for r in range(8, 0, -1):
        row = f"  {r}  "
        for f in files:
            try:
                t = plan(arm, b.xyz(f"{f}{r}") + [0, 0, a.grasp], a.clear)[2]
                row, worst, ok = row + f"{t:4d}", max(worst, t), ok + 1
            except Reach:
                row += "  --"
        print(row)
    print(f"\n{ok}/64 squares reachable, worst tilt {worst} deg")


def cmd_where(a, arm):
    input("The arm will go LIMP. Support it, then press Enter: ")
    real = Real(a, limp=True)
    try:
        while True:
            x, y, z = arm.tip(real.read()) * 1000
            print(f"\rtip  x={x:7.1f}  y={y:7.1f}  z={z:7.1f} mm   (Ctrl+C to stop) ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        real.r.disconnect()


def cmd_teach(a, arm):
    input("The arm will go LIMP. Support it, then press Enter: ")
    real, c = Real(a, limp=True), {}
    try:
        for s in ["a1", "h1", "h8", "a8"]:
            input(f"Touch the closed gripper tip to the centre of {s}, then press Enter: ")
            c[s] = np.mean([arm.tip(real.read()) for _ in range(10)], axis=0) - [0, 0, TIP_DROP]
    finally:
        real.r.disconnect()
    side, diag = a.size * 7 / 8, a.size * 7 / 8 * 2 ** 0.5
    print("\nDistances between taught points (this is your calibration check):")
    for p, q, true in [("a1", "h1", side), ("h1", "h8", side), ("h8", "a8", side), ("a8", "a1", side), ("a1", "h8", diag), ("h1", "a8", diag)]:
        d = np.linalg.norm(c[p] - c[q])
        print(f"  {p}-{q}: {d*1000:6.1f} mm, should be {true*1000:6.1f}, error {(d-true)*1000:+5.1f}")
    BOARD_FILE.write_text(json.dumps({"black": a.black, "corners": {k: v.tolist() for k, v in c.items()}}, indent=1))
    print(f"Saved {BOARD_FILE}")


def cmd_goto(a, arm):
    target = Board(a).xyz(a.squares[0]) + [0, 0, a.touch]
    q, down, t = plan(arm, target, a.clear)
    confirm(f"Going to {a.squares[0]}, tilt {t} deg.")
    real = Real(a)
    try:
        home = real.read()
        real.move(q, 0)
        for p in down:
            real.move(p)
        time.sleep(1)
        got = arm.tip(real.read())
        e = (got - target) * 1000
        print(f"Encoders say the tip is off by x={e[0]:+.1f} y={e[1]:+.1f} z={e[2]:+.1f} mm")
        input("Now measure the REAL miss with a ruler, then press Enter to go back: ")
        for p in reversed([q] + down[:-1]):
            real.move(p)
        real.move(home, home[5])
    finally:
        input("Support the arm (it goes limp on exit), then press Enter: ")
        real.r.disconnect()


def cmd_pick(a, arm):
    b, (s, d) = Board(a), a.squares
    qs, down_s, ts = plan(arm, beside(b.xyz(s), a.piece / 2 + JAW_MARGIN) + [0, 0, a.grasp], a.clear)
    qd, down_d, td = plan(arm, beside(b.xyz(d), a.piece / 2) + [0, 0, a.grasp], a.clear)
    confirm(f"{s} (tilt {ts}) to {d} (tilt {td}).")
    real = Real(a)
    try:
        home = real.read()
        for q, down, before, after in [(qs, down_s, a.open, a.close), (qd, down_d, a.close, a.open)]:
            real.move(q, before)
            for p in down:
                real.move(p)
            real.move(down[-1], after)
            time.sleep(0.5)
            for p in reversed([q] + down[:-1]):
                real.move(p)
        real.move(home, home[5])
    finally:
        input("Support the arm (it goes limp on exit), then press Enter: ")
        real.r.disconnect()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("cmd", choices=["reach", "where", "teach", "goto", "pick"])
    p.add_argument("squares", nargs="*")
    p.add_argument("--urdf", default="SO-ARM100/Simulation/SO101/so101_new_calib.urdf")
    p.add_argument("--port", help="serial port (default: from init.py)")
    p.add_argument("--id", help="the id you calibrated with (default: from init.py)")
    p.add_argument("--size", type=float, default=0.20, help="8x8 playing area, m")
    p.add_argument("--gap", type=float, default=0.12, help="shoulder axis to near board edge, m")
    p.add_argument("--board-z", type=float, default=0.0, help="board surface height above base underside, m")
    p.add_argument("--clear", type=float, default=0.06, help="how far to lift, m")
    p.add_argument("--grasp", type=float, default=0.015, help="IK point height above board when gripping, m (fingertips are 6 mm lower)")
    p.add_argument("--touch", type=float, default=0.010, help="IK point height above board for goto, m (fingertips are 6 mm lower)")
    p.add_argument("--piece", type=float, default=0.015, help="width of the piece where you grip it, m")
    p.add_argument("--open", type=float, default=15, help="gripper opening, 0-100 (15 is about 24 mm)")
    p.add_argument("--close", type=float, default=3, help="gripper when closed on the piece, 0-100")
    p.add_argument("--speed", type=float, default=25, help="top joint speed, deg/s")
    p.add_argument("--black", action="store_true")
    p.add_argument("--ignore-taught", action="store_true")
    a = p.parse_args()
    want = {"goto": 1, "pick": 2}.get(a.cmd, 0)
    if len(a.squares) != want:
        p.error(f"{a.cmd} needs {want} square(s)")
    if a.cmd != "reach" and not (a.port and a.id):
        port, robot_id = load_config()
        a.port, a.id = a.port or port, a.id or robot_id
    try:
        globals()[f"cmd_{a.cmd}"](a, Arm(a.urdf))
    except Reach as e:
        raise SystemExit(f"Out of reach: {e}. The arm did not move.")


if __name__ == "__main__":
    main()
