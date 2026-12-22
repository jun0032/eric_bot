"""
Turn off torque on every motor of an SO-101 follower arm.

The arm goes limp as soon as this runs, so support it with your hand
(or leave it in its rest position) before you press Enter.

Run:  python torque_off.py   (after python init.py, which sets the port and id)
"""

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from robot_config import load_config


def main():
    port, robot_id = load_config()
    input("The arm will go limp. Support it or put it at rest, then press Enter...")

    arm = SO101Follower(SO101FollowerConfig(port=port, id=robot_id))
    arm.connect()
    try:
        arm.bus.disable_torque()
        print("Torque is OFF on all motors. You can move the joints by hand.")
    finally:
        arm.disconnect()


if __name__ == "__main__":
    main()