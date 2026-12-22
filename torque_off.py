"""
Turn off torque on every motor of an SO-101 follower arm.

The arm goes limp as soon as this runs, so support it with your hand
(or leave it in its rest position) before you press Enter.

Run:  python torque_off.py
"""

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

PORT = "/dev/ttyACM0"      # <- your port from lerobot-find-port
ROBOT_ID = "eric"   # <- same id you used for lerobot-calibrate


def main():
    input("The arm will go limp. Support it or put it at rest, then press Enter...")

    arm = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID))
    arm.connect()
    try:
        arm.bus.disable_torque()
        print("Torque is OFF on all motors. You can move the joints by hand.")
    finally:
        arm.disconnect()


if __name__ == "__main__":
    main()