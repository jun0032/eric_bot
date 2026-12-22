# SO-101 Chess Robot

A project to play chess with an [SO-101](https://github.com/TheRobotStudio/SO-ARM100) robot arm. The plan: a camera reads the board, Stockfish picks a move, and the arm plays it.

## Status

- [x] Inverse kinematics and reach check for all 64 squares (simulation)
- [ ] Accuracy test on the real arm
- [ ] Pick and place on the real arm
- [ ] Captures, castling, en passant and promotion
- [ ] Stockfish integration
- [ ] Board detection from a camera

## What you need

- An SO-101 follower arm, assembled, with motor IDs set
- Linux and Python 3.12 or newer
- A clamp to hold the arm's base to the table
- A board with a 20 cm playing area (25 mm squares). `chess_test_board_20cm.pdf` is a printable one
- Pieces with bases of 15 mm or less

A 20 cm board is recommended because the gripper has to point nearly straight down to pick up a piece. On larger boards it must tilt more to reach the far corners, which risks knocking pieces over.

## Install

```bash
git clone --recurse-submodules YOUR_REPO_URL
cd YOUR_REPO
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

The first install is several gigabytes, because LeRobot includes PyTorch.

If the `SO-ARM100` folder is empty, run `git submodule update --init`.

Check that it works, with no arm connected:

```bash
python so101_ik_test.py reach
```

This prints the gripper tilt needed for each square. The "self collisions" warnings at the start are expected.

## Set up the arm

1. **Clamp the base down.** If it shifts, every measured position shifts too.
2. **Find the USB port:**
   ```bash
   lerobot-find-port
   ```
3. **Calibrate**, if you haven't already. Remember the ID you choose:
   ```bash
   lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=my_follower
   ```
4. **Save the port and ID** for all the scripts in this repo:
   ```bash
   python init.py
   ```
   It lists the ports and calibrations it finds. To skip the prompts, use `python init.py --port /dev/ttyACM0 --id my_follower`. The values go in `robot.json`, which git ignores.
5. **Print the board** at 100% scale ("Actual size"). Check that the 100 mm line really measures 100 mm.
6. **Tape the board down**, centered on the arm, with its near edge 12 cm from the shoulder's rotation axis.

## Safety

- Keep a hand near the power switch, and keep people and objects out of the arm's path.
- Start each run with the arm folded in its rest position.
- The arm goes limp when a command ends, and during `where` and `teach`. Support it so it doesn't fall.
- The script does not check for collisions with pieces, the table or the arm itself.

## Usage

The scripts use the port and ID saved by `init.py`. Add `--port` or `--id` to `so101_ik_test.py` to override them for one run.

| Command | What it does | Moves the arm? |
|---|---|---|
| `reach` | Shows which squares are reachable | No, arm not needed |
| `where` | Prints the tip position as you move the arm by hand | No, arm goes limp |
| `teach` | Records the four corner squares and checks calibration | No, arm goes limp |
| `goto e4` | Moves to a square and reports the error | Yes |
| `pick e2 e4` | Moves one piece to another square, with no pieces nearby | Yes |

Run them in this order the first time:

```bash
python so101_ik_test.py teach
python so101_ik_test.py goto e4
python so101_ik_test.py pick e2 e4
```

`teach` saves the board position to `board.json`, and later commands use it automatically. Run it again whenever the arm or board moves.

By default the arm plays White from its own side: rank 1 is nearest, with the a-file on its left. Add `--black` to flip this, including when you run `teach`.

### Useful options

Distances are in metres.

| Option | Default | Meaning |
|---|---|---|
| `--size` | 0.20 | Width of the 8x8 playing area |
| `--gap` | 0.12 | Shoulder axis to the near edge of the board |
| `--board-z` | 0.0 | Board surface height above the underside of the base |
| `--piece` | 0.015 | Width of the piece where it's gripped |
| `--grasp` | 0.015 | Grip height (the fingertips sit 6 mm lower) |
| `--clear` | 0.06 | How far to lift before moving sideways |
| `--open` / `--close` | 15 / 3 | Gripper positions, 0-100 |
| `--speed` | 25 | Top joint speed, degrees per second |
| `--ignore-taught` | off | Ignore `board.json` and use `--size`, `--gap` and `--board-z` |

Run `python so101_ik_test.py --help` for the full list.

## Measuring accuracy

`goto` reports the error according to the motor encoders. Measure the real miss with a ruler as well, because the encoders can't see slack in the gears or bending in the arm. Test e4, a1, h1, a8 and h8, about five times each.

Rough targets for 25 mm squares:

| Real miss | Meaning |
|---|---|
| Under 3 mm | Good enough for chess |
| 3-6 mm | Fine for single pieces, but likely to bump neighbours |
| Over 6 mm | Recalibrate, and check for loose screws |

A miss that is the same every time can be corrected in software. One that changes between runs is mechanical slack.

## Troubleshooting

- **"Not calibrated under this --id"**: run `python init.py` and choose the ID you calibrated with.
- **"Could not connect on port"**: run `lerobot-find-port`, then `python init.py` to save the right port. If the port is right, you may need permission to use it: `sudo usermod -aG dialout $USER`, then log out and back in.
- **"Out of reach"**: move the board closer, or use a smaller one. The arm doesn't move when this appears.
- **Every square is off in the same direction**: run `teach` again.
- **A finger lands on the piece**: check that `--piece` matches its width.

## Known limits

- The stock gripper fingers are up to about 16 mm thick, so crowded positions will probably need slimmer 3D-printed fingertips.
- `pick` moves one piece and doesn't yet handle captures.

## Credits

- [SO-ARM100 / SO-101](https://github.com/TheRobotStudio/SO-ARM100) by TheRobotStudio: arm design and model files
- [LeRobot](https://github.com/huggingface/lerobot) by Hugging Face: motor control and kinematics
