# navigation — drive the robot to golf balls

Closes the loop between the ball detector ([`../ball-detection-algo/`](../ball-detection-algo/)) and the drive motors. It finds a ball, turns to face it, drives at it with the intake running, and pushes onto it so the intake collects it. Then it looks for the next one. This is the scan → navigate → collect part of the operating cycle, built for the prototype: a 4-motor tank drive, a VEX intake motor, and a forward-facing, down-tilted Pi Camera Module 3 Wide.

The prototype is a hybrid. The four drive motors run on **two Cytron MDD10A boards driven by an ESP32-S3**, which takes motor commands from the Pi over USB serial. That is the only drive this loop supports. The **intake is a VEX V5 motor on port 10**, run by the VEX V5 Brain ([`../rpi-vex-protocol/`](../rpi-vex-protocol/)), which the Pi also commands over USB serial.

| File | Role |
|---|---|
| `controller.py` | **Pure logic.** `ChaseController.update(detections, w, h, now)` returns left/right wheel % and whether the intake should run. It does no I/O and takes the time as an argument, so it is fully unit-tested. Every knob is in `ChaseConfig`. |
| `esp32.py` | `ESP32Drive` turns (left %, right %) into the ESP32 firmware's 4-motor serial frames, streams them at 10 Hz, and has its own watchdog. |
| `drive.py` | The shared drive flags and `open_drive()`, which returns `ESP32Drive`, or `DryRunDrive` (prints instead) with `--dry-run`. Also a CLI for checking motor directions. |
| `intake.py` | `VexIntake` turns the intake on/off through the VEX Brain (`SPIN`/`STOP` on port 10). It has its own sender thread and watchdog. `DryRunIntake` prints instead, and `NullIntake` (`--no-intake`) does nothing. |
| `chase.py` | The runnable loop: camera → detector (either backend) → controller → drive + intake. |

## Drive hardware (ESP32-S3 + MDD10A)

The Pi doesn't touch the motor pins. An ESP32-S3 runs Brent's [esp32-pwm](https://git.sparksoftdesign.com/brent/esp32-pwm) firmware, which owns the PWM and DIR lines of both MDD10A boards and takes commands over its **native USB** port (the connector labelled USB/OTG, USB ID `303A:1001`, `/dev/ttyACM*` on the Pi). Build, flash and wire it from that repo's README. The wiring, from there:

| Motor | MDD10A | Channel | PWM | DIR |
|---|---|---|---|---|
| 1 | Board 1 | M1 | GPIO4 | GPIO5 |
| 2 | Board 1 | M2 | GPIO6 | GPIO7 |
| 3 | Board 2 | M1 | GPIO8 | GPIO9 |
| 4 | Board 2 | M2 | GPIO10 | GPIO11 |

**Keep each board's channels jumpered** (PWM1 to PWM2, DIR1 to DIR2), as before: board 1 drives the left side and board 2 the right. With the jumpers on, **wire only the M1 pair of each board**: GPIO4 and GPIO5 to board 1, GPIO8 and GPIO9 to board 2. Leave GPIO6, 7, 10 and 11 unconnected. On jumpered inputs a second ESP32 pin would drive the same line as the first, and the two outputs would fight whenever they differ. The driver sends both motors on a side the same command anyway, so motors 2 and 4 mirror 1 and 3.

`--left-motors` and `--right-motors` (default `1,2` and `3,4`) pick the boards, and `--invert-left`/`--invert-right` flip a whole side. One wheel on a side backwards still means swapping its leads at the MDD10A terminals, since both channels share one DIR line. ESP32 GND connects to the signal GND of both boards, with one 10 kΩ pull-down per board's PWM line, and the motor rail stays separate.

The firmware runs 20 kHz sign-magnitude PWM at 7-bit resolution (127 steps). When a motor changes direction, it holds that motor at zero for 250 ms before it flips DIR, so every reversal costs a quarter second of dead time.

### One-time Pi setup

1. pyserial ships with Raspberry Pi OS (`sudo apt install python3-serial`). The venv sees it through `--system-site-packages`. Don't add it to the requirements files.
2. The user needs to be in the `dialout` group (`sudo usermod -aG dialout $USER`, then log in again).
3. Plug the ESP32 in by its **USB/OTG** connector. The driver auto-detects it by USB ID, so the VEX Brain's `/dev/ttyACM*` ports don't get in the way. If there's more than one ESP32, pick one with `--port`. Close any serial monitor on the port first: the driver opens it exclusively.

## Intake (VEX V5 Brain, port 10)

The intake motor plugs into **port 10** of the VEX V5 Brain. The Brain runs [`../rpi-vex-protocol/brain/main.py`](../rpi-vex-protocol/brain/main.py), and the Pi talks to it over the Brain's micro-USB port with [`vex_motor.py`](../rpi-vex-protocol/pi/vex_motor.py). The Brain is auto-detected by its USB vendor ID, so it never clashes with the ESP32. If you need to pick it, use `--vex-port`. The ESP32's flag is `--port`.

| Flag | Default | Meaning |
|---|---|---|
| `--intake-port N` | 10 | V5 smart port of the intake motor |
| `--intake-pct PCT` | -60 | intake speed, in % of the motor cartridge's max. Negative = reversed, which is "in" on this robot |
| `--invert-intake` | off | spin the other way |
| `--vex-port DEV` | auto | the Brain's USB user serial device |
| `--no-intake` | off | run without the Brain (no intake) |

Check the direction before running `chase.py`. The intake must pull balls in:

```bash
python3 ../rpi-vex-protocol/pi/vex_motor.py spin 10 -60 --seconds 2
```

`brain/main.py` sets every motor to the green 18:1 cartridge (`GEARING`). With a blue or red cartridge in the intake, change `GEARING`, or `--intake-pct` won't mean what it says.

**Safety:** the Brain stops every motor after 500 ms without a command. `VexBrain`'s own heartbeat is off here. `VexIntake`'s sender thread re-sends the `SPIN` (or a `PING` while off) every 0.2 s, and it turns the intake off if `chase.py` stops calling it for `--watchdog-s`. So a hung loop can't leave the intake running. Exiting stops every Brain motor.

## Behaviour

The camera is fixed and tilted at the ground, so **the lower a ball's bottom edge sits in the frame, the closer it is**. The controller always chases the ball lowest in the frame, and it keeps chasing that ball while it stays in view.

| State | When | Does |
|---|---|---|
| `SEARCH` | no ball in view for `lost_timeout_s` | turns in place toward where a ball was last seen, in pulses (`search_turn_s` on, `search_pause_s` still) so the detector gets sharp frames |
| `ALIGN` | ball off-center by more than `align_tol` | turns in place (`kp_turn` × error, at least `min_turn_pct`) until within `approach_tol` |
| `APPROACH` | ball roughly ahead | drives forward with steering, and slows from `approach_pct` to `min_approach_pct` once the ball passes `slow_frac` |
| `COLLECT` | ball bottom ≥ `arrive_frac`, or lost while ≥ `blind_frac` (it slid under the camera) | drives straight ahead at `collect_pct` for `collect_s` so the intake swallows it, then goes back to `SEARCH`. A missed ball is still in view, so it gets chased and collected again. |

The **intake runs only near a ball**: in `APPROACH` and `COLLECT`, and for `intake_hold_s` after leaving them. So a brief `ALIGN` correction mid-approach doesn't stop it, and a ball still rolling in gets pulled all the way into the hopper. It's off while searching and while aligning to a newly spotted ball.

`max_pct` (default 30) caps every wheel command. Both wheels scale together, so the cap never changes the turn rate.

## Running

Run from `ball-detection-algo/` so relative paths (`params.json`, `yolo11n.pt`, `yolo11n_hailo_model/`) resolve the same way they do for `run_webcam.py`. The detector flags are identical to `run_webcam.py`'s.

```bash
cd ball-detection-algo

# 1. Laptop, no hardware: watch the overlay and the printed wheel commands
.venv/bin/python ../navigation/chase.py --camera 1 --dry-run

# 2. On the Pi, WHEELS OFF THE GROUND: check every wheel rolls forward, then spins right
.venv/bin/python ../navigation/drive.py forward 30 --seconds 1
.venv/bin/python ../navigation/drive.py turn 30 --seconds 1
#    a whole side backwards? flip it in software:
.venv/bin/python ../navigation/drive.py forward 30 --invert-right
#    one wheel on a side backwards? swap that motor's leads at the MDD10A terminals
#    the sides swapped? --left-motors 3,4 --right-motors 1,2

# 3. On the floor, slow first
.venv/bin/python ../navigation/chase.py --camera csi --params params.json --max-pct 20 --min-duty 15
.venv/bin/python ../navigation/chase.py --camera csi --backend yolo --model yolo11n_hailo_model --no-display
```

Every `ChaseConfig` field is a flag (`--kp-turn`, `--arrive-frac`, ...; see `--help`). The overlay draws the `blind_frac` line in orange and the `arrive_frac` line in red, and shows `INTAKE` while the intake runs. Tune those two lines to the real camera tilt: `arrive_frac` should be where a ball sits when it is right at the robot's front. Then tune `collect_pct` and `collect_s` so the push carries the ball fully into the intake. If the robot passes over balls without picking them up, push longer.

**Tune the speeds for the MDD10A.** A VEX `spin(pct)` was closed-loop velocity. An MDD10A duty is open-loop voltage, so the same percent gives a different speed, and low values may not overcome friction. `--min-duty PCT` sets the duty for the smallest nonzero command: commands from 1 to 100% map onto `PCT`..100% duty, and 0 still brakes. To find it, put the robot on the floor and step `drive.py forward N` and `drive.py turn N` up from low values until the robot just moves. Turning in place usually needs more. Set `--min-duty` a little below the lower of the two values, then retune `min_turn_pct`, `min_approach_pct`, `search_pct` and `kp_turn`. Pass the same `--min-duty`, invert and side flags to `chase.py`.

The ESP32 drive and the VEX intake need pyserial (see setup above). `--dry-run` needs nothing beyond the detector's requirements.

**Safety:** the drive motors and the intake stop on any normal exit (`q`, Ctrl-C, `kill`/SIGTERM, or a Python exception), on a dropped frame, and whenever one camera + detect cycle takes longer than `--stale-s` (0.5 s), because a frame that old is too stale to steer by.

The ESP32 firmware zeroes every motor if it gets no valid frame for **1 s**, so a `kill -9`, a crash of Python itself or a pulled USB cable stops the robot within a second. That means the firmware has to be fed: the driver's sender thread repeats the current command at 10 Hz. On its own that would keep a hung control loop's last command alive, so the driver also:
- sends a stop frame as soon as it opens, and again on close;
- stops motors that haven't had a command for `--watchdog-s` (1.0 s), which catches a hung loop. It can't be 0;
- raises on the next command if the USB link fails, which stops `chase.py`.

`drive.py stop` sends one stop frame. To cut power outright, use a switch on the motor supply.

## Tests

```bash
cd navigation && ../ball-detection-algo/.venv/bin/python -m pytest tests
```

No camera, ESP32 or pyserial needed. The frame encoder is checked against the firmware README's example frames, and the driver is tested against a fake serial link.
