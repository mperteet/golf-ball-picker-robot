# navigation — drive the robot to golf balls

Closes the loop between the ball detector ([`../ball-detection-algo/`](../ball-detection-algo/)) and the drive motors. It finds a ball, turns to face it, drives up to it and stops. Once the ball is picked up, it looks for the next one. This is the scan → navigate step of the operating cycle, built for the prototype: a 4-motor tank drive with no intake and a forward-facing, down-tilted Pi Camera Module 3 Wide.

The prototype is a hybrid. The four drive motors run on **two Cytron MDD10A boards driven straight from the Pi's GPIO**, and that is the only drive this loop supports. The VEX V5 Brain ([`../rpi-vex-protocol/`](../rpi-vex-protocol/)) still runs the other motors, but not the drive.

| File | Role |
|---|---|
| `controller.py` | **Pure logic.** `ChaseController.update(detections, w, h, now)` returns left/right wheel %. It does no I/O and takes the time as an argument, so it is fully unit-tested. Every knob is in `ChaseConfig`. |
| `mdd10a.py` | `MDD10ADrive` turns (left %, right %) into hardware PWM duty + DIR levels on the two MDD10A boards, with its own watchdog. |
| `drive.py` | The shared drive flags and `open_drive()`, which returns `MDD10ADrive`, or `DryRunDrive` (prints instead) with `--dry-run`. Also a CLI for checking motor directions. |
| `chase.py` | The runnable loop: camera → detector (either backend) → controller → drive. |

## Drive hardware (MDD10A)

Each MDD10A drives one side. Its two channels are jumpered together (PWM1 to PWM2, DIR1 to DIR2), so each side is one PWM line and one DIR line. Everything sits on the even-numbered header row, which passes up through the AI HAT's stacking header:

| Side | PWM (hardware) | GND | DIR |
|---|---|---|---|
| Left | GPIO18, pin 12 (PWM0 ch 2) | pin 14 | GPIO23, pin 16 |
| Right | GPIO12, pin 32 (PWM0 ch 0) | pin 34 | GPIO16, pin 36 |

The drive is sign-magnitude: DIR picks the direction and PWM duty sets the speed, at 20 kHz by default. Duty 0 brakes. When the direction changes, the driver drops the duty to 0 before flipping DIR. The motor power rail stays separate from the Pi's, but **the MDD10A GND pins must connect to Pi GND**. Put a 10 kΩ pull-down from each PWM line to GND so the motors stay off while the Pi boots.

The pins are flags (`--left-pwm`, `--left-dir`, `--right-pwm`, `--right-dir`). PWM pins must be one of the Pi 5's hardware-PWM GPIOs: 12, 13, 18 or 19.

### One-time Pi setup

1. Enable hardware PWM on GPIO12 and GPIO18 in `/boot/firmware/config.txt`, then reboot. This isn't the overlay's default 18/19 pair, so name both pins:

   ```
   dtoverlay=pwm-2chan,pin=12,func=4,pin2=18,func2=3
   ```

2. Check that it took:
   - `pinctrl get 12,18` must show `PWM0_CHAN0` and `PWM0_CHAN2`. If it doesn't, the `func` values are wrong for your firmware. `sudo pinctrl set 12 a0` and `sudo pinctrl set 18 a3` set the functions by hand until the next reboot.
   - `ls /sys/class/pwm` shows the PWM chips. The default is `pwmchip0`; pass `--pwm-chip N` if PWM0 shows up under another number. The fan's PWM is also on the RP1, and the driver reports a busy channel if you point it at the wrong chip.
3. The user needs to be in the `gpio` group (`sudo usermod -aG gpio $USER`, then log in again). Raspberry Pi OS does this for the first user.
4. DIR pins go through gpiozero, which ships with Raspberry Pi OS. The venv sees it through `--system-site-packages`. Don't add it to the requirements files.

## Behaviour

The camera is fixed and tilted at the ground, so **the lower a ball's bottom edge sits in the frame, the closer it is**. The controller always chases the ball lowest in the frame, and it keeps chasing that ball while it stays in view.

| State | When | Does |
|---|---|---|
| `SEARCH` | no ball in view for `lost_timeout_s` | turns in place toward where a ball was last seen, in pulses (`search_turn_s` on, `search_pause_s` still) so the detector gets sharp frames |
| `ALIGN` | ball off-center by more than `align_tol` | turns in place (`kp_turn` × error, at least `min_turn_pct`) until within `approach_tol` |
| `APPROACH` | ball roughly ahead | drives forward with steering, and slows from `approach_pct` to `min_approach_pct` once the ball passes `slow_frac` |
| `ARRIVED` | ball bottom ≥ `arrive_frac`, or lost while ≥ `blind_frac` (it slid under the camera) | stops and holds until no close ball has been seen for `cooldown_s`, then goes back to `SEARCH` |

`max_pct` (default 30) caps every wheel command. Both wheels scale together, so the cap never changes the turn rate.

## Running

Run from `ball-detection-algo/` so relative paths (`params.json`, `yolo11n.pt`, `yolo11n_hailo_model/`) resolve the same way they do for `run_webcam.py`. The detector flags are identical to `run_webcam.py`'s.

```bash
cd ball-detection-algo

# 1. Laptop, no Brain: watch the overlay and the printed wheel commands
.venv/bin/python ../navigation/chase.py --camera 1 --dry-run

# 2. On the Pi, WHEELS OFF THE GROUND: check every wheel rolls forward, then spins right
.venv/bin/python ../navigation/drive.py forward 30 --seconds 1
.venv/bin/python ../navigation/drive.py turn 30 --seconds 1
#    a whole side backwards? flip it in software:
.venv/bin/python ../navigation/drive.py forward 30 --invert-right
#    one wheel on a side backwards? swap that motor's leads at the MDD10A terminals
#    (both channels share one DIR line, so software can't fix a single motor)

# 3. On the floor, slow first
.venv/bin/python ../navigation/chase.py --camera csi --params params.json --max-pct 20 --min-duty 15
.venv/bin/python ../navigation/chase.py --camera csi --backend yolo --model yolo11n_hailo_model --no-display
```

Every `ChaseConfig` field is a flag (`--kp-turn`, `--arrive-frac`, ...; see `--help`). The overlay draws the `blind_frac` line in orange and the `arrive_frac` line in red. Tune those two lines to the real camera tilt: `arrive_frac` should be where a ball sits when it is right at the robot's front.

**Tune the speeds for the MDD10A.** A VEX `spin(pct)` was closed-loop velocity. An MDD10A duty is open-loop voltage, so the same percent gives a different speed, and low values may not overcome friction. `--min-duty PCT` sets the duty for the smallest nonzero command: commands from 1 to 100% map onto `PCT`..100% duty, and 0 still brakes. To find it, put the robot on the floor and step `drive.py forward N` and `drive.py turn N` up from low values until the robot just moves. Turning in place usually needs more. Set `--min-duty` a little below the lower of the two values, then retune `min_turn_pct`, `min_approach_pct`, `search_pct` and `kp_turn`. Pass the same `--min-duty` to `chase.py`.

The MDD10A drive needs gpiozero (see setup above). `--dry-run` needs nothing beyond the detector's requirements.

**Safety:** the motors stop on any normal exit (`q`, Ctrl-C, `kill`/SIGTERM, or a Python exception), on a dropped frame, and whenever one camera + detect cycle takes longer than `--stale-s` (0.5 s), because a frame that old is too stale to steer by.

The MDD10A drive has no Brain watchdog behind it, and **Linux hardware PWM keeps running after the process that set it dies**. So the driver:
- zeroes the PWM as soon as it opens, which clears a duty left by an earlier crash;
- runs a watchdog thread that stops motors which haven't had a command for `--watchdog-s` (1.0 s), which catches a hung loop;
- stops on interpreter exit.

A `kill -9`, or a hard crash of Python itself, still leaves the motors running at their last speed. Stop them with `.venv/bin/python ../navigation/drive.py stop`, or by cutting motor power. The Brain's 500 ms watchdog only covers the VEX motors, not the drive.

## Tests

```bash
cd navigation && ../ball-detection-algo/.venv/bin/python -m pytest tests
```

No camera, MDD10A or gpiozero needed. The sysfs PWM code is tested against a fake `/sys/class/pwm` tree.
