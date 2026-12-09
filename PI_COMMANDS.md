# Raspberry Pi 5: every command, in order

Run these on the robot's Pi 5 (64-bit Raspberry Pi OS). They go from a fresh Pi to an autonomous run. Once the Pi is set up, skip to [5. Every session](#5-every-session).

Except for steps 1 and 2, **every command runs from `ball-detection-algo/`**, so the relative paths (`params.json`, `yolo11n_hailo_model/`) resolve.

Hardware on the Pi:

| Part | Connection | Talked to by |
|---|---|---|
| Camera Module 3 Wide | CSI ribbon | `--camera csi` (Picamera2) |
| AI HAT+ 2 (Hailo-10H) | PCIe | `--model yolo11n_hailo_model` |
| ESP32-S3 (drive, 2× MDD10A) | USB, the **USB/OTG** connector | auto-detected (303A:1001), `--port` to override |
| VEX V5 Brain (intake, port 10) | USB, the Brain's micro-USB | auto-detected, `--vex-port` to override |

---

## 1. One-time: system packages and permissions

```bash
sudo apt update && sudo apt full-upgrade
sudo apt install git python3-serial python3-picamera2 dkms hailo-h10-all   # hailo-h10-all, NOT hailo-all
sudo usermod -aG dialout $USER     # serial access to the ESP32 and the VEX Brain
sudo reboot

# after the reboot:
hailortcli fw-control identify     # should report the Hailo-10H
rpicam-hello --list-cameras        # should list an imx708_wide
groups                             # should include dialout
```

## 2. One-time: get the code

```bash
git clone https://github.com/mperteet/golf-ball-picker-robot.git
cd golf-ball-picker-robot/ball-detection-algo
```

## 3. One-time: Python environment

The venv **must** use `--system-site-packages`, because Picamera2, HailoRT and pyserial all come from apt.

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision
.venv/bin/pip install -r requirements-yolo.txt

.venv/bin/python -c "import hailo_platform"   # must succeed
.venv/bin/python -c "import picamera2"        # must succeed
.venv/bin/python -c "import serial"           # must succeed
```

The Hailo model (`yolo11n_hailo_model/`) is already in the repo. It's compiled on the laptop, never on the Pi.

## 4. One-time: the VEX Brain program

You don't load this from the Pi. Open `rpi-vex-protocol/brain/main.py` in **VEXcode V5 (Python)** on a laptop and download it to the Brain. Its first line, `# vex:disable=repl`, must stay first. Start the program on the Brain before running anything below. Its screen shows `Pi motor server ready`.

If the intake motor isn't a green (18:1) cartridge, change `GEARING` in `main.py` before downloading it.

---

## 5. Every session

```bash
cd ~/golf-ball-picker-robot && git pull && cd ball-detection-algo
```

### 5a. Check the camera and the detector

```bash
.venv/bin/python run_webcam.py --camera csi --backend yolo --model yolo11n_hailo_model --no-display
#   the startup line should print hailo=True; Ctrl-C to stop
```

Classical backend instead, which needs a monitor for calibration. `params.json` is per camera and per lighting, so calibrate on the Pi, at the distance the robot sees balls from:

```bash
.venv/bin/python calibrate.py --camera csi                  # writes params.json
.venv/bin/python run_webcam.py --camera csi --params params.json
```

### 5b. Check the drive (wheels OFF the ground)

```bash
.venv/bin/python ../navigation/drive.py forward 30 --seconds 1   # every wheel rolls forward?
.venv/bin/python ../navigation/drive.py turn 30 --seconds 1      # spins right?
.venv/bin/python ../navigation/drive.py stop

# fixes, if needed (then pass the same flags to chase.py):
.venv/bin/python ../navigation/drive.py forward 30 --invert-right     # a whole side backwards
.venv/bin/python ../navigation/drive.py forward 30 --left-motors 3,4 --right-motors 1,2   # sides swapped
```

To find `--min-duty`, put the robot on the floor and step the speed up until it just moves:

```bash
.venv/bin/python ../navigation/drive.py forward 10 --seconds 1
.venv/bin/python ../navigation/drive.py turn 10 --seconds 1
```

### 5c. Check the intake (VEX port 10)

```bash
.venv/bin/python ../rpi-vex-protocol/pi/vex_motor.py list                    # the Brain's serial ports
.venv/bin/python ../rpi-vex-protocol/pi/vex_motor.py spin 10 -60 --seconds 2 # must pull balls IN (chase.py default)
.venv/bin/python ../rpi-vex-protocol/pi/vex_motor.py status 10               # installed should be True
#   spins outward? add --invert-intake to chase.py
```

### 5d. Run the robot

Start slow on the floor. With no monitor (over SSH), add `--no-display`. Press `q` in the window or Ctrl-C to stop. The drive and the intake both stop on any exit.

```bash
# YOLO on the Hailo NPU (primary)
.venv/bin/python ../navigation/chase.py --camera csi --backend yolo --model yolo11n_hailo_model \
    --no-display --max-pct 20 --min-duty 15

# classical fallback
.venv/bin/python ../navigation/chase.py --camera csi --params params.json --no-display --max-pct 20 --min-duty 15

# without the VEX Brain plugged in (no intake)
.venv/bin/python ../navigation/chase.py --camera csi --backend yolo --model yolo11n_hailo_model --no-display --no-intake

# no motors at all: prints wheel and intake commands only
.venv/bin/python ../navigation/chase.py --camera csi --backend yolo --model yolo11n_hailo_model --no-display --dry-run
```

Common tuning flags (the full list is in `chase.py --help`):

| Flag | Default | When to change it |
|---|---|---|
| `--max-pct` | 30 | cap on every wheel command |
| `--min-duty` | 0 | the robot stalls at low speeds |
| `--invert-left` / `--invert-right` | off | a side drives backwards |
| `--invert-intake` | off | the intake spins outward |
| `--intake-pct` | -60 | intake speed; negative = reversed, the "in" direction |
| `--arrive-frac` | 0.90 | where a ball sits in the frame when it's at the robot's front |
| `--collect-pct` / `--collect-s` | 15 / 1.5 | the robot rolls over balls without picking them up: push harder or longer |
| `--intake-hold-s` | 1.5 | the intake stops before the ball reaches the hopper |
| `--approach-pct`, `--search-pct`, `--kp-turn` | 30, 20, 40 | driving speeds and turn gain |

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Permission denied` on `/dev/ttyACM*` | `sudo usermod -aG dialout $USER`, then log out and back in |
| ESP32 not found / write timeouts | plug it in by the **USB/OTG** connector; close any serial monitor on the port |
| `No reply ... Is brain/main.py running?` | start the program on the Brain; check the micro-USB cable |
| `hailo=False` at startup | the venv was made without `--system-site-packages`: delete `.venv` and redo step 3 |
| `--camera 0` finds nothing | the CSI camera is `--camera csi`, not an index |
| Motors stop with `Slow cycle` | detection is too slow: use the Hailo model, or raise `--stale-s` |

## Tests (optional, no hardware needed)

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/python -m pytest tests                                # detector
cd ../navigation && ../ball-detection-algo/.venv/bin/python -m pytest tests   # navigation
```
