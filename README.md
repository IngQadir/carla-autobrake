# Forward Collision Warning & Automatic Emergency Braking (CARLA)

[![tests](https://github.com/IngQadir/carla-autobrake/actions/workflows/tests.yml/badge.svg)](https://github.com/IngQadir/carla-autobrake/actions/workflows/tests.yml)
![Python](https://img.shields.io/badge/python-3.7%20%7C%203.10%20%7C%203.11%20%7C%203.12-blue)
![CARLA](https://img.shields.io/badge/CARLA-0.9.14-orange)
![Coverage](https://img.shields.io/badge/coverage-100%25-brightgreen)

A **Forward Collision Warning (FCW)** and **Automatic Emergency Braking (AEB)** function based on
**Time-to-Collision (TTC)** with staged thresholds, running in the [CARLA](https://carla.org) driving simulator.
You drive the car manually; the system warns you and brakes on its own if a collision becomes imminent.

![FCW/AEB demo in CARLA: collision warning, partial braking, full braking](docs/demo.gif)

*Driving on city roads in CARLA: collision warning, partial braking for a car ahead, and full emergency braking for a motorcycle, stopping 1.5 m before it.*

---

## How it works

**Time-to-Collision** is the time left until impact if nothing changes:

```
TTC = distance / closing speed        closing speed = v_ego - v_object
```

If the gap is not shrinking (same speed, object faster, or the car is standing still), TTC is infinite and the
system stays passive.

| Stage | Condition | Action | Driver feedback |
|---|---|---|---|
| `NORMAL` | TTC ≥ 2.6 s | none | – |
| `FCW` | TTC < 2.6 s | none (warning only) | flashing message |
| `PARTIAL_BRAKE` | TTC < 1.6 s | 40 % brake, throttle cut | message + low beep |
| `FULL_BRAKE` | TTC < 0.8 s, or obstacle closer than 2 m | 100 % brake, held until standstill | message + high beep |
| Standstill hold | stopped by `FULL_BRAKE`, obstacle still closer than 4 m | brake stays on, accelerator (W) blocked | "AEB: HOLD" message; pressing W → "ACCELERATOR BLOCKED" + high beep |

Design rules of the state machine:

- **Escalate immediately** – the system jumps straight to the stage the current TTC requires
  (also directly to `FULL_BRAKE` if an obstacle appears late).
- **De-escalate with hysteresis** – a stage is left only when TTC is 0.3 s above its threshold, so the warning
  does not flicker.
- **Hold full braking until standstill**, as in production AEB systems.
- **Standstill hold** – after an AEB stop the brake stays on and the accelerator is blocked while the
  obstacle is still within 4 m. It is released when the obstacle moves away or disappears;
  reversing (`S`) is always possible.
- **Driver can always brake harder**, never weaker: `brake = max(driver, AEB)`.

### Warning sounds

| Situation | Sound |
|---|---|
| `FCW` | none – visual warning only |
| `PARTIAL_BRAKE` | low beep (600 Hz) every 0.5 s |
| `FULL_BRAKE` while moving | high beep (1800 Hz) every 0.25 s |
| Standstill hold, driver presses `W` | fast high beep every 0.2 s + "ACCELERATOR BLOCKED BY AEB!" |

The tones are generated in code (no sound files): Windows' built-in `winsound.Beep` on Windows,
`pygame.mixer` elsewhere. A short low + high test beep plays at start-up, and the console prints which
sound system is used. Set `SOUND = False` in `manual_control_autobrake.py` to mute.

### Sensor

A CARLA obstacle sensor (`sensor.other.obstacle`) mounted in front of the bumper looks **80 m** ahead with a
narrow sweep (0.6 m half width) that stays inside the own lane. 80 m allows a 2.6 s warning even for an
oncoming vehicle at about 30 m/s closing speed. Vehicles passing in the opposite lane are, by design, not
treated as obstacles. AEB can only stop the own car: it cannot prevent a collision if another vehicle keeps
driving into it.

## Architecture

```mermaid
flowchart LR
    S[CARLA obstacle sensor<br/>distance, object actor] --> P[Perception<br/>ego speed, object speed<br/>along ego heading]
    P --> T[compute_ttc]
    T --> M[AebController<br/>state machine]
    M --> A[Arbitration<br/>driver vs. AEB]
    D[Driver input<br/>W/A/S/D] --> A
    A --> V[carla.VehicleControl]
    M --> H[HUD<br/>stage, TTC, speeds]
```

The decision logic (`aeb_logic.py`) is **pure Python with no CARLA dependency**. This keeps the safety-relevant
part small and fully unit-testable, and the simulator script only does sensing, arbitration and display.

## Project structure

```
aeb_logic.py                  TTC calculation + FCW/AEB state machine (no CARLA dependency)
manual_control_autobrake.py   CARLA client: sensors, driver input, arbitration, HUD
tests/test_aeb_logic.py       pytest unit tests (22 tests, 100 % coverage of aeb_logic.py)
.github/workflows/tests.yml   CI: runs the tests on Python 3.10 / 3.11 / 3.12 on every push
docs/demo.gif                 demo recording
```

## Running it

Requirements: CARLA **0.9.14** and the Python version matching your CARLA build
(3.7 for the prebuilt 0.9.14 package). The commands below run in a **WSL (Ubuntu) terminal** on Windows:
CARLA and Python 3.7 are installed on the Windows side and started from WSL with `.exe`.

Before you start:
- Replace `<your-windows-user>` with your Windows user name.
- Run the commands from your home folder (`cd ~`), not from `C:\Windows\System32`, where no folders can be created.
- Steps 4 and 5 each need their **own** terminal tab: do not paste the whole block into one terminal.

```bash
# 0. Clone the repository and point to your CARLA folder (Windows path as seen from WSL)
git clone https://github.com/IngQadir/carla-autobrake.git
CARLA=/mnt/c/Users/<your-windows-user>/Downloads/WindowsNoEditor

# 1. Install the CARLA client and pygame into Windows Python 3.7 (one time only)
cd "$CARLA"
py.exe -3.7 -m pip install PythonAPI/carla/dist/carla-0.9.14-cp37-cp37m-win_amd64.whl pygame numpy
cd -

# 2. Copy the two scripts into CARLA's examples folder
cp carla-autobrake/aeb_logic.py carla-autobrake/manual_control_autobrake.py "$CARLA/PythonAPI/examples/"

# 3. Start the simulator (wait until the city has loaded)
"$CARLA/CarlaUE4.exe" < /dev/null > /dev/null 2>&1 &

# 4. In a second WSL terminal: spawn traffic, so there is something to warn and brake for
cd "$CARLA/PythonAPI/examples"
py.exe -3.7 generate_traffic.py -n 30 -w 10

# 5. In a third WSL terminal: start the FCW/AEB vehicle
cd "$CARLA/PythonAPI/examples"
py.exe -3.7 manual_control_autobrake.py
```

Set `CARLA=...` again in every new terminal. To stop: `ESC` in the pygame window, `Ctrl+C` in the traffic
terminal, then close CARLA.

The console should show `FCW/AEB script, sound version 3` at start-up – if not, an old copy of the script
is running.

**Troubleshooting**

| Problem | Cause / fix |
|---|---|
| `time-out of 10000ms while waiting for the simulator` | CARLA is not ready, or **two CARLA instances** are running and block port 2000. Check with `tasklist \| findstr /I carla` (PowerShell); close all with `taskkill /IM CarlaUE4-Win64-Shipping.exe /F`, then start CARLA **once** and wait until the city is visible. |
| `No module named carla` | Wrong Python – use `py.exe -3.7`. |
| No other vehicles on the road | `generate_traffic.py` (step 4) is not running. |
| No beep | Check the Windows volume; the start-up line `sound: ...` shows which sound system is used. |

| Key | Function |
|---|---|
| `W` | throttle |
| `S` | brake (reverse when stopped) |
| `A` / `D` | steer |
| `SPACE` | handbrake |
| `ESC` / `Q` | quit |

Set `DEBUG = True` in `manual_control_autobrake.py` to print every detected object (type, distance, TTC)
to the console.

## Testing

The decision logic has no CARLA dependency, so the unit tests run with the Linux Python inside WSL:

```bash
cd carla-autobrake
python3 -m venv .venv            # if missing: sudo apt install -y python3-venv
source .venv/bin/activate
pip install pytest pytest-cov
python -m pytest -v --cov=aeb_logic --cov-report=term-missing
```

The tests cover the TTC formula (static and moving objects, not closing, no object), every stage, direct
escalation to full braking, hysteresis, brake hold until standstill, custom thresholds, and a regression test
for bugs found in simulation, and the standstill hold (see below).

## Lessons learned

During the first simulation runs the car locked into `FULL_BRAKE` while standing still. The debug output showed
the obstacle sensor reporting an object at **0.0 m**: it was mounted inside the vehicle's bounding box, and the
logic returned TTC = 0 for zero distance even without any closing speed.
Fixes: sensor moved in front of the bumper and raised, implausible readings and self-hits filtered, and TTC
now checks the closing speed first. A regression test makes sure the bug cannot come back.

A second issue showed up while driving: after an AEB stop the system returned to `NORMAL` (TTC is infinite at
standstill), so pressing `W` drove the car straight into the obstacle. Fix: a standstill hold that keeps full
braking and blocks the accelerator while the obstacle is still close, plus a minimum-gap rule (< 2 m always
means full braking). Regression tests cover both.

## Possible extensions

- Speed-dependent thresholds and brake-jerk limiting
- Radar sensor (`sensor.other.radar`) for direct relative-velocity measurement
- Scenario-based testing with CARLA ScenarioRunner (Euro NCAP CCRs / CCRm car-to-car scenarios)
- Port of the state machine to Embedded C for an ECU target
