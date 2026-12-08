# Scripts

> Tools from a real XLeRobot build, copied as they ran on that rig. They are short and
> commented, but **they are not a package**: paths, servo IDs and dataset names are ours.
> Each entry lists what to change under *Adapt before use*. Read a script before you run it.
>
> This page is generated from [`scripts/catalog.json`](scripts/catalog.json) by
> `python tools/build.py`. Edit the JSON, not this file.

## What "touches" means

| Level | Meaning |
|---|---|
| **No hardware** | No hardware. Safe any time. |
| **Reads only** | Talks to the servos or cameras but moves nothing. |
| **Moves the robot** | Moves part of the robot. Clear the workspace and stay at the stop. |
| **Writes EEPROM** | Writes servo EEPROM. Settings persist across power cycles. |
| **Needs sudo** | Needs sudo and changes system networking. |

## Setup

Most scripts expect the environment described in the guide's
[Stage 1 — Set up the Jetson software](README.md#5-stage-1--set-up-the-jetson-software) section:
a conda env with LeRobot installed with the `feetech` and `dataset` extras, the XLeRobot
source tree at `~/XLeRobot`, and calibration files in the Hugging Face cache. Run them from
the `scripts/` folder so they can import each other.

## Index

**VR teleoperation**  
[`vr_teleop.py`](#vr_teleoppy) · [`head_modes.py`](#head_modespy) · [`vr_extras.py`](#vr_extraspy) · [`teleop_panel.py`](#teleop_panelpy) · [`head_aim.py`](#head_aimpy)

**Servos, buses and hardware health**  
[`check_arms.py`](#check_armspy) · [`check_arms.sh`](#check_armssh) · [`check_record_ports.py`](#check_record_portspy) · [`bus_guard.py`](#bus_guardpy) · [`joint_friction.py`](#joint_frictionpy) · [`set_servo_id.py`](#set_servo_idpy) · [`safe_move_test.py`](#safe_move_testpy) · [`thermal_guard.py`](#thermal_guardpy) · [`head_test.py`](#head_testpy) · [`base_test.py`](#base_testpy) · [`base_watchdog.py`](#base_watchdogpy)

**Calibration and measurement**  
[`gripper_range.py`](#gripper_rangepy) · [`measure_table.py`](#measure_tablepy) · [`arm_kinematics.py`](#arm_kinematicspy) · [`teleop_config.py`](#teleop_configpy)

**Cameras**  
[`identify_cameras.py`](#identify_cameraspy) · [`camera_view.py`](#camera_viewpy) · [`v4l2_depth.py`](#v4l2_depthpy)

**Environment and network**  
[`preflight.py`](#preflightpy) · [`robot_profile.py`](#robot_profilepy) · [`quiet.py`](#quietpy)

**Datasets**  
[`verify_dataset.py`](#verify_datasetpy) · [`clamp_report.py`](#clamp_reportpy) · [`quality_gate.py`](#quality_gatepy) · [`safe_replay.py`](#safe_replaypy)

**Running a policy**  
[`policy_safety.py`](#policy_safetypy)

---

## VR teleoperation

Quest hand poses to arm commands, the head, the base, and tools to see why a motion felt wrong.

### vr_teleop.py

**Touches:** Moves the robot · **Source:** [`scripts/vr_teleop.py`](scripts/vr_teleop.py)

VR teleoperation: XLeVR controller poses to arm commands, with rate limiting, workspace clamping, smoothing, deadman and signal-loss handling. Also drives head and base from the thumbsticks.

**Why it exists.** The practice route where the safety and comfort fixes were developed: anchored mapping, anti-windup, speed-based jump guard, ports found by servo count.

```bash
python vr_teleop.py --auto-ports --scale 0.6 --max-step 0.020 --panel-port 8780
python vr_teleop.py --auto-ports --head-only
python vr_teleop.py --dry-run
```

**Safety.** Both arms power up and go to home at start. Connect the headset first, clear 1 m. Stopping cuts torque and the arms drop.

**Needs:** [`arm_kinematics.py`](#arm_kinematicspy), [`bus_guard.py`](#bus_guardpy), [`head_modes.py`](#head_modespy), [`teleop_config.py`](#teleop_configpy), [`teleop_panel.py`](#teleop_panelpy), [`thermal_guard.py`](#thermal_guardpy), [`vr_extras.py`](#vr_extraspy)

**Adapt before use:**

- Needs XLeVR and its certificate (section 8.1).

**In the guide:** [§8.2](README.md#82-know-which-program-you-are-driving) · [§8.5](README.md#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other)

### head_modes.py

**Touches:** Moves the robot · **Source:** [`scripts/head_modes.py`](scripts/head_modes.py)

Head control modes for teleop: MANUAL (thumbstick), VR_FOLLOW (headset yaw/pitch), WORKSPACE_LOCK (hold still).

**Why it exists.** Turning your head in the headset did nothing; but a head that follows the operator during recording makes the global camera useless. Modes make the choice explicit.

```python
import head_modes   # used by vr_teleop.py
```

**In the guide:** [§8.2](README.md#82-know-which-program-you-are-driving)

### vr_extras.py

**Touches:** Moves the robot · **Source:** [`scripts/vr_extras.py`](scripts/vr_extras.py)

Thumbstick control for the base wheels (left stick) and the head (right stick), written through the port handler the arm already owns.

**Why it exists.** Opening a bus a second time to reach the head or wheels corrupts packets; this reuses the existing handle.

```python
import vr_extras   # used by vr_teleop.py and head_aim.py
```

**Adapt before use:**

- Head IDs 7/8 on the left bus, wheel IDs 7/8/9 on the right bus.

**In the guide:** [§4.3](README.md#43-head-and-wheels)

### teleop_panel.py

**Touches:** Reads only · **Source:** [`scripts/teleop_panel.py`](scripts/teleop_panel.py)

Workspace and head panel on port 8780: shows which limit (table floor, reach, box) is clamping the arm right now, and edits limits.

**Why it exists.** Through a headset the z floor, the reach limit and a tracking dropout all feel identical. The panel shows the same numbers the controller enforces.

```bash
python teleop_panel.py      # standalone, config only
# started automatically by vr_teleop.py --panel-port 8780
```

**Needs:** [`teleop_config.py`](#teleop_configpy)

**In the guide:** [§8.5](README.md#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other)

### head_aim.py

**Touches:** Moves the robot · **Source:** [`scripts/head_aim.py`](scripts/head_aim.py)

Aims the head camera and leaves torque on, without starting teleop; saves and restores named presets.

**Why it exists.** Teleop released the head on exit, so it drooped and the next recording locked in whatever gravity left. The head pose is in every frame.

```bash
python head_aim.py --read
python head_aim.py --pan 2100 --tilt 1950
python head_aim.py --save-preset my-view
python head_aim.py --preset my-view
```

**Needs:** [`bus_guard.py`](#bus_guardpy), [`vr_extras.py`](#vr_extraspy)

**Adapt before use:**

- Presets are saved to configs/head_presets.json.

**In the guide:** [§9](README.md#9-stage-5--record-a-dataset)

---

## Servos, buses and hardware health

Is every servo answering, which bus is which, and is a joint healthy.

### check_arms.py

**Touches:** Reads only · **Source:** [`scripts/check_arms.py`](scripts/check_arms.py)

Ping every servo on every serial port, report which bus is the left and which the right arm, plus voltage, temperature and load.

**Why it exists.** The /dev/ttyACM numbers swap between boots. This identifies each bus by what answers on it, so crossed ports are caught before anything moves.

```bash
python check_arms.py
python check_arms.py --release   # torque off on every joint: HOLD THE ARMS
```

**Exit code.** 0 when every known arm answered on all servos, 1 otherwise, so it can gate other commands.

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- Bus identity is by servo count: 8 = left (arm + head), 9 = right (arm + wheels). Change the counts if your chains differ.
- LEROBOT_PYTHON points at ~/miniconda3/envs/lerobot/bin/python.

**In the guide:** [§6.1](README.md#61-serial-buses-never-trust-the-port-name) · [§6.4](README.md#64-an-arm-droops-and-recovers-over-and-over)

### check_arms.sh

**Touches:** Reads only · **Source:** [`scripts/check_arms.sh`](scripts/check_arms.sh)

Wrapper that activates the conda env and runs check_arms.py.

**Why it exists.** Running the wrong Python (conda base) is the most common reason the check itself fails.

```bash
./check_arms.sh
```

**Needs:** [`check_arms.py`](#check_armspy)

**Adapt before use:**

- Assumes conda at ~/miniconda3 and an env named lerobot.

**In the guide:** [§6.1](README.md#61-serial-buses-never-trust-the-port-name) · [§5.1](README.md#51-environments)

### check_record_ports.py

**Touches:** Reads only · **Source:** [`scripts/check_record_ports.py`](scripts/check_record_ports.py)

Check the --robot.port1 / --robot.port2 you are about to pass to lerobot.record, or print the correct pair for right now.

**Why it exists.** lerobot.record has no port guard. Crossed ports drive the left arm with the right arm's calibration (56 degrees apart at shoulder_lift on our rig).

```bash
python check_record_ports.py --print
python check_record_ports.py --port1 /dev/ttyACM0 --port2 /dev/ttyACM1
```

**Needs:** [`bus_guard.py`](#bus_guardpy), [`check_arms.py`](#check_armspy)

**Adapt before use:**

- Same 8 / 9 servo-count rule as check_arms.py.

**In the guide:** [§6.1](README.md#61-serial-buses-never-trust-the-port-name)

### bus_guard.py

**Touches:** No hardware · **Source:** [`scripts/bus_guard.py`](scripts/bus_guard.py)

Library and CLI that refuses to open a serial bus another process already holds, and names that process.

**Why it exists.** A second program on the bus crashed a recording and dropped both arms onto the table. The check asks the kernel (/proc/<pid>/fd), so it works however the other program was started.

```bash
python bus_guard.py   # who holds which port; exit 1 if anything is held
from bus_guard import require_free_buses
require_free_buses(["/dev/ttyACM0"], who="my_script")
```

**Adapt before use:**

- Linux only (/proc).

**In the guide:** [§6.2](README.md#62-one-program-per-bus)

### joint_friction.py

**Touches:** Moves the robot · **Source:** [`scripts/joint_friction.py`](scripts/joint_friction.py)

Sweep one joint through its range at low torque, record load, current and temperature per angle, and compare the two arms.

**Why it exists.** Turns 'feels stiff' into numbers. High current at low load is friction; spikes at certain angles point to a pinched cable, even resistance to the gearbox.

```bash
python joint_friction.py                   # dry run, moves nothing
python joint_friction.py --go --arm both
python joint_friction.py --go --joint wrist_flex
```

**Safety.** Torque limited, stays near mid-travel, aborts on load, temperature or tracking error. The arm goes limp at the end: support it.

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- Reads calibration from ~/.cache/huggingface/lerobot/calibration/robots/so_follower/<arm>_arm.json.

**In the guide:** [§6.4](README.md#64-an-arm-droops-and-recovers-over-and-over)

### set_servo_id.py

**Touches:** Writes EEPROM · **Source:** [`scripts/set_servo_id.py`](scripts/set_servo_id.py)

Give a new servo its ID. Refuses unless exactly one servo is on the bus.

**Why it exists.** Replacement STS3215s ship as ID 1. Two ID-1 servos on one chain make both unreachable, and you cannot fix it in place.

```bash
python set_servo_id.py --to 3
python set_servo_id.py --to 3 --port /dev/ttyACM2
```

**Safety.** Writes only the ID register. Nothing moves. Recalibrate the arm afterwards.

**In the guide:** [§4.2](README.md#42-servo-ids-and-eeprom)

### safe_move_test.py

**Touches:** Moves the robot · **Source:** [`scripts/safe_move_test.py`](scripts/safe_move_test.py)

Move one joint of one arm in small steps at 30 % torque and log everything to CSV.

**Why it exists.** Lets you check a suspect joint without risking another burnt motor.

```bash
python safe_move_test.py                       # dry run
python safe_move_test.py --go
python safe_move_test.py --go --joint elbow_flex --amplitude 60
```

**Safety.** Sets the goal to the current position before enabling torque, gives up on heat, load or lack of progress. The arm falls when torque is released: hold it.

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- CALIBRATION points at so_follower/left_arm.json.

**In the guide:** [§6.5](README.md#65-heat)

### thermal_guard.py

**Touches:** Reads only · **Source:** [`scripts/thermal_guard.py`](scripts/thermal_guard.py)

Library: sample one servo temperature per control tick, round-robin, and report servos over a threshold below the servo's own 70 C cut-out.

**Why it exists.** The first sign of our failing gearbox was the arm falling. Nothing in the control loop looked at temperature.

```python
guard = ThermalGuard(arms)
hot = guard.poll()   # once per control tick
```

**Adapt before use:**

- Import it into your own teleop loop; it expects arm objects with a bus to read from.

**In the guide:** [§6.5](README.md#65-heat)

### head_test.py

**Touches:** Writes EEPROM · **Source:** [`scripts/head_test.py`](scripts/head_test.py)

Find the head pan/tilt range with torque off (you turn it by hand), then optionally set centre, limits and position mode.

**Why it exists.** Head servos shipped in velocity mode with no limits: pan would wind the camera cable round the mount, tilt would stall on its stop.

```bash
python head_test.py                # passive, torque off
python head_test.py --drive        # gentle move inside the measured range
python head_test.py --configure    # writes EEPROM
python head_test.py --recentre
```

**Safety.** Default mode never energises the servos. --configure writes EEPROM; see the Lock register note in the guide.

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- Head servos are IDs 7 (pan) and 8 (tilt) on the left bus.

**In the guide:** [§4.3](README.md#43-head-and-wheels) · [§4.2](README.md#42-servo-ids-and-eeprom)

### base_test.py

**Touches:** Moves the robot · **Source:** [`scripts/base_test.py`](scripts/base_test.py)

Drive the 3-omni-wheel base for 1.5 s per move at 0.05 m/s to verify directions, or spin one wheel at a time to map IDs to wheels.

**Why it exists.** Our wheel order was not LeKiwi's default. A wrong order turns 'forward' into a spin, which you want to find with the wheels in the air.

```bash
python base_test.py                 # dry run
python base_test.py --identify
python base_test.py --go
python base_test.py --go --only forward
```

**Safety.** Speed hard-capped; asks you to confirm the wheels are lifted.

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- WHEEL_MOUNT_DEG and WHEELS hold our measured mapping (ID 7 front-right, 8 front-left, 9 back).

**In the guide:** [§4.3](README.md#43-head-and-wheels)

### base_watchdog.py

**Touches:** Reads only · **Source:** [`scripts/base_watchdog.py`](scripts/base_watchdog.py)

Separate process that zeroes the wheels when the teleop process dies without cleaning up.

**Why it exists.** Wheel velocity is latched in the servo. After a crash or kill -9 the base kept rolling.

```bash
setsid python base_watchdog.py > /tmp/base_watchdog.log 2>&1 &
python base_watchdog.py --once   # stop the wheels now
```

**Needs:** [`bus_guard.py`](#bus_guardpy)

**Adapt before use:**

- Watches for a process named vr_teleop and its heartbeat file. Point it at your own teleop process.

**In the guide:** [§14.4](README.md#144-the-base)

---

## Calibration and measurement

Turn guesses into numbers: gripper travel, table height, kinematics.

### gripper_range.py

**Touches:** Moves the robot · **Source:** [`scripts/gripper_range.py`](scripts/gripper_range.py)

Command the gripper to a series of angles and read back where the jaw actually ends up.

**Why it exists.** Upstream's hardcoded open/close values used a third of our jaw's travel, and 'closed' stopped half open. Redo after any gripper change.

```bash
python gripper_range.py --arm right
python gripper_range.py --arm right --read-only
```

**Safety.** Moves the gripper joint only.

**Needs:** [`check_record_ports.py`](#check_record_portspy), [`quiet.py`](#quietpy)

**Adapt before use:**

- Calibration file robots/xlerobot/xlerobot_arms_only.json; LEROBOT_PYTHON path.

**In the guide:** [§8.6](README.md#86-gripper) · [§13](README.md#13-when-you-change-the-hardware-later)

### measure_table.py

**Touches:** Reads only · **Source:** [`scripts/measure_table.py`](scripts/measure_table.py)

Torque off, you rest the gripper tip on the table by hand, it reads the joints and computes the table height in the arm's own frame.

**Why it exists.** Driving down until the table stops you makes a position-mode servo push into it. Measuring by hand gives the real floor for the workspace limit.

```bash
python measure_table.py --arm left --port /dev/ttyACM1
python measure_table.py --arm right --port <port> --pivot   # measure gripper length
```

**Safety.** Never enables torque. Not while teleop runs.

**Needs:** [`arm_kinematics.py`](#arm_kinematicspy), [`bus_guard.py`](#bus_guardpy), [`teleop_config.py`](#teleop_configpy)

**Adapt before use:**

- Expects ~/XLeRobot/software/src (for SO101Kinematics) and so_follower calibration files. Redo after any gripper change.

**In the guide:** [§7.2](README.md#72-table-calibration) · [§13](README.md#13-when-you-change-the-hardware-later)

### arm_kinematics.py

**Touches:** No hardware · **Source:** [`scripts/arm_kinematics.py`](scripts/arm_kinematics.py)

One consistent joint-to-Cartesian mapping for the SO-101, with a round-trip self-test.

**Why it exists.** Upstream SO101Kinematics FK and IK are not inverses: the elbow comes back with the opposite sign plus 32.35 degrees, up to 196 mm of error. Every FK-based number was wrong.

```bash
python arm_kinematics.py   # self-test over the workspace
```

**Adapt before use:**

- Imports SO101Kinematics from the XLeRobot source tree.

**In the guide:** [§7.3](README.md#73-kinematics-check-before-you-trust-any-cartesian-number)

### teleop_config.py

**Touches:** No hardware · **Source:** [`scripts/teleop_config.py`](scripts/teleop_config.py)

Load and safely write back the workspace envelope in configs/teleop_safety.yaml, with hard bounds a config file cannot exceed.

**Why it exists.** A typo like 2.35 instead of 0.235 must not produce an arm that drives into its own stop. Broken config falls back to the safe default.

```bash
python teleop_config.py   # print the effective envelope and any warnings
```

**Adapt before use:**

- Reads ../configs/teleop_safety.yaml. The numbers in it are for our table and arms.

**In the guide:** [§7.2](README.md#72-table-calibration) · [§8.5](README.md#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other)

---

## Cameras

Which device is which camera, and reading the depth stream.

### identify_cameras.py

**Touches:** Moves the robot · **Source:** [`scripts/identify_cameras.py`](scripts/identify_cameras.py)

Rotate one wrist_roll about 15 degrees and see which camera image changes, to tell left and right wrist cameras apart.

**Why it exists.** Both wrist cameras report the same USB serial, so udev cannot tell them apart. Guessing from what is in frame is unreliable.

```bash
python identify_cameras.py
python identify_cameras.py --arm right --degrees 20
```

**Safety.** One joint, about 15 degrees, restored afterwards.

**Adapt before use:**

- LEROBOT_PY defaults to ~/miniconda3/envs/lerobot/bin/python; set XLEROBOT_PY to use another env.
- _BYPATH holds the Jetson's USB controller path (platform-3610000.usb).

**In the guide:** [§6.3](README.md#63-cameras)

### camera_view.py

**Touches:** Reads only · **Source:** [`scripts/camera_view.py`](scripts/camera_view.py)

Show all cameras in one Tk window, depth colourised; or list what is plugged in.

**Why it exists.** opencv-python-headless (a LeRobot dependency) has no GUI, so cv2.imshow does not work.

```bash
python camera_view.py
python camera_view.py --list
python camera_view.py --only depth
```

**Safety.** Holds every camera while open: close it before recording.

**Needs:** [`v4l2_depth.py`](#v4l2_depthpy)

**Adapt before use:**

- Camera map uses our /dev/v4l/by-path ports.

**In the guide:** [§6.3](README.md#63-cameras)

### v4l2_depth.py

**Touches:** Reads only · **Source:** [`scripts/v4l2_depth.py`](scripts/v4l2_depth.py)

Read the Orbbec Gemini 335 Z16 depth stream with raw V4L2 ioctl and mmap. ctypes and numpy only.

**Why it exists.** OpenCV refuses to open a node that offers only a 16-bit format, and no vendor SDK is needed.

```bash
python v4l2_depth.py
from v4l2_depth import DepthCamera
with DepthCamera("/dev/video4") as cam:
    frame = cam.read()   # uint16 millimetres
```

**Adapt before use:**

- The depth node number varies; find it with v4l2-ctl --list-devices.

**In the guide:** [§6.3](README.md#63-cameras)

---

## Environment and network

Is this machine ready, are the control routes configured alike, does the hotspot work.

### preflight.py

**Touches:** No hardware · **Source:** [`scripts/preflight.py`](scripts/preflight.py)

Before a session: check Python, packages, serial-port permissions, calibration files, XLeVR install and disk space. Touches no hardware.

**Why it exists.** Most lost sessions started with an environment problem that only showed up once the arms were powered.

```bash
python preflight.py
```

**Exit code.** 0 with no FAIL, 1 otherwise. WARNs are allowed.

**Adapt before use:**

- Looks for ~/XLeRobot/XLeVR and the HF calibration cache.

**In the guide:** [§9](README.md#9-stage-5--record-a-dataset) · [§5.1](README.md#51-environments)

### robot_profile.py

**Touches:** No hardware · **Source:** [`scripts/robot_profile.py`](scripts/robot_profile.py)

Single definition of robot id, use_degrees and max_relative_target, checked against both control routes.

**Why it exists.** Teleop ran in degrees while recording ran in normalised units, and recording had no motion cap. That is how a re-home struck a bystander.

```bash
python robot_profile.py   # exit 1 if the routes disagree
```

**Adapt before use:**

- ROBOT_ID, USE_DEGREES and MAX_RELATIVE_TARGET are ours. The route checks name our scripts.

**In the guide:** [§9.4](README.md#94-units) · [§14.1](README.md#141-the-incident)

### quiet.py

**Touches:** No hardware · **Source:** [`scripts/quiet.py`](scripts/quiet.py)

Import first to silence the torchcodec fallback warning LeRobot prints on every command on this Jetson.

**Why it exists.** torchcodec needs CUDA 13 libraries the Jetson does not have; pyav is the working fallback. Constant warnings train people to skip warnings.

```python
import quiet  # noqa: F401
```

**In the guide:** [§5.2](README.md#52-lerobot-and-xlerobot-quirks-in-the-version-we-used)

---

## Datasets

Is a recording usable, and is it any good.

### verify_dataset.py

**Touches:** No hardware · **Source:** [`scripts/verify_dataset.py`](scripts/verify_dataset.py)

Open a dataset the way training would and say exactly what is wrong: missing parquet footer, frame count mismatch, missing metadata, arms that never moved.

**Why it exists.** A killed recording leaves a folder that looks complete. One also passed every check while the arms had not moved at all.

```bash
python verify_dataset.py --repo-id <user>/<dataset>
python verify_dataset.py --all --json
```

**Needs:** [`quiet.py`](#quietpy)

**Adapt before use:**

- Reads the HF cache under ~/.cache/huggingface/lerobot; LEROBOT_PYTHON path.

**In the guide:** [§10.1](README.md#101-a-dataset-that-looks-complete-and-is-not)

### clamp_report.py

**Touches:** No hardware · **Source:** [`scripts/clamp_report.py`](scripts/clamp_report.py)

From a recording log, how many frames were clamped by the workspace envelope, where, and where to place the object so they are not.

**Why it exists.** Above 10 % clamped, an episode teaches the policy to push into a limit. The per-event percentage scrolls past unseen inside a headset.

```bash
python clamp_report.py
python clamp_report.py --log <record.log>
python clamp_report.py --envelope
```

**Needs:** [`teleop_config.py`](#teleop_configpy)

**Adapt before use:**

- Looks for logs named /tmp/robot_job_record-*.log (our dashboard's naming) and parses our clamp log lines.

**In the guide:** [§10.2](README.md#102-what-quietly-ruins-a-dataset) · [§8.5](README.md#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other)

### quality_gate.py

**Touches:** No hardware · **Source:** [`scripts/quality_gate.py`](scripts/quality_gate.py)

Check the last N episodes while you are still recording, report problems and pause on severe ones. Never edits data.

**Why it exists.** Checking after a full batch meant problems were found only when the whole batch was already wasted.

```bash
python quality_gate.py
python quality_gate.py --root <dataset dir> --window 10
```

**Adapt before use:**

- Defaults to the newest dataset in the HF cache and our log naming.

**In the guide:** [§9.6](README.md#96-every-10-episodes-stop-and-look)

### safe_replay.py

**Touches:** Moves the robot · **Source:** [`scripts/safe_replay.py`](scripts/safe_replay.py)

Replay a recorded episode on the robot at a fraction of recorded speed, open loop, interruptible.

**Why it exists.** lerobot-replay does not support xlerobot. Replaying an episode through the same pipeline is also the cleanest test of whether a policy failure is geometry or learning.

```bash
python safe_replay.py --root <dataset dir>             # analyse only
python safe_replay.py --root <dataset dir> --go --speed 0.1
python safe_replay.py --root <dataset dir> --go --episode 3 --approach
```

**Safety.** Refuses one-arm replay of a two-arm episode unless forced, caps per-tick steps and the starting gap. It cannot see obstacles.

**Adapt before use:**

- --calib-id defaults to xlerobot_arms_only; pass your calibration id.
- Pass --root or --repo-id for your dataset.

**In the guide:** [§12.4](README.md#124-replay-a-demonstration-before-blaming-the-model)

---

## Running a policy

Keep a learned policy inside safe limits on the real robot.

### policy_safety.py

**Touches:** No hardware · **Source:** [`scripts/policy_safety.py`](scripts/policy_safety.py)

Safety wrapper between a policy and the motors: reject NaN/inf/absurd values, mask base and head, clamp to calibrated limits and the workspace via FK, cap steps, reject stale inferences. Has a self-test.

**Why it exists.** A policy emits joint targets and never passes through the teleop Cartesian clamps, and in degrees mode the bus has no position bound. This is the only line of defence.

```python
from policy_safety import PolicySafetyFilter
python policy_safety.py --measure-steps <dataset dir>   # derive per-joint step caps from your own demonstrations
```

**Needs:** [`arm_kinematics.py`](#arm_kinematicspy), [`teleop_config.py`](#teleop_configpy)

**Adapt before use:**

- CALIB names the calibration file to read joint limits from.
- MEASURED_STEP_CAP_DEG holds step caps measured on our demonstrations; re-measure yours with --measure-steps.

**In the guide:** [§12.2](README.md#122-the-safety-layer-between-model-and-servos) · [§12.6](README.md#126-inference-on-the-jetson)
