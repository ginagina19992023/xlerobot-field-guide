# XLeRobot Field Guide — from a box of parts to a model that runs

**[Open the dashboard](https://ginagina19992023.github.io/xlerobot-field-guide/)** — the workflow as sticky notes, a searchable symptom board, script notes, tickable checklists · **[Scripts](SCRIPTS.md)** · [Build your own control dashboard](#3-build-your-own-control-dashboard) · [How this repo is built](#how-this-repo-is-built)

> Written for the next people who pick up an XLeRobot (Winter Robotics Challenge and after).
> Everything here happened on a real robot during an earlier challenge. It is told in the
> order you will meet it: first what the machine is, then what software runs it, then one full
> pass from power-on to a trained model running on the arms. Each problem sits at the stage where
> it bites, with the reason it happens and what fixed it.

## How to read this

- **New to the robot?** Read the official LeRobot tutorial once (linked in 2.4), then Part I
  (sections 1–3), then follow Part II in order.
- **Something is broken right now?** Go to the [symptom lookup](#15-symptom-lookup). Every row
  links to the stage where the cause is explained.
- **Short on time?** Read [the twelve rules](#16-the-twelve-rules).

**Status words.** *Fixed* = we changed something and confirmed it on the robot. *Worked around* =
we avoid the problem; the cause is still there. *Open* = we never solved it.

**Scripts** named like `check_arms.py` are in [`scripts/`](scripts/) and described one by one in
[SCRIPTS.md](SCRIPTS.md). They were written for our robot; each entry in SCRIPTS.md says what to change
for yours.

## Contents

**Part I — Understand the machine**

1. [The hardware](#1-the-hardware)
2. [The software](#2-the-software)
3. [Build your own control dashboard](#3-build-your-own-control-dashboard)

**Part II — The workflow, stage by stage**

4. [Stage 0 — Build, wire and power](#4-stage-0--build-wire-and-power)
5. [Stage 1 — Set up the Jetson software](#5-stage-1--set-up-the-jetson-software)
6. [Stage 2 — Power on and check the robot](#6-stage-2--power-on-and-check-the-robot)
7. [Stage 3 — Calibrate the arms and the table](#7-stage-3--calibrate-the-arms-and-the-table)
8. [Stage 4 — Connect the headset and teleoperate](#8-stage-4--connect-the-headset-and-teleoperate)
9. [Stage 5 — Record a dataset](#9-stage-5--record-a-dataset)
10. [Stage 6 — Check the data](#10-stage-6--check-the-data)
11. [Stage 7 — Train a model](#11-stage-7--train-a-model)
12. [Stage 8 — Run the model on the robot](#12-stage-8--run-the-model-on-the-robot)
13. [When you change the hardware later](#13-when-you-change-the-hardware-later)

**Part III — Reference**

14. [Safety: the incident and what it taught](#14-safety-the-incident-and-what-it-taught)
15. [Symptom lookup](#15-symptom-lookup)
16. [The twelve rules](#16-the-twelve-rules)
17. [Session checklists](#17-session-checklists)
18. [Working with AI coding assistants on a robot](#18-working-with-ai-coding-assistants-on-a-robot)
19. [Operator notes — add yours here](#19-operator-notes--add-yours-here)

---

# Part I — Understand the machine

## 1. The hardware

### 1.1 What is on the robot

| Part | What we had | What it does |
|---|---|---|
| Arms | 2 × SO-101, 6 servos each (5 joints + gripper) | Do the work |
| Head | 2 servos (pan = turn left/right, tilt = nod) carrying an Orbbec Gemini 335 camera | The "global" view of the table |
| Base | 3 omni wheels, 1 servo each | Moves the robot; we kept it still while recording |
| Servos | 17 × Feetech STS3215, 12 V | Every moving joint |
| Adapter boards | One per arm: USB on one side, servo chain on the other | Turn USB into the servo bus |
| Cameras | 2 × USB wrist cameras + the head camera | What the model sees |
| Computer | Jetson Orin Nano 8 GB, JetPack 6.2 (Ubuntu 22.04) | Runs everything on the robot |
| Headset | Meta Quest 3S | The operator drives the arms with it |
| Power | 12 V mains supply for development, Anker SOLIX C300X for demos | One 12 V lead per arm base |

### 1.2 How it is wired

```
 12 V supply ─┬─ barrel jack ─ LEFT arm base ── adapter board ── USB ──┐
              └─ barrel jack ─ RIGHT arm base ─ adapter board ── USB ──┤
                                                                       │
 left wrist cam ──┐                                                    ├── Jetson Orin Nano
 right wrist cam ─┼── powered USB hub ── USB ──────────────────────────┤      (Wi-Fi hotspot)
 head cam ────────┘                                                    │         │
                                                                       │   Quest 3S, phone, laptop
 LEFT servo bus  (8 servos): arm IDs 1–6 → head pan 7 → head tilt 8
 RIGHT servo bus (9 servos): arm IDs 1–6 → wheels 7, 8, 9
```

Two things in this picture cause most hardware confusion:

- **Power and data are separate cables.** The USB cable only carries data. The servos get their
  power from the 12 V barrel jack on each arm base. Unplugging USB does *not* stop an arm: the
  servos keep holding their last command. Pulling the 12 V jack does.
- **The head and wheels share the arm buses.** The head hangs off the left arm's chain, the wheels
  off the right arm's. So "the left bus" means left arm + head, and wheel commands only work while
  the right bus is connected.

### 1.3 Words you will meet

| Word | Meaning |
|---|---|
| **Servo** | A motor with its own controller and position sensor. You send it a target position; it drives there and holds it |
| **Servo ID** | Each servo on a chain has a number (1–253). Commands are addressed by ID. Two servos with the same ID on one chain both answer and garble each other |
| **Bus** | One chain of servos plus its adapter board. On Linux it appears as a serial port `/dev/ttyACM0`, `/dev/ttyACM1` |
| **Torque on / off** | On: the servo actively holds its position ("stiff"). Off: you can move the joint by hand ("limp") |
| **EEPROM** | The servo's permanent memory (ID, limits, mode). Settings written to RAM only are lost at power-off |
| **Calibration** | A file that records, for each joint, which raw sensor reading is "middle" and where the ends of travel are. Without it, the same command means a different angle on every robot |
| **Teleoperation (teleop)** | A person drives the robot live, here through the VR headset |
| **Episode** | One recorded demonstration of the task from start to finish |
| **Dataset** | A set of episodes: joint positions, commands and camera video over time |
| **Policy / model** | The neural network that learns from the dataset to produce commands from camera images |
| **Checkpoint** | A saved copy of a trained model at one point in training |
| **Workspace envelope** | The box the hand is allowed to move in. Commands outside it are cut back ("clamped") |
| **Clamp rate** | The share of frames where a command was cut back. High = the operator or model kept pushing into a limit |

---

## 2. The software

### 2.1 The layers

| Layer | What it is | Where it came from |
|---|---|---|
| Operating system | JetPack 6.2 (Ubuntu 22.04, CUDA 12.6) on the Jetson | NVIDIA |
| Python environments | Two conda envs, see 2.2 | We built them |
| LeRobot | Hugging Face's robot-learning library (2.4): talks to the servos, records datasets, trains policies. Ours: version 0.6.2, commit `22bd7a2f`, with patches | Upstream, patched |
| XLeRobot + XLeVR | The robot's own code, and the web page that streams the Quest's hand positions to Python | Upstream, patched |
| Our scripts | Port checks, measurements, safety wrapper, data checks | This repo, `scripts/` |
| Control dashboard | One web page on the Jetson to check, record, train and test. Build your own; a starter is in `starter-dashboard/` | Section 3 |
| Training | Rented cloud GPU, data and models exchanged through the Hugging Face Hub | RunPod + HF Hub |

### 2.2 Two Python environments, and why

| Env | Python / torch | CUDA (GPU) | Use it for |
|---|---|---|---|
| `lerobot` | 3.12, generic PyPI torch | No | Driving the robot, teleop, recording |
| `train310` | 3.10, NVIDIA's Jetson torch 2.8.0 | Yes | Running a trained model on the robot, training on the Jetson |

LeRobot needs Python 3.12, but NVIDIA only publishes CUDA-enabled torch for the Jetson for Python
3.10. Hence two envs. Using the wrong one does not crash: it silently runs on the CPU, about
16 times slower (section 12.6).

### 2.3 Where everything runs

```
  Quest headset ──(robot's Wi-Fi hotspot)──►  Jetson on the robot
     https://10.42.0.1:8443  (VR page)          :8770  control dashboard + API
                                                :8443  VR page (XLeVR)
  Phone / laptop ──(hotspot, LAN or a VPN)───►:8780  teleop workspace panel
                                                    │
                                           pushes datasets ▼  ▲ pulls models
                                                 Hugging Face Hub
                                           pulls datasets ▼  ▲ pushes checkpoints
                                                 Rented cloud GPU (training)
```

The cloud GPU never talks to the robot directly. The Hub is the hand-over point in both
directions.

### 2.4 LeRobot: the official library and its workflow

[LeRobot](https://huggingface.co/docs/lerobot) is Hugging Face's open-source library for real-world
robot learning (code: `github.com/huggingface/lerobot`). For this robot it does four jobs:

- **Talks to the hardware:** servo buses (Feetech for the SO-101 arms), cameras, leader arms and
  other teleoperators, each behind a common `robot` / `teleop` interface.
- **Records datasets** in one standard format, `LeRobotDataset`: joint states and actions in
  Parquet tables, camera streams as MP4 video, and a `meta/` folder describing it all
  ([format](https://huggingface.co/docs/lerobot/lerobot-dataset-v3)).
- **Trains policies:** ACT, Diffusion Policy, SmolVLA and others, all from one `lerobot-train`
  command.
- **Runs a trained policy on the robot** and records how it did.

The official path for an SO-101 arm, from the
[SO-101 page](https://huggingface.co/docs/lerobot/so101) and the
[imitation-learning tutorial](https://huggingface.co/docs/lerobot/il_robots):

| Official step | Command | Where it is in this guide |
|---|---|---|
| Find each arm's port | `lerobot-find-port` | [6.1](#61-serial-buses-never-trust-the-port-name) (ports swap; count servos instead) |
| Give the servos IDs | `lerobot-setup-motors` | [4.2](#42-servo-ids-and-eeprom) |
| Calibrate each arm | `lerobot-calibrate` | [7.1](#71-joint-calibration) |
| Teleoperate | `lerobot-teleoperate` | [Stage 4](#8-stage-4--connect-the-headset-and-teleoperate) |
| Record episodes, upload to the Hub | `lerobot-record` | [Stage 5](#9-stage-5--record-a-dataset) |
| Look at the data | [dataset visualizer](https://huggingface.co/spaces/lerobot/visualize_dataset) | [Stage 6](#10-stage-6--check-the-data) |
| Replay an episode | `lerobot-replay` | [12.4](#124-replay-a-demonstration-before-blaming-the-model) |
| Train | `lerobot-train` | [Stage 7](#11-stage-7--train-a-model) |
| Run the policy on the robot | `lerobot-rollout` | [Stage 8](#12-stage-8--run-the-model-on-the-robot) |

Read the official tutorial once before this guide: it is short, and this guide assumes it. What
this guide adds is everything the tutorial does not cover: the XLeRobot's two arms, head and
wheels on two shared buses, a VR headset instead of a leader arm, a Jetson instead of a laptop,
and what went wrong at each step.

Three things to know about LeRobot itself:

- **It changes fast.** Command names, flags and the dataset format have all changed between
  versions. Ours was older: recording ran as `python -m lerobot.record`, `lerobot-replay` did not
  support the XLeRobot, and running a policy went through our own runner (5.2). Read the docs for
  the version you installed, and **pin one version for a whole data collection**.
- **`--robot.id` names the calibration file.** Use the same id for calibrate, teleoperate, record
  and run, or LeRobot silently loads a different file (7.1).
- **Camera names and the task sentence become part of the dataset.** A policy expects exactly the
  same camera names, resolutions and task text when it runs (12.3).

**The XLeRobot layer.** [XLeRobot](https://xlerobot.readthedocs.io/) (code:
`github.com/Vector-Wangel/XLeRobot`) is the robot design plus its LeRobot integration: the
`xlerobot` robot type with two arms, head and base, and **XLeVR**, the web page that streams a
Quest's hand and controller positions into Python. The SO-101 arm itself comes from
`github.com/TheRobotStudio/SO-ARM100` (printed parts, bill of materials, assembly).

**Where to ask.** The LeRobot Discord (linked from the LeRobot docs) and the GitHub issues of each
project. Search the issues first: many of the problems in this guide were already reported there.

### 2.5 Hugging Face: what the Hub does in this workflow

[Hugging Face](https://huggingface.co) is both the company behind LeRobot and the **Hub**, a
website that stores models and datasets as git repositories. In this workflow the Hub is the
hand-over point between the robot and training (2.3):

```
 Jetson: lerobot-record ──push──► Hub dataset  <you>/<dataset> ──pull──► cloud GPU: lerobot-train
 Jetson: run the policy ◄──pull── Hub model    <you>/<model>   ◄──push── checkpoints
```

| What | How it is used |
|---|---|
| **Account and token** | Make a token with **write** access ([tokens](https://huggingface.co/docs/hub/security-tokens)), then `hf auth login` on every machine (older versions: `huggingface-cli login`). Without a write token, recording fails at upload |
| **Dataset repos** | `lerobot-record` uploads each dataset to `<your-user>/<name>` when it finishes. Pass `--dataset.push_to_hub=false` to keep it local. Datasets can be private |
| **Model repos** | Training pushes checkpoints to `<your-user>/<name>` (`--policy.repo_id`); the robot pulls them. Keep several checkpoints (11.2) |
| **Pretrained models** | Base models to fine-tune, e.g. [`lerobot/smolvla_base`](https://huggingface.co/lerobot/smolvla_base) for SmolVLA. Other people's fine-tuned XLeRobot checkpoints rarely transfer (11.3) |
| **Dataset visualizer** | A [Space](https://huggingface.co/spaces/lerobot/visualize_dataset) that plays any Hub dataset in the browser, cameras and joint plots side by side. The quickest look at what you recorded |
| **Local cache** | `~/.cache/huggingface/`: downloaded models and datasets, locally recorded datasets (`lerobot/<user>/<name>`) and **your calibration files** (`lerobot/calibration/`). Back up the calibration folder (7.1) |

Why go through the Hub instead of copying folders: the GPU machine and the robot never need to
reach each other, uploads resume, every dataset and checkpoint has a name and a history, and
`lerobot-train` and the visualizer read Hub names directly. Two cautions: **a dataset name cannot
be reused** (recording refuses an existing name), and **upload only a dataset that passed Stage 6**:
a broken dataset on the Hub looks just as complete as a good one (10.1).

---

## 3. Build your own control dashboard

### 3.1 Why have one

By the end of our project almost everything in Part II was done from one web page served by the
Jetson and opened on a phone or laptop: is the robot healthy, aim the head camera, record, check
the data, start training, pull a model back, run trials, and an E-STOP that is always on screen.
Nobody had to remember a long command, and nobody could start a second program on a busy bus by
accident.

Our own page grew alongside the project and is not in a state to hand out. What follows is the
layout and the rules that made it work, plus a small **starter** you can run today and grow into
your own. Part II says, for every stage, what the matching dashboard section should do.

### 3.2 The starter in this repo

[`starter-dashboard/`](starter-dashboard/) is about 300 lines of standard-library Python and one
HTML page. No framework, nothing to install.

| File | What it is |
|---|---|
| `xle_dashboard.py` | The server: status, a job launcher for whitelisted commands, an e-stop |
| `index.html` | The page: seven sections in workflow order, status lights, job output, E-STOP |
| `commands.json` | The buttons. Each entry is a label, a section and the exact command it runs |
| `torque_off.py` | What E-STOP runs after stopping the jobs: broadcast torque-off on every bus |

```bash
cd xlerobot-field-guide
conda activate lerobot                                   # the env that drives the robot (2.2)
python starter-dashboard/xle_dashboard.py --host 0.0.0.0 # prints the URL and a token
```

Open `http://<jetson-ip>:8770/` from a device on the robot's hotspot or your LAN, and paste the
token. Set `XLE_TOKEN` in the environment so the token stays the same across restarts; a token that
changes on every start silently breaks everyone's bookmarks.

What the starter does:

- **Status, without touching the hardware.** Lists the serial ports and cameras that exist and,
  for each, which process holds it (it reads `/proc/*/fd`; it never opens a port or a camera).
  Disk, memory and temperature beside them. Refreshes every 2 s.
- **Buttons run known commands only.** Every button is an entry in `commands.json`; the server
  refuses anything else. `"{python}"` in a command means the Python the server runs under.
- **One job per bus.** A command marked `"bus": true` is refused while another bus command runs
  from the page, or while any other process holds a serial port. The page greys those buttons out
  and asks for confirmation before starting one.
- **E-STOP** (also Shift+Esc) stops every job (SIGTERM, then SIGKILL after a second) and then runs
  `torque_off.py`, which writes `Torque_Enable = 0` to the broadcast ID on every port. The arms go
  limp. Broadcast writes get no reply, so run a read-only check afterwards before trusting the robot.
- **Output** of every job is kept in `/tmp/xle_dashboard/` and shown on the page.

`torque_off.py` follows the Feetech protocol (4.2) but was written for this starter: try it once
with the arms supported before you rely on it. It does not replace the 12 V plug (12.1).

### 3.3 Lay it out in workflow order

Put the sections in the order you work, and make each one assume the one above it is green. This is
the layout that worked for us, and the one the starter uses:

| Section | What it should show and do | Must be green before you go on | Guide stage |
|---|---|---|---|
| **1 · Robot status** | Both buses found and identified by servo count (8 = left, 9 = right); every servo's voltage and temperature; three cameras present and free; Jetson disk and memory | Both buses, ~12 V, temperatures flat, cameras free | [Stage 2](#6-stage-2--power-on-and-check-the-robot) |
| **2 · Workspace & calibration** | Joint-calibration files present for both arms; table height per arm and the workspace box; head camera aim with a live frame and saved presets | Left and right table heights agree within a few mm | [Stage 3](#7-stage-3--calibrate-the-arms-and-the-table) |
| **3 · Record** | Teleop practice (records nothing) and the controller button map; a pre-record check (ports, bus free, calibration, cameras, Hub login); start and stop recording; task sentence chosen from a fixed list | The pre-record check | [Stages 4–5](#8-stage-4--connect-the-headset-and-teleoperate) |
| **4 · Check data** | Verify each new dataset the way training will load it; clamp rate; episodes per object position; a list of datasets and whether each passed | The dataset passes before it is uploaded | [Stage 6](#10-stage-6--check-the-data) |
| **5 · Train** | The hand-over check (11, step 1); a training command built from the dataset, never typed by hand; the loss curve from the log; pull a finished model from the Hub | Hand-over check ② after training | [Stage 7](#11-stage-7--train-a-model) |
| **6 · Run model** | Pick model and checkpoint; show training's task sentence next to the one you will send; dry run; trials with success / fail / void buttons; results per checkpoint; replay a recorded demo | Dry run, and a hand on the 12 V plugs | [Stage 8](#12-stage-8--run-the-model-on-the-robot) |
| **7 · Troubleshooting** | The symptom table from [section 15](#15-symptom-lookup), USB and kernel messages, job logs | — | — |
| **E-STOP** (always visible) | Stop every job, then torque off on both buses | — | [12.1](#121-what-e-stop-actually-means) |

The starter fills sections 1, 4 and 7 with real commands and leaves the rest as places to add
yours. Grow it one section at a time, in this order.

### 3.4 Rules to build in

Each of these came from a real failure:

- **A serial bus belongs to one program at a time.** Anything that polls the servos must first ask
  the kernel whether another process holds the port, and step aside if so. Our first poller did not
  check, and killed a recording 37 s in (6.2).
- **Never open a camera from the dashboard.** Only check that the device exists and who holds it.
  Opening one steals frames from a recording.
- **Identify buses by servo count, not by port name.** `/dev/ttyACM0` and `ttyACM1` swap between
  boots (6.1). Re-scan immediately before launching anything that records.
- **Buttons launch whitelisted commands only.** No free-text command box. If you want a terminal,
  use SSH.
- **E-STOP works in the safe direction:** it stops jobs and cuts torque; it never moves anything.
  It is still slower than pulling the 12 V plug (12.1).
- **Fixed choices where a typo is expensive.** The task sentence, the dataset name pattern and the
  training command come from the page, not from typing.
- **Keep the headset's polling separate.** Status that lists cameras and disks took 2–5 s on the
  Jetson; anything the headset polls needs its own lightweight endpoint.
- **Local network only.** It is plain HTTP and its token lets someone move the robot. Use the
  robot's hotspot, your LAN or a VPN; **never port-forward it or put a public tunnel in front of
  it.** A tunnel also makes every request arrive from `127.0.0.1`, so any "trust local requests"
  shortcut silently opens the robot to the internet.

### 3.5 Growing the starter

Add a button by adding an entry to `commands.json`:

```json
"table_left": {
  "label": "Measure table height (left)",
  "section": "workspace",
  "argv": ["{python}", "scripts/measure_table.py", "--arm", "left", "--port", "/dev/ttyACM0"],
  "bus": true,
  "help": "Gripper tip on the table, hanging straight down. Reads angles only."
}
```

Restart the server to load it. Mark every command that opens a serial port with `"bus": true`.
Commands run with the repo as the working directory, without a terminal, so anything that waits
for keyboard input (the LeRobot calibration prompts, for example) belongs in a terminal, not on a
button.

Worth adding next, in the order we found them useful:

1. **Servo readings in section 1:** voltage and temperature of every servo, read on a timer the
   way `check_arms.py` reads them, but only when no job holds the bus.
2. **Head camera aim** (`head_aim.py --nudge-pan`, `--nudge-tilt`, `--save-preset`), with a
   snapshot from the head camera taken only when nothing else is using it.
3. **Recording** with a fixed task list, a dataset name generated from task and time, and a stop
   button that uses the recorder's own stop (9.2), never a kill.
4. **Automatic data checks** when a recording ends (`verify_dataset.py`, `quality_gate.py`,
   `clamp_report.py`), and upload only when they pass.
5. **A training-command generator** and the hand-over check (Stage 7).
6. **Trials** with result buttons and a results table per checkpoint (Stage 8).

---

# Part II — The workflow, stage by stage

One full pass looks like this. Stages 0 and 1 are done once; stages 2–8 are the loop you repeat.

```
 Stage 0  Build, wire, power ─► Stage 1  Jetson software          (once)
                                     │
 Stage 2  Power on, check status ◄───┘                            (every session)
 Stage 3  Calibrate arms + table
 Stage 4  Headset + teleop
 Stage 5  ① Record ─────────────► Stage 6  ② Verify the data
                                     │
 Stage 7  ③ Hand-over check ─► ④ Train on a cloud GPU ─► ⑤ Collect ─► ⑥ Return check
                                     │
 Stage 8  ⑦ Dry run ─► ⑧ Trials (hand on the e-stop) ─► ⑨ Read the results
             │                                              │
             └──── many clamped frames: adjust the speed ◄──┤
                   misses the grasp: back to ① / ②, more or better data ◄┘
```

Where it most often goes wrong, and costs the most: **②** uneven coverage makes the model average
between positions, **④** a batch that is too small is not really training, **⑧** the wrong speed
setting cuts the actions short. When trials fail, rule out ② before you retrain.

Each stage below has the same parts: **Goal**, **On the dashboard**, **Steps**, **Done when**, then
the problems that happen at that stage — what you see, why, and what fixed it.

---

## 4. Stage 0 — Build, wire and power

**Goal.** Every servo has the right ID and settings, the power is adequate, and the cables are
routed so nothing pulls or winds up.

**Steps.**

1. Give each servo its ID with **only that servo connected** (`set_servo_id.py`).
2. Set the head servos to position mode and write their limits (4.3).
3. Wire as in [1.2](#12-how-it-is-wired): 12 V to each arm base, cameras on a powered hub.
4. Find which wheel is which (`base_test.py --identify`), wheels off the floor.

**Done when.** `check_arms.py` finds 8 servos on one bus and 9 on the other, all at about 12 V.

### 4.1 Power

**Two different faults hid behind the same symptom (an arm sagging), and each was blamed for the
other.**

- **A real supply problem (fixed).** Powering the arms from the power station's USB-C ports was
  not enough. A proper 12 V mains supply fixed it. On the Anker station use the **car socket
  (12 V, 10 A, 120 W)**; the USB-A ports (12 W) are nowhere near enough.
- **A mechanical problem (fixed, [6.4](#64-an-arm-droops-and-recovers-over-and-over)).** A seizing
  gearbox produced drooping that looked exactly like a brownout.

> **How to tell them apart: a brownout drops voltage, a seizing gearbox does not.** Read the servo
> voltage while the fault happens. Ours read 12.3 V, and driving all three wheels moved it by at
> most 0.2 V.

- **Do not raise the supply above 12 V.** These are 12 V servos.
- The realistic budget is about 120 W for two arms and three wheels. "12 servos × 2 A = 24 A"
  assumes every servo stalls at once, which never happens. That estimate cost us the most time,
  because it pointed at buying hardware.
- Arms plus Jetson draw roughly 40–60 W, so a 288 Wh station lasts a demo slot comfortably.
- Extra devices (pumps, speakers, an ESP32) get **their own rail** through a DC-DC converter rated
  at least 5 V / 3 A. Sharing the servo rail invites brownouts.
- Power off before connecting or disconnecting any servo chain.

### 4.2 Servo IDs and EEPROM

- **A new STS3215 ships as ID 1.** Put it on a chain that already has an ID 1 and both answer
  every packet: pings return `COMM_RX_CORRUPT` and **both become unreachable**. Connect the new
  servo alone, set its ID (`set_servo_id.py --to 3` refuses to write unless exactly one servo is
  present), then put it in the chain.
- **EEPROM writes need the Lock register opened.** Register 55 (`Lock`) defaults to 1. With it
  set, writes to ID, offset, limits or mode are accepted and **read back correctly**, but only
  from RAM, and vanish at the next power-off. Our head servos were configured, verified, and came
  back factory-fresh the next morning. Sequence: `Lock = 0` → write → `Lock = 1` →
  **power cycle** → read again.
- **Talk to these servos with protocol 0** (`PacketHandler(0)`). Protocol 1 reads two-byte
  registers in the wrong byte order and returns silently wrong values: positions outside 0–4095,
  a torque limit of 59395 instead of 1000, model 2307 instead of 777.
- Upstream LeRobot's `_assert_motors_exist()` rejected the model number our servos reported, so
  `connect()` failed outright. We patched the check to accept it. Read the model with protocol 0
  before deciding whether you need to.
- The Python import is `scservo_sdk`, not `feetech_sdk`.

### 4.3 Head and wheels

- **Switch the head's pan and tilt servos from velocity mode to position mode.** In velocity mode
  a command spins the servo continuously; pan has no mechanical stop and will wind the camera's
  USB cable around the mount.
- Set position limits in EEPROM (remember the Lock). **The pan limit is set by the camera cable,
  not by the mechanism.** Route the cable with slack and test the full range slowly.
- Do not assume the wheel order. Ours: ID 7 = front-right, 8 = front-left, 9 = back. Spin one
  wheel at a time to find yours. Check stick directions on the real robot; our forward axis was
  inverted.
- First powered base test: **wheels off the floor, speed capped at 0.05 m/s**.

### 4.4 Adapter boards and USB

- One of our four adapter boards was bad: servos read 11.7–11.9 V through it against 12.3 V
  through the others, and the whole bus dropped out repeatedly. Keep a spare, label each board by
  serial, and compare servo voltage through each. But a stalling motor on the same rail also
  disturbs the bus ([6.4](#64-an-arm-droops-and-recovers-over-and-over)), so swapping boards can
  treat a symptom. *Open:* whether our dropouts were entirely the motor.
- **Use a powered USB hub.** Cameras dropped off `lsusb` under load on bus power.
- Devices on our hub re-enumerated at random. *Open:* cause never found.
- Windows + WSL2: USB devices need `usbipd bind` once and `usbipd attach --wsl` after every unplug,
  reboot or `wsl --shutdown`.

### 4.5 Grippers and printed parts

**What the stock jaw could not do.** On a 90 mm cup the stock short rigid jaw was a coin flip even
with a cloth wrap for friction. Length, friction and softness are three separate variables; fix
the one that is actually limiting.

| Design | Longer | Softer | Notes |
|---|---|---|---|
| Official Compliant Gripper (`TheRobotStudio/SO-ARM100`, `Optional/`) | No | Yes, TPU 95A | Drop-in |
| Fin-Ray blade (MakerWorld), which we extended parametrically | Ours: yes | Yes | Rebuilt in CAD, not by scaling the mesh |
| Robonine parallel gripper | Yes, 84 mm stroke | No, PLA | Needs bearings and rods; shipping time is the blocker |

- A longer finger gives **less** clamping force at the tip for the same servo. Print a quick
  stretched test piece and check it holds a full cup before investing in a redesign.
- Friction texture should run across the slip direction. For a gripper that also pours, a diamond
  pattern worked better than straight ridges.
- Do not lengthen a part by scaling or splicing a mesh: ribs thin out and voids fill solid.
  Rebuild it parametrically.
- A mesh checker saying "watertight" does not make a part correct. **Look at the slicer preview**
  and handle a test print.
- **Measure the real robot with calipers.** Our screw holes were 10.0 mm apart on the robot and
  12.0 mm in the file we started from. Several files agreeing proves nothing if they share one
  ancestor.

Changing the gripper later has consequences for calibration and data: see
[section 13](#13-when-you-change-the-hardware-later).

---

## 5. Stage 1 — Set up the Jetson software

**Goal.** Two working Python environments (2.2), LeRobot installed with your patches, and the
Jetson reachable by the headset.

**Steps.**

1. Install conda. Create `lerobot` (Python 3.12) and `train310` (Python 3.10).
2. In `lerobot`: `pip install -e '.[feetech,dataset]'` from a pinned LeRobot checkout.
3. In `train310`: torch from NVIDIA's Jetson index, NumPy 1.26.4.
4. Apply your patches, and commit them somewhere that is yours.
5. Set up the hotspot (Stage 4) if your Wi-Fi isolates clients.

**Done when.** In `train310`, `python -c "import torch; print(torch.cuda.is_available())"` prints
`True`, and in `lerobot`, `python -m lerobot.record --help` runs.

### 5.1 Environments

- **LeRobot needs Python ≥ 3.12; JetPack 6.2 ships 3.10.** Use conda for the LeRobot env.
- **`pip install torch` on a Jetson gives a build without CUDA.** Jetson wheels come from
  `pypi.jetson-ai-lab.io` (`.io`, not `.dev`), and only for Python 3.10, hence `train310`. The
  Jetson torch build wanted NumPy 1.x (`Failed to initialize NumPy` with 2.x); we pinned 1.26.4.
- **Two copies of the `lerobot-*` commands** can exist: a broken one in conda `(base)` and the real
  one in the env. Check with `which lerobot-find-port`.
- **Install both extras:** `[feetech,dataset]`. Without `dataset`, `LeRobotDataset` fails on
  import.
- Conda may refuse to create envs until you accept channel terms (`conda tos accept ...`).

### 5.2 LeRobot and XLeRobot quirks in the version we used

- **Run recording as a module from outside the source tree:** `python -m lerobot.record`. Running
  `record.py` by path makes its folder shadow Hugging Face's `datasets` package
  (`cannot import name 'Dataset' from partially initialized module 'datasets'`).
- **Pin the LeRobot commit** while collecting data. Format and API changes mid-collection are a
  variable you do not want.
- **Keyboard teleop is a silent no-op** for the SO-101 follower in this version. It is not a usable
  sanity check.
- **`lerobot-replay` does not support `xlerobot`.** We wrote our own (`safe_replay.py`).
- **`lerobot.record --policy.path=...` was broken** (argument mismatch in `predict_action`). We ran
  policies through our own runner.
- **Upstream XLeRobot has hardcoded contributor paths** (`XLEVR_PATH` pointing into someone's home
  folder). Search for them.
- **Version every patch you make to `~/lerobot` or `~/XLeRobot`.** Those trees are not yours; a
  `git pull` or re-clone erases load-bearing fixes.
- This Orin Nano has **no speaker**. LeRobot's spoken cues ("recording episode…") are never heard.
  Do not rely on audio for session state.
- Simulation (ManiSkill / SAPIEN) needs Vulkan and does not run under WSL2.

---

## 6. Stage 2 — Power on and check the robot

**Goal.** Know, before anything moves, that both buses answer, every servo is at 12 V and cool,
all cameras are present, and nothing else is using them.

**On the dashboard:** section **1 · Robot status** (3.3). Everything below it assumes this
section is green.

**Steps.**

1. 12 V on, then the Jetson. Start your dashboard (3.2).
2. Check the buses: `python scripts/check_arms.py` (or its button) must find 8 servos on one bus
   and 9 on the other, all at about 12 V and 30–40 °C.
3. Check the rest: three cameras present and not held by anything, memory headroom, free disk.

**Done when.** Buses, servos, cameras and system are all green. Temperature is the only early warning of a stalled
joint: a steady climb means a joint is pushing against something.

### 6.1 Serial buses: never trust the port name

`/dev/ttyACM0` and `ttyACM1` are numbered in the order the boards power up, and they swapped
between our sessions. **Identify a bus by how many servos answer on it**: 8 = left (arm + head),
9 = right (arm + wheels). `check_arms.py` does this; so should any dashboard you build. The adapter's USB serial
number is also stable.

**Why it matters:** upstream `lerobot.record` has no such guard. Pass the ports backwards and it
loads the left arm's calibration onto the right arm, about 3000 counts of error with torque on at
connect: the arm moves to a wildly wrong pose. Our two arms' shoulders differ by 56° in
calibration, so every episode recorded that way is worthless. Have your launcher re-scan ports
immediately before it starts.

### 6.2 One program per bus

Two programs on one bus corrupt each other's packets, and it looks like a hardware fault:
`SerialException: device reports readiness to read but returned no data`,
`[TxRxResult] Port is in use!`, or silently wrong readings.

How it happened to us:

- A dashboard poller read the buses every 5 s while recording read them at 30 Hz. The recording
  died 37 s in.
- A diagnostic script was started during a recording. The recording crashed and both arms dropped.
- A cron `@reboot` job held the VR port and blocked teleop on every boot.
- A child process died still holding a port, which then looked like unpowered servos.

*Fixed:* `bus_guard.py` asks the kernel who holds the port (by scanning `/proc/*/fd`), and every
bus script refuses to start if someone else does. Any poller must step aside while a job owns the
bus.

### 6.3 Cameras

**Names.** `/dev/videoN` changes between boots. Use `/dev/v4l/by-path/...`, which encodes the
physical USB port and stays stable while the cable stays in the same socket. `by-id` does not help
when the two wrist cameras report the same serial. Decide left vs right by experiment: rotate one
wrist and see which image moves (`identify_cameras.py`).

**Bandwidth.** Three cameras on one USB 2.0 hub, measured:

| Configuration | Result |
|---|---|
| All three 640×480 @ 30 | Fails: head camera times out |
| All three 640×480 @ 15 | Works, 15 Hz |
| **Wrists 640×480 @ 30, head 424×240 @ 30** | **Works, about 27 Hz — what we used** |

- **Force MJPG.** Uncompressed YUYV at 640×480 is about 18 MB/s per stream. The third camera to
  start simply never delivers a frame: no error, no log line, just a blank image.
- The Gemini 335 colour stream offers 30 or 15 fps at 640×480, not 20. LeRobot raises a hard
  error on a frame-rate mismatch, so the `fps: 20` in the official example cannot be copied.
- Stay at 30 fps if you train ACT with default settings: `chunk_size = 100` is 3.3 s at 30 fps and
  6.7 s at 15 fps, too long to act without looking.
- Only one program can hold a camera. A viewer left open blocks recording.

**Depth.** The Gemini 335 depth stream is a Z16 V4L2 device that OpenCV refuses to open. It is
readable with raw V4L2 calls (`v4l2_depth.py`). We got about 67 % valid pixels and never used it in
the model.

### 6.4 An arm droops and recovers, over and over

**What it was:** internal friction in the right `elbow_flex` gearbox. The servo fought friction on
top of gravity, drew several times normal current, heated up, exceeded `Overload_Torque` (80 %) for
`Protection_Time` (2 s), and cut its own torque to protect itself. The arm fell, the load vanished,
the protection reset, torque returned, and it repeated.

**Likely origin:** the arm had been driven repeatedly against its mechanical stop in earlier
sessions by a software bug. `elbow_flex` carries the longest lever, so it fails first.

**Fix:** replace the servo. Four hours to identify, five minutes to swap. **Never raise
`Overload_Torque` to stop the drooping**: the servo is protecting itself.

**The signature is high current at low load.** Raw readings from our sweep:

| | Healthy arm | Failing servo | After replacement |
|---|---|---|---|
| Current, mid-range (raw units) | 0–10 | 172–233 | 0–6 |
| Temperature over one sweep | 31 °C flat | 33 → 49 °C | 33 °C flat |
| Holding the home pose for 9 s | 33 °C | 34 → 60 °C | — |

**Diagnose in this order:**

1. **Torque off, turn the joint by hand, and compare with the same joint on the other arm.** A
   healthy servo turns freely. The comparison is worth more than any absolute judgement.
2. **Compare temperatures at rest.** A joint 12–17 °C hotter than its twin has been doing work it
   should not.
3. **Measure:** `joint_friction.py --go --arm both`. Resistance at particular angles suggests a
   pinched cable; resistance everywhere suggests bearing or gearbox.
4. **Isolate:** take the servo off the arm and turn the output shaft alone.
5. **Verify the fix with the same measurement, not by feel.** Feel was wrong twice.

Wrong turns we took: "the power supply is too weak" ([4.1](#41-power)); "the adapter board is
faulty" (one was, but the dropouts continued because the bad joint was still installed); "the
joint clamping screw is too tight" (the same screw on the healthy arm was just as tight — always
check the other arm before believing a theory).

### 6.5 Heat

- **Do not start teleop before the headset is connected.** Teleop powers both arms and holds them
  against gravity; with no hand data the servos just hold and heat. Ours once sat like that for
  over 99 s.
- **A gripper commanded past its mechanical stop is a stalled motor.** Ours reached 61 °C that way
  (Stage 4, [8.6](#86-gripper)).
- **Temperature readings taken during teleop are unreliable** on a busy bus ("150 °C" on a servo
  that read 33 °C minutes later). Trust readings from a quiet bus.
- Upstream teleop does not watch temperature. `thermal_guard.py` does; or check between runs.

---

## 7. Stage 3 — Calibrate the arms and the table

**Goal.** Each arm has a correct calibration file, and the software knows where the table surface
is so the hand can reach the cup but never drive into the table.

**On the dashboard:** section **2 · Workspace & calibration** (3.3): calibration files present,
table height per arm, and the workspace box.

There are two different calibrations, done in this order:

1. **Joint calibration** (LeRobot): which raw sensor value is each joint's middle and ends. Once
   per arm, and again after any servo swap.
2. **Table calibration** (ours): how high the table is relative to the shoulder. Once per table
   setup, and again after any gripper change.

**Done when.** Left and right spans agree within a few percent (7.1), and the two arms' table
heights agree within a few millimetres (7.2).

### 7.1 Joint calibration

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=<port> --robot.id=left_arm
```

- **`--robot.id` chooses the file; it is not a label.** Calibrate as `follower1` and run as
  `left_arm`, and you are reading a different file. A stray character (we once had a trailing `~`)
  creates a file nothing reads.
- **Type `c`, not ENTER.** ENTER writes the *old* file to the motors and exits in about 20 s. If
  you never saw "move to the middle of its range", it did not calibrate.
- **Put every joint at mid-travel before the first prompt**, `shoulder_lift` especially. Otherwise
  the sensor wraps around during the sweep and the range is recorded as a full turn (0–4095).
  Commands then map onto positions the arm cannot reach, and it stalls against its stop.
- **Sanity check:** left and right spans should agree within a few percent. Ours: shoulder_pan
  2736 / 2727, shoulder_lift 2426 / 2405, elbow_flex 2251 / 2215, wrist_flex 2380 / 2367,
  gripper 1558 / 1554. `wrist_roll` is a full turn by design.
- **Leader and follower calibration overwrite each other on the same servos.** If you use an arm
  as a leader, redo its follower calibration afterwards.
- **Back up `~/.cache/huggingface/lerobot/calibration/`.** Rebuilding the robot invalidates it and
  redoing it is tedious.
- With torque off, arms hanging below their mounts is a normal rest pose, not a fault.

### 7.2 Table calibration

**Why it is needed.** The safety floor `z_min` (how low the wrist may go) defaults to shoulder
height, which makes a cup on the table unreachable. Upstream recording has no floor at all, so
nothing stops the gripper being driven into the table. Measure the table with the arm itself.

**Steps** (`measure_table.py`, once per arm):

1. Stop teleop and turn torque off: the arm goes limp. Shake it to confirm.
2. By hand, put the gripper tip on the table **where a cup will actually stand**, directly in
   front of that arm. Reach forward about 20 cm, wrist at or slightly above shoulder height,
   gripper hanging **straight down** — like pressing a doorbell, not laying the arm flat.
3. Run `python scripts/measure_table.py --arm left --port <left port>` (`--delay` gives a
   countdown to keep your hands free). Nothing is powered; joint angles are only read.
4. Check the number (below), then write it as that arm's lower `z` limit in
   `configs/teleop_safety.yaml`.
5. Keep a record: both arms' values, a photo of where the gripper was, which table and where the
   cup stood. Next session you can restore the same numbers instead of guessing.

**Reading the number.** `z_min` limits the *wrist*. With the 159 mm gripper hanging vertically on
the table, our wrist was about 24 mm above the shoulder, so the correct z was **positive, about
+0.02 m**. A value of −0.08 to −0.14 means the gripper was held horizontally; written in, it
would let the gripper drive into the table. The two arms should agree within a few millimetres.

**Cup placement that follows from it:** 8–16 cm in front of the shoulder. Beyond about 19 cm
exceeds the reach limit whatever `z_min` is; under 8 cm folds the elbow too tight.

### 7.3 Kinematics: check before you trust any Cartesian number

**Upstream `SO101Kinematics` forward and inverse kinematics were not inverses** in the version we
used: the elbow came back with the opposite sign plus an offset, up to 196 mm of position error.
Teleop follows IK, so anything computed with FK (table height, workspace checks) was wrong.
Round-trip test your kinematics (`arm_kinematics.py`) before trusting any position in metres.

**Recalibrating invalidates everything measured through it:** table height, gripper end points,
direction signs. Re-measure them, and treat datasets from before and after as separate groups.

---

## 8. Stage 4 — Connect the headset and teleoperate

**Goal.** The Quest reaches the VR page on the Jetson, its hand positions drive the arms
smoothly, and the operator knows the buttons.

**On the dashboard:** section **3 · Record** (3.3): a teleop practice button and the controller
button map. Practice mode records nothing. Real recording (Stage 5) starts VR on
its own, so problems here are separate from whether recording works.

**Steps.**

1. Quest on the robot's hotspot; open `https://10.42.0.1:8443`; accept the certificate warning;
   enter VR.
2. **Clear 1 m around the robot** (people, drinks, laptops — the table and cup belong there).
3. Start practice teleop (`python scripts/vr_teleop.py --auto-ports`, or your dashboard's button).
   Both arms power up and move to home immediately.
4. Drive slowly. Watch the workspace panel (`:8780`) if the arm will not go where you point.
5. **Stop teleop** before anything else touches the buses. Hold or lower the arms first: stopping
   cuts torque and they drop.

**Done when.** Moving your hand forward moves the gripper forward, the arm keeps up without
freezing, and the trigger opens and closes the gripper fully.

### 8.1 Network

- **Campus Wi-Fi isolates clients.** The VR server answers on the Jetson itself, but the headset
  can never reach it. Make the Jetson a hotspot:

  ```bash
  nmcli dev wifi hotspot ifname <wifi-if> ssid <name> password "<password>"
  ```

  One radio cannot be access point and client at once, so plug in Ethernet if the Jetson also
  needs internet.
- **Open the page at the hotspot address** (`https://10.42.0.1:8443` for us), not the other
  address the script prints.
- **The bundled XLeVR certificate had expired and had no SAN.** The Quest browser refuses that
  outright. Regenerate it with the hotspot IP, and again after any IP change:

  ```bash
  openssl req -x509 -nodes -newkey rsa:2048 -days 3650 -keyout key.pem -out cert.pem \
    -subj "/CN=<ip>" -addext "subjectAltName=IP:<ip>,IP:127.0.0.1,DNS:localhost"
  ```
- **Hotspot clients connect but nothing answers:** a firewall chain came up with its blanket
  REJECT but without its ACCEPT rules. iptables rules do not survive a reboot, so re-add them from
  a NetworkManager dispatcher script that runs whenever the hotspot interface comes up.
- **Hotspot clients have no internet** (only matters if the Jetson also has Ethernet): it needs
  forwarding and NAT. A dispatcher script, saved as `/etc/NetworkManager/dispatcher.d/90-hotspot-nat`
  and made executable (`chmod 755`):

  ```bash
  #!/bin/sh
  # $1 = interface, $2 = action. Set these two for your machine (ip -br link).
  HOTSPOT=wlan0; UPLINK=eth0
  [ "$1" = "$HOTSPOT" ] && [ "$2" = "up" ] || exit 0
  sysctl -w net.ipv4.ip_forward=1
  iptables -t nat -C POSTROUTING -o "$UPLINK" -j MASQUERADE 2>/dev/null ||
    iptables -t nat -A POSTROUTING -o "$UPLINK" -j MASQUERADE
  iptables -C FORWARD -i "$HOTSPOT" -o "$UPLINK" -j ACCEPT 2>/dev/null ||
    iptables -I FORWARD -i "$HOTSPOT" -o "$UPLINK" -j ACCEPT
  iptables -C FORWARD -i "$UPLINK" -o "$HOTSPOT" -m state --state RELATED,ESTABLISHED -j ACCEPT 2>/dev/null ||
    iptables -I FORWARD -i "$UPLINK" -o "$HOTSPOT" -m state --state RELATED,ESTABLISHED -j ACCEPT
  ```

  Test from a real client (a phone on the hotspot), not from the Jetson itself.
- **In-headset text is invisible** without internet: A-Frame fetches its font from a CDN, and the
  font has only ASCII characters. Bundle the font locally and keep in-VR text ASCII.
- Status endpoints that also list cameras and disks took 2–5 s on the Jetson. Anything the
  headset polls needs its own lightweight endpoint.

### 8.2 Know which program you are driving

We ended with two programs that both meant "VR controls the arms": a standalone practice script
(`vr_teleop.py`, with our safety and comfort work) and the upstream `xlerobot_vr` plugin, the only
one LeRobot can record with. They had **different buttons, different mappings and different safety
limits**. An operator who practised on one reached for the wrong button on the other.

If you improve teleop, put the improvements in the route that records, or accept that practice
and recording will feel different. Show the button layout for the current route inside the
headset. The same physical button meant different things in the two routes on our rig; put the full
button table on the dashboard, next to the button that starts each route.

### 8.3 "Both arms jump when VR starts"

- **Absolute mapping**, or targets starting from hardcoded zeros instead of the measured joint
  positions. This physically stalled an arm on our rig. Read the real pose before enabling torque.
- **A new page load is a new tracking origin.** Hand coordinates jump when the page reloads or
  the session restarts. Teleop must re-anchor rather than follow the jump.
- Re-homing left stale baselines, so the first frame after a reset jumped.
- Confirm three things before powering the arms: the headset is on the hotspot, the page is open,
  and hand data is flowing.

### 8.4 "The arm stalls after I pause"

A guard rejected any hand movement over 10 cm between samples as a tracking glitch. That equals
3 m/s only if samples arrive every 33 ms. **They do not:** when the hand is still, the VR page
sends less often and samples can be hundreds of milliseconds apart. The first normal movement after
a pause was thrown away: 23 of 31 triggers in one evening were ordinary 10–18 cm moves.

*Fixed:* compare speed using the real elapsed time, and keep hard ceilings (3 m/s, 30 cm in one
sample, a 1 s gap) so genuine tracking loss still trips it.

### 8.5 "Directions are scrambled" or "smooth one way, frozen the other"

- **Scrambled:** forward reach turned the arm and up/down drew arcs. A coordinate transform had
  been added in the shared WebSocket layer to fix one consumer, while the other consumer already
  did its own. *Fixed* by reverting, and by a rule: **the transport carries coordinates and never
  interprets them; each consumer owns its own axis mapping.** An apparent axis error may also just
  be the operator facing a different way than at the last recentre.
- **Frozen one way:** the target kept growing outside the workspace envelope while only the
  output was clamped, so the hand had to travel all the way back before the arm moved again. Our
  clamp rate was 85 %. *Fixed:* write the clamped value back into the anchor (anti-windup) and size
  the gain to the real travel. Clamp rate fell to about 10 %.
- **Drift:** incremental mappings lose every deadzone cut and every per-frame clip, so hand and arm
  slowly disagree. Use an anchored mapping (`target = anchor_arm + (hand_now − anchor_hand) ×
  scale`) and a clutch.
- **Arm will not reach where you point:** the workspace panel shows each clamp. Red "CLIPPED" on
  Z means the table floor is stopping you; a dot on the reach arc means the arm's reach is.
- **One arm ignores your hand:** check the "arms following VR" setting first (both / right only /
  left only). A parked arm holds home on purpose and looks exactly like a stuck one.

### 8.6 Gripper

- Upstream's hardcoded open/close values moved our jaw through only a third of its range, with
  "closed" stopping half open. Measure the real travel (`gripper_range.py`) and put the end points
  in config.
- Do not command "closed" beyond what the jaw can reach. In our data the command sat 15° past the
  stop for two thirds of all frames: the recorded action did not describe what the gripper did,
  and the motor was stalled and heating. *Open on our rig.*
- XLeVR sends positions and trigger presses as separate messages. Code that discards messages
  without a position silently drops every trigger, and the gripper looks dead.

### 8.7 Buttons

- An event poll documented as 10 Hz actually ran every 2 s. Taps between polls were lost.
- A button latch was set on press but cleared only by a function the main loop never called. After
  the first press every button read as held forever.
- Upstream discarded the controller button data before it reached Python; the browser was already
  sending it.
- The grip/clutch handling in upstream XLeVR was dead code (a block wrapped in a docstring).
- **Direction signs:** settle them by moving the real arm with a person watching, one axis at a
  time. Do not infer them from camera images or verbal reports; that gave us four wrong conclusions
  in a row.
- A torch/scipy circular import made the wrist-pitch value come back 0, silently freezing the
  wrist while the rest of the arm followed. *Open.*

---

## 9. Stage 5 — Record a dataset

**Goal.** A set of demonstrations that all look the same except for the thing you want the model
to learn: same camera angle, same start pose, same technique, cup positions spread evenly.

**On the dashboard:** section **3 · Record** (3.3): pre-record check, start, stop. Head camera
aim sits in section 2.

**Important:** pressing Start does not make the robot do anything by itself. *You* wear the
headset and perform the task; it records what you did. 20 episodes means doing it 20 times.

**Steps.**

1. **Set the scene.** Cup where the gripper touched the table during table calibration
   (8–16 cm in front of the shoulder). Clear 1 m of people and breakables. Fixed lighting: no
   switching lights or moving blinds during the session.
2. **Aim the head camera and save it as a preset.** Nudge it (`head_aim.py --nudge-pan`,
   `--nudge-tilt`) until the cup and both arms' working area are in frame, and compare with a photo
   from earlier sessions. Save it (`head_aim.py --save-preset <name>`) and restore it next time
   (`--preset <name>`). The head pose is in every frame;
   episodes shot from different angles force the model to learn why the scene moves for no
   reason.
3. **Pose both arms by hand** (torque off) about 15 cm above the cup, elbow clearly bent.
   Recording starts from wherever you leave them; left against a limit, the first frame is
   already clamped.
4. **Pick the task sentence from your fixed list.** It is fixed for the whole dataset (9.1).
   Decide here which arms follow VR.
5. **Put the headset on**, open `https://10.42.0.1:8443`, enter VR. Do not record yet.
6. **Run the pre-record check.** All green: ports identified (`check_record_ports.py`), bus
   free, calibration files, cameras, Hugging Face login (`preflight.py` covers most of it).
7. **Start recording** (`python -m lerobot.record ...`, 5.2). Both arms power up where you
   posed them.
8. **Each episode:** see the cup → reach → squeeze the trigger to grasp → lift → place →
   release. Slowly and cleanly; hesitation gets learned too.
9. **Left X** saves the episode and starts the next. **Left Y** discards and redoes it — always
   redo rather than keep a bad one. **Right thumbstick click twice** ends the whole session.
10. Put the cup back (rotating positions, 9.5) and repeat.
11. At the end the arms go limp. Stage 6 checks the data before it is uploaded.

**The first time, record only 2 episodes and check them (Stage 6), then commit to 20–30.**

**Done when.** The session ended through the recorder's own stop, the arms are limp, and the
dataset passes Stage 6.

### 9.1 Name and task sentence: fixed at the start, cannot change later

- **Dataset name:** `<hf-user>/xlerobot-<task>-<YYYYMMDD-HHMM>`. `lerobot.record` refuses to start
  on a name that exists.
- **One task sentence per dataset, fixed to the character.** SmolVLA reads the sentence as part of
  its input; one changed word is a different task. The same sentence must be sent at inference
  (12.3). Offer it from a fixed list, never a free-text box.
- Write the arm into the sentence ("…with the right arm"): a model trained on right-arm data
  cannot drive the left arm.

### 9.2 Stopping correctly

`lerobot.record` does not handle the terminate signal. A "stop" that kills the process
**truncates the data and leaves torque on**, because `robot.disconnect()` never runs. End through
the recorder's own stop (right stick ×2, or ■ Stop). When you see "saving", wait; do not close the
terminal or cut power.

### 9.3 Video encoding and the end-of-session crash

Encoding one episode with three cameras took 150–180 s on the Jetson. Deferring encoding
(`batch_encoding_size > 1`) saves operator time but crashed at the end of every session whose
episode count was not a multiple of the batch size:

1. `TypeError: 'NoneType' object is not subscriptable` — episode metadata never loaded into
   memory. *Fixed in our patch.*
2. `FileNotFoundError: ... does not contain any parquet file: meta/episodes` — `finalize()` read
   metadata before writing it. *Fixed in our patch.*
3. `No images with suffix .png found` — the raw frames were already gone. *Open.*

*Worked around:* `batch_encoding_size = 1`. Slower, reliable. 50 episodes took a bit over three
hours of operator time.

### 9.4 Units

Our recording route ran in normalised units while every number in the VR mapping was in degrees.
Normalised −100..100 maps onto each joint's own calibrated range, so the error differed per joint
(wrist_roll +80 %, gripper −32 %). The operator felt it as "the shape is wrong, no gain fixes it".

- Decide `use_degrees` once and pass it on **every** route: teleop, record, replay, inference.
- Datasets recorded in different units cannot be mixed.
- With `use_degrees=true` the ±100 clamp in the motor code no longer applies; only
  `max_relative_target` remains, and it limits speed, not position.

### 9.5 Recording safety

- **Set `max_relative_target` (a per-step motion cap) on the recording route.** Ours had none, and
  an arm hit a bystander ([section 14](#14-safety-the-incident-and-what-it-taught)).
- **The reset period between episodes is live.** It runs the same control loop as recording,
  just without saving. The arms follow your hands just as hard.
- **Stiff or limp:** an arm that resists a nudge is still powered and will move again. One that
  sags is finished. During video encoding the arms are still but stiff.

### 9.6 Every 10 episodes, stop and look

`quality_gate.py` runs alongside recording and reports every 10 episodes; a FAIL pauses recording
until you choose Continue or Stop. Use the pause to ask:

- Are you rotating cup positions? Do not record 20 in a row at one spot.
- Is it the same path every time? Mixed demonstrations make the model output an average that may
  match none of them.
- Has the head view moved? Re-aim with the overlay.
- Were botched episodes discarded? Bad demonstrations are learned, not ignored.

Catching a problem here is far cheaper than finding after 50 episodes that one position has 4.

---

## 10. Stage 6 — Check the data

**Goal.** Prove the dataset can be loaded, the arm actually moved, few frames were clamped, and
the cup positions are evenly covered, before you pay for training.

**On the dashboard:** section **4 · Check data** (3.3). Best: verify every recording
automatically when it ends, and upload only a dataset that passes.

**Steps.**

1. `verify_dataset.py`: does it load the way training will load it?
2. `clamp_report.py`: what share of frames hit a limit? Our budget: 10 %.
3. `quality_gate.py --root <dataset dir>`: still frames, clamping and the other recording
   problems, episode by episode.
4. Count episodes per cup position by hand from your notes or the head-camera frames. Flag any
   position with far fewer than the others.
5. Upload to the Hub.

**Done when.** All four checks pass, and the episode count on the Hub matches what you recorded.

### 10.1 A dataset that looks complete and is not

A killed recording leaves `meta/`, three `.mp4` files and a `data/*.parquet`. It looks fine in a
file listing, in `du`, and even in the episode count in `info.json`. But a parquet file is only
finished when recording ends cleanly; until then it has **no footer** and cannot be read. This cost
us a full session, and many of our early dataset folders were unusable this way.

| What you see | Cause | Avoid it by |
|---|---|---|
| parquet has no footer | Process killed mid-recording | Not touching the buses during recording; stopping properly (9.2) |
| `meta/episodes` empty | Same; this index is written last | Same |
| PNGs left in `images/` | An episode was interrupted while encoding | Waiting through "saving" |
| 0 episodes | Left X never pressed, or it crashed at start | Pressing Left X after each episode; watching for the recording banner |
| Action size not 17 | Robot configured without head or wheels | All green on Check before recording |
| Clamp rate over 10 % | Operator kept pushing into the workspace edge | Lower `z_min` correctly, or move the cup closer |

### 10.2 What quietly ruins a dataset

| Thing | Why it matters |
|---|---|
| Head camera pose differs between sessions, or moves in an episode | The global view stops being a stable signal |
| Start pose differs between episodes | The model only works inside what it saw |
| Mixed gripper hardware, units or calibration | Same number, different physical action |
| Long motionless stretches | Clutch holds and pauses were 11–55 % of our frames |
| Many clamped frames | It teaches the model to push into the limit |
| A hand moving the object mid-episode | Only the robot may move the object |
| Inconsistent technique across episodes | The model learns the average of your styles |
| Too few object positions | The model memorises coordinates instead of looking |

### 10.3 Sharing

Upload to the Hugging Face Hub rather than passing folders around on USB sticks or cloud drives,
where files go missing and versions drift. `hf_transfer` speeds it up and `upload_folder` resumes.
Verify before uploading.

---

## 11. Stage 7 — Train a model

**Goal.** A checkpoint trained on enough passes over your data, with the same cameras and the same
task sentence it will see on the robot.

**On the dashboard:** section **5 · Train** (3.3): the hand-over check, a command generator and
the loss curve. Work out the number of passes before you pay: passes over the data =
steps × batch size ÷ total frames in the dataset.

**Steps.**

1. **Hand-over check ①**, before uploading. Five things the robot side must hand to training:
   the dataset name, the exact task sentence, the camera names and resolutions, the units
   (`use_degrees`) and the hardware generation. If the task sentence or the cameras do not match
   what the robot will send, the checkpoint is silently unusable: it loads, it runs, it just does
   not work.
2. **Build the training command** from those five things (a script or a dashboard button); do not
   type it by hand.
3. **Rent a GPU** (RunPod: Pods, not Serverless; RTX 4090; "RunPod PyTorch 2.x" template; 50 GB
   container disk). About $0.75 an hour; $10 is plenty for one run.
4. **Install torch first, then LeRobot, and verify CUDA** (11.2).
5. **Run a 40-step benchmark** (no checkpoint saved, nearly free). If it completes, the
   configuration is right.
6. **Run the real training** with `tee` to a log file.
7. **Push the checkpoint and its log to the Hub**, then press **Terminate** (not Stop).
8. **Pull the model** onto the Jetson (`huggingface-cli download <repo> --local-dir ...`).
9. **Hand-over check ②**, after training: camera count and resolution, task sentence.

**Done when.** The checkpoint is on the Jetson and check ② passes. A falling loss curve does *not*
mean it works on the robot; only Stage 8 can tell.

### 11.1 Do not train on the Jetson

Measured: 1.02 steps/s, so 20 000 steps takes 5.5 hours, and our last run died at 90 % with a full
disk. Worse, memory only allows a batch of 2, so 20 000 steps sees the data only about twice.

| Machine | Batch | 20 000 steps | Passes over the data |
|---|---|---|---|
| Jetson Orin Nano | 2 | ~5.5 h | ~2 |
| RTX 4090 (rented, our baseline) | 16 | ~2–3 h | ~16 |
| A100 40 GB (rented) | 64 | ~40–60 min | ~66 |

Batch 16 is the safe value on a 4090 with three cameras (decoded video fills memory fast).

### 11.2 Traps on the cloud GPU

```bash
# Install into /workspace (the volume), or it is lost when the pod stops
python -m venv --system-site-packages /workspace/venv && source /workspace/venv/bin/activate
export HF_HOME=/workspace/hf-cache PIP_CACHE_DIR=/workspace/.cache/pip
# ORDER MATTERS: torch first, then lerobot
pip install torch==2.11.0+cu128 --index-url https://download.pytorch.org/whl/cu128
pip install -U "lerobot[dataset,training,smolvla]" huggingface_hub
huggingface-cli login
apt-get update -qq && apt-get install -y -qq ffmpeg
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"   # must print ...+cu128 True
```

- **Install order.** pip only replaces a package when the current one does not satisfy a
  requirement. Install LeRobot first and it pulls the newest torch, built for a CUDA the pod's
  driver cannot run; `cuda.is_available()` quietly becomes False and training falls back to CPU or
  fails with an unclear error.
- **`--policy.scheduler_decay_steps` must equal `--steps`**, or the learning rate never fully
  decays, or bottoms out early and idles.
- **`--dataset.eval_split=0`** (use all the data). A 0.2 split took the last 20 % of episodes by
  number, and our episode numbers ran left to right by cup position, so the rightmost position got
  only 2 training episodes.
- **No `--rename_map`**; use `--policy.input_features=null --policy.output_features=null`. A crash
  with `rename_map` traced to a stale LeRobot on the pod.
- **Keep several checkpoints** (`--save_freq=2000`). The last is not necessarily best; pick by
  physical trials, not lowest loss.
- **`tee` the log.** The error message survives a lost terminal, and you can plot the loss from it
  later.
- **Terminate, not Stop.** Stop only powers off and the disk keeps billing. Terminate deletes
  everything, so confirm the checkpoint reached the Hub first.
- Video decoding: if `ffmpeg -decoders | grep cuvid` shows nothing, use
  `--dataset.video_backend=pyav`.

### 11.3 Other people's checkpoints

We surveyed the public XLeRobot checkpoints on the Hub. Few matched our 17-value action layout, and
none transferred:

- They are trained in normalised units tied to **their** calibration. The same number is a
  different angle on your robot.
- Camera names must match exactly, and camera poses and objects differ.
- Replayed through our calibration, one drove both elbows past their limits.

Expect to fine-tune on your own data. Pretraining saves some recording, not all of it.

---

## 12. Stage 8 — Run the model on the robot

**Goal.** Find out, safely and honestly, whether the model does the task on the real robot.

**On the dashboard:** section **6 · Run model** (3.3): pick a model, dry run, trials with result
buttons, replay a demo. The E-STOP stays on screen.

**Before you start:** e-stop under your hand (12.1), no glass or liquid, bystanders out of reach.

**Steps.**

1. **Pick the model and checkpoint.** Check that the task sentence matches training word for
   word (show both on screen side by side).
2. **Dry run.** Runs cameras, model and safety layer without moving the arm.
3. **Choose the speed.** 1.0 means "no larger step per frame than the biggest a human operator
   made", not "full speed". Start lower for a new model.
4. **Run trials.** After each one, mark it success, fail, or void (your setup mistake, kept out of
   the success rate). Put the cup 2–3 cm off the trained positions in at least 3 of 10 trials.
5. **Read the results:** success rate, clamped %, held %, and the wrist-camera frame at the moment
   the gripper closes.

**Done when.** You have a success rate over enough trials to believe it, and you know from 12.4
whether the misses are the model or the robot.

### 12.1 What "e-stop" actually means

From most to least reliable:

1. **Pull the 12 V power** (the barrel jack on each arm base). The only real e-stop. Not USB:
   USB carries data only, and the servos keep executing the last command. The arm drops, so
   support it. Put both plugs on a switched power strip within reach.
2. **A software E-STOP** (the starter's button, 3.2). Kills every job, then cuts torque on both
   buses. It travels
   over Wi-Fi, HTTP and the process scheduler: hundreds of milliseconds to seconds. A supplement,
   not a substitute.
3. **Ctrl-C in a terminal** stops at an unpredictable point. Not an e-stop.

### 12.2 The safety layer between model and servos

Every command from the model passes through `policy_safety.py`: reject NaN and absurd values →
zero the base, hold the head → clamp each joint to its calibrated limits → cap each joint's step
per frame → check the hand position (via forward kinematics) against the workspace box and
*reject and hold* if outside → reject commands computed from a stale camera frame. Fifteen
rejected frames in a row (about 0.5 s) aborts the run.

- Why the base and head are masked: a public checkpoint we tested commanded the head and all three
  base axes.
- Why forward kinematics: a model outputs joint angles, so a box in metres protects nothing unless
  you convert.
- Show the safety state (OK / clipped / held, and why) where the person at the robot can see it.

### 12.3 The task sentence must match training exactly

In our first trials, training said "Pick up the cup and place it down" (two phases); trials sent
"Grab the cup" (the first phase only). Half the task was removed, and the sentence was not even
logged, so it went unnoticed for two days. Success was also being scored on "did it grasp" while
the model had learned to place. Log the sentence with every trial.

### 12.4 Replay a demonstration before blaming the model

`safe_replay.py` sends one recorded episode's joint angles through the
same bus and safety layer, with no model loaded. It answers what no model run can: **is the robot
itself still the same as on the day you recorded?**

- Put the cup exactly where the reference frame shows it — replay is open loop and never looks.
- Replay grasps the cup → geometry is unchanged; the misses are the model's.
- Replay misses the same way → something physical moved (head, gripper, calibration); the model
  is not at fault.
- Mark a replay *void*; it is not the model's score.

Our record: three checkpoints failed (2/41, 0/23, 0/4); replay succeeded 2/2. Hardware fine, model
at fault.

### 12.5 "It tracks the cup but misses the grasp"

First physical trials: 0 successes in 14. The model clearly saw the cup and followed it when
moved, but aimed at the cup's centre, stopped above the rim and closed in mid-air.

Ruled out with measurements: the safety layer, step limits, head and wrist camera pose,
calibration drift, timing, units, port and camera identity.

What remained: **regression to the mean.** The decisive parts of a good grasp are small,
deliberate corrections: offset the wrist so one jaw lands on the cup's edge, sink below the rim
before closing. Those frames are furthest from the average trajectory, so a model that learns the
average fits them worst. What follows for recording:

1. **Exaggerate the key correction**, and do it in every episode. A barely sufficient 2 cm offset
   is noise to the training loss.
2. **Consistency beats quantity.** Fifteen disciplined episodes beat fifty in mixed styles.
3. **Vary object position enough** that looking is the only strategy that works.
4. **Judge on the critical frames, not the loss.** Pull the wrist-camera frame at the moment of
   closing from every episode and put them side by side.
5. Low loss is not success; "trained" is not "validated on hardware"; losses of different model
   types are not comparable.

### 12.6 Inference on the Jetson

| | CPU (`lerobot` env) | GPU (`train310` env) |
|---|---|---|
| SmolVLA, per frame | 2397 ms | 146 ms |
| Loading the weights | 3 min 50 s | ~25 s |

On the CPU every frame was older than the safety layer's 1 s limit and was rejected: the trial
could not run at all. Always launch models with `train310`. Switching to the
GPU exposed `.numpy()` called on GPU tensors; it needs `.cpu().numpy()`. SmolVLA's output is not
deterministic for the same input; do not expect a repeatable command stream.

---

## 13. When you change the hardware later

| You changed | Redo | Data |
|---|---|---|
| A servo | Its ID (alone on the bus), then joint calibration of that arm (7.1), then table calibration (7.2) | New group |
| The gripper | Gripper travel (`gripper_range.py`) and table height with the new tip (`measure_table.py`). Joint calibration, kinematics and VR mapping stay | New group; tag it with the gripper generation |
| The head camera mount or pose | Head preset and reference photo (9 step 2) | New group |
| `use_degrees` | Nothing on the robot | New group; cannot be mixed |

**Hardware configuration is part of a dataset's identity.** Same numbers on different hardware are
different physical actions; keep them apart. After a gripper change, also check the cup still fits:
thicker jaws reduce the opening.

---

# Part III — Reference

## 14. Safety: the incident and what it taught

### 14.1 The incident

During a recording session an arm struck a bystander. The chain:

1. The incremental VR mapping drifted, so the operator kept pressing "reset position".
2. Reset commanded both arms to the all-joints-zero pose, the **midpoint** of every joint, which
   from beside the robot looks like both arms flying open.
3. The recording route had **no per-step motion cap**. `max_relative_target` defaulted to `None`
   and the launcher never passed it. The practice route had always set it.
4. The operator believed the session had ended: no audio (no speaker), no clock in the headset, and
   a 2.5-minute video-encode gap during which the arms were still but powered.

### 14.2 What we changed, and recommend you start with

- `max_relative_target` (we used 15) on every route. Re-homing then *travels* instead of
  *snapping*.
- A large in-headset status panel: phase, seconds left, episode N of M, and whether the arms are
  **live** or **powered but still**.
- An anchored mapping that cannot drift, which removed the reason to press reset.
- Short default sessions. Five episodes × 120 s plus resets is 12.5 minutes on one button press.

### 14.3 Facts every operator must know

- **Stopping releases torque and the arms drop.** Lower or hold them first.
- **A still arm is not a finished session.** Stiff = powered and will move again. Limp = finished.
- **Bystanders stay outside arm's reach** of a powered robot, including during "pauses".
- First runs of anything new: low speed, empty workspace, no glass, no liquid, a person on the
  stop.

### 14.4 The base

- Wheel speed is latched in the servo. If the program dies, the base keeps rolling.
- **Shutdown order matters:** zero the wheels *before* disconnecting the right arm's bus, because
  the wheel commands travel over it. Ours was reversed and the base kept moving after a clean exit.
- Python's default terminate handling skips `finally` blocks. Add a handler.
- `kill -9` bypasses everything. Run an external watchdog (`base_watchdog.py`) that zeroes the
  wheels when the teleop process disappears.

---

## 15. Symptom lookup

| Symptom | Most likely cause | Go to |
|---|---|---|
| Arm sags or drops, and it is not the gearbox | Supply too weak: USB-C or USB-A power, not 12 V | [§4.1](#41-power) |
| Two servo IDs missing right after a servo swap, `COMM_RX_CORRUPT` | Duplicate ID 1 | [§4.2](#42-servo-ids-and-eeprom) |
| Servo settings correct today, factory-fresh tomorrow | EEPROM `Lock` was 1 | [§4.2](#42-servo-ids-and-eeprom) |
| Positions outside 0–4095, torque limit 59395, odd model number | Reading with the wrong protocol (byte order) | [§4.2](#42-servo-ids-and-eeprom) |
| `connect()` fails on a motor model-number check | Upstream LeRobot does not accept your servos' reported model | [§4.2](#42-servo-ids-and-eeprom) |
| Camera cable wound around the head mount | Head servo in velocity mode; pan limit not set from the cable | [§4.3](#43-head-and-wheels) |
| Whole bus disappears, `device descriptor read/64, error -32` | Bad adapter board, or a stalling motor disturbing the 12 V rail | [§4.4](#44-adapter-boards-and-usb) |
| Camera vanishes from `lsusb` under load | Bus-powered hub | [§4.4](#44-adapter-boards-and-usb) |
| `torch.cuda.is_available()` is False on the Jetson | Generic PyPI wheel, wrong env | [§5.1](#51-environments) |
| `lerobot-*` command exists but crashes on import | You are in `(base)`; a broken copy is first on PATH | [§5.1](#51-environments) |
| `cannot import name 'Dataset' from partially initialized module 'datasets'` | Running `record.py` by path | [§5.2](#52-lerobot-and-xlerobot-quirks-in-the-version-we-used) |
| Arm moves to a wildly wrong pose at connect | Ports crossed, so the wrong calibration is loaded | [§6.1](#61-serial-buses-never-trust-the-port-name) |
| `Port is in use!`, `device reports readiness to read but returned no data` | Two programs on one bus | [§6.2](#62-one-program-per-bus) |
| Third camera gives a blank image, no error | USB 2.0 bandwidth: use MJPG and lower one resolution | [§6.3](#63-cameras) |
| Left and right wrist camera swap between boots | `/dev/videoN` is not stable; identical serials break `by-id` | [§6.3](#63-cameras) |
| Arm droops for a second, recovers, repeats | Servo tripping its own overload protection: gearbox friction | [§6.4](#64-an-arm-droops-and-recovers-over-and-over) |
| One joint much hotter than its twin on the other arm | Same: friction or a stall | [§6.4](#64-an-arm-droops-and-recovers-over-and-over) |
| Servos heat while nobody is driving | Teleop started before the headset; gripper commanded past its stop | [§6.5](#65-heat) |
| Joint stalls against its stop after calibration | Calibrated range recorded as a full turn (0–4095) | [§7.1](#71-joint-calibration) |
| Calibration "finished" in 20 s without asking you to move anything | You pressed ENTER instead of `c` | [§7.1](#71-joint-calibration) |
| Cup on the table is unreachable, or the gripper drives into the table | `z_min` at its default, or measured with the gripper horizontal | [§7.2](#72-table-calibration) |
| Positions in metres are far off | Forward and inverse kinematics are not inverses | [§7.3](#73-kinematics-check-before-you-trust-any-cartesian-number) |
| Quest cannot reach the VR page at all | Campus Wi-Fi client isolation | [§8.1](#81-network) |
| Quest browser refuses the HTTPS page | Expired or SAN-less certificate, or the IP changed | [§8.1](#81-network) |
| Text panels in the headset are invisible | Font fetched from a CDN; no glyphs for non-ASCII | [§8.1](#81-network) |
| Practised buttons do something else while recording | Two teleop programs with different layouts | [§8.2](#82-know-which-program-you-are-driving) |
| Both arms jump when VR data starts | Absolute mapping, or arms not initialised from their real pose | [§8.3](#83-both-arms-jump-when-vr-starts) |
| Arm ignores the first move after a pause | Jump guard comparing distance instead of speed | [§8.4](#84-the-arm-stalls-after-i-pause) |
| "Forward reach turns the arm", "up draws an arc" | A coordinate transform applied twice | [§8.5](#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other) |
| "Backing off is smooth, pushing forward freezes" | Target accumulating outside the workspace envelope | [§8.5](#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other) |
| One arm ignores your hand completely | It is parked on purpose ("arms following VR" setting) | [§8.5](#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other) |
| Gripper never fully closes, or looks dead | Hardcoded open/close values; trigger messages dropped | [§8.6](#86-gripper) |
| Button presses ignored, or work once then never again | Events polled too slowly; latch never cleared | [§8.7](#87-buttons) |
| Recording left torque on and the data truncated | Process killed instead of stopped | [§9.2](#92-stopping-correctly) |
| Session crashes at the very end with `'NoneType' object is not subscriptable` | Batched video encoding | [§9.3](#93-video-encoding-and-the-end-of-session-crash) |
| Recorded wrist turns too far, gripper closes too little | Normalised units vs degrees | [§9.4](#94-units) |
| Dataset has mp4s and parquet but will not load | Process was killed: parquet has no footer | [§10.1](#101-a-dataset-that-looks-complete-and-is-not) |
| `torch.cuda.is_available()` False on the rented GPU | LeRobot installed before torch | [§11.2](#112-traps-on-the-cloud-gpu) |
| One cup position barely represented after training | `eval_split` cut off the last episodes | [§11.2](#112-traps-on-the-cloud-gpu) |
| Someone else's checkpoint drives the arm past its limits | Trained on their calibration and units | [§11.3](#113-other-peoples-checkpoints) |
| Model does only half the task | Task sentence differs from training | [§12.3](#123-the-task-sentence-must-match-training-exactly) |
| Model follows the cup but closes in mid-air | Regression to the mean on the last centimetres | [§12.5](#125-it-tracks-the-cup-but-misses-the-grasp) |
| Every model frame rejected as stale | CPU inference is slower than the safety timeout | [§12.6](#126-inference-on-the-jetson) |
| Base keeps rolling after the program exits | Shutdown order; `kill -9` | [§14.4](#144-the-base) |

---

## 16. The twelve rules

If you read nothing else:

1. **Identify the serial buses every session.** `/dev/ttyACM*` numbers swap between boots. Count
   servos instead (ours: 8 = left bus, 9 = right bus). Crossing them loads one arm's calibration
   onto the other with torque on.
2. **One program per serial bus.** Two processes on one bus crashed a recording and dropped both
   arms onto the table.
3. **High current at low load is friction, not power.** Measure before buying a bigger supply.
4. **Never raise `Overload_Torque` to stop an arm drooping.** The servo is protecting itself.
5. **EEPROM writes need `Lock = 0`, then a power cycle to prove they stuck.**
6. **A new servo is ID 1.** Set its ID with nothing else on the bus.
7. **Set a per-step motion cap (`max_relative_target`) on every route that moves the arms**,
   recording included. Ours had none on the recording route and an arm hit a bystander.
8. **A still arm is not a finished session.** Stiff = still powered and will move again. Limp =
   finished.
9. **Record 2 episodes, stop, verify, then record the real batch.** A dataset folder can look
   complete and be unreadable.
10. **Hardware configuration is part of dataset identity.** New gripper, new units, new camera
    pose: new dataset group. Do not mix.
11. **Keep the head camera locked and in the same pose every session.** It is the least controlled
    variable in the setup.
12. **Version every patch you make to `~/lerobot` or `~/XLeRobot`.** Those trees are not yours;
    a `git pull` or re-clone erases load-bearing fixes.

---

## 17. Session checklists

**Before powering on**

- [ ] Workspace clear; no glass or liquid for untested behaviour; bystanders out of reach
- [ ] Arms resting low or supported
- [ ] 12 V supply connected to each arm base; cameras on the powered hub
- [ ] Head camera cable has slack through the full pan range
- [ ] Both 12 V plugs within reach (switched power strip)

**Before teleop or recording**

- [ ] Robot status all green: buses 8 + 9, about 12 V, temperatures normal, cameras present
- [ ] No other process on the buses or cameras
- [ ] Table calibration applied (or restored) for this table and gripper
- [ ] Base watchdog running if the base is powered
- [ ] Headset on the hotspot, page open, hand data flowing
- [ ] Operator can state this route's buttons and whether it has a clutch and a workspace limit
- [ ] Motion cap set; `use_degrees` as intended
- [ ] Head aimed and matching the saved preset
- [ ] Task sentence picked from the list; dataset name new
- [ ] (Recording) 2-episode trial recorded and verified

**Before running a model**

- [ ] Hand-over check ② passed: cameras and resolution, task sentence
- [ ] Model launched with the CUDA env (`train310`)
- [ ] Dry run done
- [ ] Hand on the 12 V plugs, not the keyboard

**After**

- [ ] Session ended through the recorder's own stop; arms limp
- [ ] Dataset verified, then uploaded
- [ ] Hardware generation, units and anything unusual noted in the collection log
- [ ] Servo temperatures checked on a quiet bus
- [ ] Any change made in `~/lerobot` or `~/XLeRobot` copied into version control
- [ ] Cloud GPU terminated (not stopped) once the checkpoint is on the Hub

---

## 18. Working with AI coding assistants on a robot

Much of this project was built with Claude and Codex. They found many of the fixes above, and
they also caused some of the faults. Rules we arrived at:

1. **Measurements beat files; files that agree may share one wrong ancestor.**
2. **An assistant must never touch a serial bus on its own while the robot is in use.** One did,
   mid-recording, and both arms fell. Enforce it in code ([§6.2](#62-one-program-per-bus)).
3. **Do not let it "fix" a shared layer to cure one consumer.** That scrambled the recording
   mapping ([§8.5](#85-directions-are-scrambled-or-smooth-one-way-frozen-the-other)).
4. **Ask the operator a direct question instead of inferring from pixels.** "Which side of the
   camera are you standing on?" would have saved an evening of sign-flipping.
5. **A self-built measurement tool is not ground truth** until its own assumptions are checked.
6. **Have it restate numbers and their physical meaning before writing CAD or changing limits**,
   with a prediction you can verify without tools.
7. **It must not present its own inference as something the operator said.**
8. **Separate "code changed", "tested offline" and "verified on the robot" in every status note.**
   Stale claims of "done" were a recurring cost.
9. **Check which copy of a file actually runs.** We had four copies of one teleoperator and two
   live copies of one VR module reached by different import paths. Resolve imports at runtime;
   do not merge copies because they look like duplicates.
10. **Keep one "current status" file that wins over older notes**, and correct it in place.

---

## 19. Operator notes — add yours here

Things only someone standing at the robot knows. Add freely; date each entry.

Already recorded from the operator:

- **Cup grasp technique:** the jaw opens to one side, so aiming the arm's axis at the cup centre
  is wrong. Offset the axis so the fixed jaw lands on the cup's edge, sink the wrist below the rim,
  then open and push forward.
- **The right grip button is a clutch** on our recording route: hold it and the arm freezes while
  you reposition your hand, like lifting a mouse. Found by accident; it was not documented.
- **Screw holes on the real gripper are 10.0 mm apart**, not the 12.0 mm in the source file.

To fill in:

- [ ] Which cables and connectors worked loose, and how you secured them
- [ ] Screws that needed thread-lock or regular re-tightening
- [ ] Anything about transporting the robot and what had to be redone on arrival
- [ ] Battery behaviour on demo day (runtime, which port, any brownouts)
- [ ] Quest quirks: tracking loss, lighting, guardian, sleep timeout, controller batteries
- [ ] Parts worth having as spares
- [ ] Anything you would tell a new teammate in the first five minutes

---

## How this repo is built

| Path | What it is |
|---|---|
| `README.md` | This guide. The source of truth |
| `scripts/` | The tools as they ran on our rig, cleaned up for sharing (paths made relative to this repo) |
| `scripts/catalog.json` | One entry per script: purpose, why, usage, what to adapt. Source of `SCRIPTS.md` and of the dashboard's script notes |
| `configs/teleop_safety.yaml` | An example workspace envelope. The numbers are for our table: measure yours (Stage 3) |
| `starter-dashboard/` | A minimal robot control dashboard to build your own from (section 3) |
| `tools/dashboard.html` | Template for the reading dashboard (the GitHub Pages site, not the robot control dashboard) |
| `tools/build.py` | Generates `SCRIPTS.md` and `docs/index.html`. Standard library only |
| `tools/step_images.json` | Which example photo goes on which step card of the Workflow board. Photos are in `docs/img/` |
| `docs/index.html` | The reading dashboard. Self-contained: open it straight from disk, or serve `docs/` with GitHub Pages |

On the Workflow board every step is a card you can tick, and you can attach your own photos to
any step. Ticks and photos are kept in your browser on that device (localStorage and IndexedDB).
Nothing is uploaded, and clearing the browser's site data removes them. To add an example photo
for everyone, put it in `docs/img/`, add a line to `tools/step_images.json` and rebuild.

After editing the guide, the catalog or the step images, rebuild:

```bash
python tools/build.py
```
