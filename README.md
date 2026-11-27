# Multi-Robot System for Hospital Pharmacy Automation

A low-cost, three-robot system that moves a prescribed medicine from a pharmacy shelf to a hospital ward with no human handling in between. A rail-mounted arm picks medicine strips, a 3D-printed carousel buffers them and releases them only when the delivery robot is in place, and a tracked robot carries the order to the ward, waits for a nurse to confirm receipt, and returns. A single Python application records every prescription line and every pick, and coordinates all three robots over Wi-Fi.

Developed as the UE23CS441A Capstone Project Phase-3 at the Department of Computer Science and Engineering, PES University, Bengaluru (Aug – Nov 2026, Team 73).

---

## Table of Contents

- [Motivation](#motivation)
- [Key Features](#key-features)
- [System Overview](#system-overview)
- [The Three Robots](#the-three-robots)
- [Order-to-Delivery Workflow](#order-to-delivery-workflow)
- [Repository Structure](#repository-structure)
- [Hardware Requirements](#hardware-requirements)
- [Software Requirements](#software-requirements)
- [Installation and Setup](#installation-and-setup)
- [Running the System](#running-the-system)
- [Robot HTTP Interfaces](#robot-http-interfaces)
- [R3 Navigation Software](#r3-navigation-software)
- [Safety and Security](#safety-and-security)
- [Testing](#testing)
- [Results](#results)
- [Known Limitations](#known-limitations)
- [Future Work](#future-work)
- [Documentation](#documentation)
- [Team and Acknowledgements](#team-and-acknowledgements)
- [License](#license)

---

## Motivation

Hospital pharmacies still move most medicines by hand. A pharmacist picks each item from a shelf, and a nurse or porter carries the order to the ward. Each manual step adds a chance of error, takes staff time away from patients, and delays delivery. Commercial pharmacy automation is sold as separate products (a picking cabinet, a corridor delivery robot, a ward dispensing cabinet), each with its own records, and the step between them is usually still done by a person.

This project treats picking, hand-off, delivery and receipt as one continuous, tracked workflow driven by a single prescription and recorded in a single log. It is also built from hobby-grade parts, a 3D printer and an off-the-shelf tracked robot, with software that needs nothing beyond Python, so that smaller hospitals and teaching laboratories can reproduce it and upgrade each stage independently.

> **Status:** Research prototype. It has been demonstrated in simulation and in a laboratory set-up. It is **not** a certified medical device and has **not** been tested in a clinical environment.

## Key Features

- **End-to-end pipeline** from shelf to ward, with an explicit, gated hand-off between every pair of robots.
- **Hand-off gate:** the carousel releases a medicine only when the delivery robot reports that it is docked under the chute.
- **Complete audit trail:** every prescription line and every pick attempt is logged in SQLite with start time, end time, result and message.
- **Atomic stock claiming:** two runs can never pick the same unit.
- **Failure handling by retry or clear stop:** lost network replies are retried, a device is marked offline only after repeated failures, and a STOP control on every page halts all robots.
- **ROS-free navigation stack** for the tracked robot, running on a Raspberry Pi 5, with LiDAR-only localisation.
- **Clearance-aware route planning** and a dynamic window planner that passes narrow doors.
- **Browser-based interfaces** for doctors, pharmacy staff, robot status and manual control, plus an operator console on the delivery robot.
- **Standard-library application:** the pharmacy application uses only the Python standard library.
- **Simulation with a fitted sensor model:** a LiDAR model reproduces faults observed on the real robot (sweep time, dropouts, self-returns, pulling tracks).

---

## System Overview

The system has two layers. The **pharmacy application** on a laptop is the only component that knows a whole prescription. It owns the database, serves the web pages, and commands each robot. The robots never talk to each other. Every hand-off passes through the application, which keeps the process explicit and loggable.

```
                    +-----------------------------------+
                    |   Pharmacy application (laptop)   |
                    |  Python, SQLite, web pages :8800  |
                    +----+--------------+---------------+
                         |   HTTP/JSON over 2.4 GHz Wi-Fi
          +--------------+------+       |        +-------------------+
          |                     |       |        |                   |
  +-------v-------+     +-------v-------v--+     +-v-----------------+
  | R1 Rail + arm |     | R2 Carousel       |     | R3 Delivery robot |
  | ESP32 + arm   |     | ESP32 + stepper + |     | Raspberry Pi 5 +  |
  | on linear rail|     | servo shutter     |     | motor ESP32 + LiDAR|
  +---------------+     +---------+---------+     +---------^---------+
                                  |  chute (opens only when  |
                                  +----  R3 reports docked) -+

  Medicine path:  shelf rack -> R1 arm -> R2 funnel -> R2 compartment
                  -> R2 chute -> R3 container -> ward -> nurse -> return
```

The pharmacy application also serves the R3 operator console through R3's own web server, so a staff member can drive or map the robot from any browser on the network.

---

## The Three Robots

| Unit | Role | Main hardware | Controller |
|------|------|---------------|------------|
| **R1** | Retrieval. Picks a strip from the slot named in the database and drops it over R2's funnel. | Waveshare RoArm-M2-S (4-DOF arm, about 0.5 m reach, 0.5 kg payload) on a 1 m belt-driven linear rail; NEMA 17 stepper; GT2 belt; limit switches at both ends | ESP32 running rail firmware (v18) |
| **R2** | Hand-off buffer. Holds picked medicines in six numbered compartments and releases them down a chute on request. | 3D-printed rotor (400 mm, six compartments), funnel, shutter sector driven by an MG996R servo through a 50:20 gear pair, 30° chute; NEMA 17 stepper at 1/8 microstepping | ESP32 running carousel firmware (v6) |
| **R3** | Delivery. Docks under the chute, carries the order to the named ward, waits for receipt, and returns. | Waveshare UGV Beast tracked base, Raspberry Pi 5, 360° D500 LiDAR (10 Hz, 12 m), motor ESP32, open container behind the body | Python navigation agent on the Pi 5 (version 1.6.0) |

The R2 design was chosen over three alternatives during Phase 3 (a linear sorter, a gantry, and a fixed funnel). The carousel has two actuators and no linear guides, and its fill and discharge stations are two angles of the same disc. Its estimated cost was about INR 3,000, against INR 12,000 to 22,000 for the gantry.

---

## Order-to-Delivery Workflow

1. **Prescribe.** A doctor writes a prescription with patient, ward (and optional bed) and one or more medicines with quantities. The application stores it as one line per medicine.
2. **Check R3.** Before each pick, the application checks that R3 is docked under the chute. If R3 is elsewhere, it is sent to dock and the pick waits.
3. **Pick.** For each unit, the application claims the next waiting line and an enabled slot with stock. R2 turns an empty compartment under the funnel, the rail carries the arm to the slot, the arm picks one strip, and the rail moves to the drop position at the end of the rack, where the arm releases the strip over the funnel.
4. **Record.** The application records which compartment holds which medicine (`r2_bins`), lowers the stock by one, and writes the pick to the log.
5. **Hand off.** When the last medicine of the prescription is in R2, the application checks again that R3 is docked. R2 then empties each loaded compartment: it turns 180° to the discharge side, opens its shutter, and the medicine slides down the chute into R3's container.
6. **Deliver.** The application sends R3 to the ward. A nurse takes the medicines and presses **Received** on the robot's page or in the application. R3 drives back and docks, and the next prescription can start.

If the application is stopped at any point, STOP halts the rail, arm, R2 and R3. Lines left in picking return to waiting, and the interrupted prescription is sent again after Start.

---

## Repository Structure

> The file names below are taken from the project report. Confirm them against the repository before publishing and adjust any that differ.

```
.
├── pharmacy_server_v22.py     # Pharmacy application: web server, database, run loop, robot clients
├── README.md
├── docs/                      # Project report and supporting documents
├── tests/
│   └── run_tests.py           # Test runner (sections for each subsystem)
├── r3agent/                   # R3 navigation agent (Python package, NumPy)
│   ├── agent.py               # Main process, threads, console WebSocket and web server
│   ├── lidar.py               # D500 LiDAR driver
│   ├── esp32.py               # Motor ESP32 driver
│   ├── serialport.py          # Serial link handling
│   ├── lidarpose.py           # Pose from circular correlation and encoder distance
│   ├── estimator.py           # Scan-to-map matching
│   ├── mapper.py              # Log-odds occupancy grid, saving, loading, relocalisation
│   ├── routeplan.py           # A* with clearance cost, corner memory, straightening
│   ├── localnav.py            # Dynamic window planner and learned policy prior
│   ├── webots/                # Navigation core developed in Webots (included unchanged)
│   ├── guard.py               # Collision guard on the robot outline
│   ├── turncheck.py           # Whole-turn check for the asymmetric outline
│   ├── deliver.py             # Places, orders, docking, Received
│   ├── trips.py               # Trip planning and queue
│   ├── robotapi.py            # HTTP API used by the pharmacy application
│   ├── sim.py                 # Simulated base, floor plans and LiDAR model
│   ├── camera.py              # Camera picture (depth sensing off by default)
│   ├── camworker.py
│   ├── helper.py              # Privileged helper: updates, Wi-Fi
│   ├── wifi.py
│   └── config.py              # Configuration
└── firmware/                  # ESP32 firmware for R1 (rail, v18) and R2 (carousel, v6)
```

**Module sizes (from the report):** the pharmacy application is about 2,800 lines in one file; the R1 rail firmware about 580 lines; the R2 carousel firmware about 700 lines; the R3 agent about 16,600 lines with about 5,200 lines of tests.

---

## Hardware Requirements

| Subsystem | Requirement |
|-----------|-------------|
| **Shelf rack** | 90 cm wide, with a 1 m linear guide and carriage. Medicines in open-top containers, one medicine per container. |
| **R1** | Belt (GT2) and stepper drive with homing switches at both ends; four-DOF arm with Wi-Fi interface; ESP32 controller; 12 V supply. Measured usable rail travel: 94 cm. |
| **R2** | Printed rotor with six compartments, funnel, discharge opening, shutter and chute; NEMA 17 stepper with A4988 driver; MG996R servo for the shutter; ESP32 controller. The printer bed must be at least 180 mm. |
| **R3** | Waveshare UGV Beast tracked base (232 × 197 mm, top speed 0.35 m/s); Raspberry Pi 5; D500 LiDAR; motor ESP32; open container fixed behind the body; battery pack (about 12 V). |
| **Server** | Laptop with Wi-Fi able to host a 2.4 GHz hotspot, and a browser for the pages. |

**Wiring notes:**
- Both ESP32 firmwares use an A4988 driver on the same STEP, DIR and ENABLE pins (D25, D26, D27). The rail's microstepping is 1/16 (80 steps per mm). R2's is 1/8 (1600 steps per revolution).
- R1 limit switches are on D32 (left, home) and D33 (right, end of travel). They are wired to normally-open contacts with the internal pull-up, so *pressed* reads low.
- The R2 shutter servo is on D13.
- R2 power: a 12 V 5 A adapter feeds the A4988 motor supply. An LM2596 buck converter at 5.0 V powers the ESP32, and an XL4015 at 6.0 V powers the servo. The servo is not fed from the ESP32's 5 V pin, because its stall current (about 2.5 A) can cause voltage sag and resets.
- Full pin tables, the component list and datasheet summaries are in the report's appendices.

## Software Requirements

| Layer | Technology |
|-------|-----------|
| Pharmacy application | Python 3 standard library only; SQLite with write-ahead logging; single-file web interface served by the program |
| R1 and R2 firmware | Arduino framework for ESP32 (board: ESP32 Dev Module); FastAccelStepper; ESP32Servo (R2); WebServer and WiFi libraries |
| R3 agent | Python 3.7 or newer; NumPy; runs as a systemd service; console in a browser; no ROS |
| Simulation | Webots R2025a (for R1, R2 and early R3 experiments); the R3 simulator included in the agent |
| CAD | Scripts that check printed parts before printing (103 geometric checks) |

---

## Installation and Setup

### 1. Clone the repository

```bash
git clone https://github.com/Tialy/Multi-Robot-System-for-Hospital-Pharmacy-Automation.git
cd Multi-Robot-System-for-Hospital-Pharmacy-Automation
```

### 2. Pharmacy application (laptop)

No third-party packages are needed for the application itself.

```bash
python3 --version     # Python 3 required
```

The database `pharmacy.db` is created on first run, in write-ahead-logging mode.

### 3. Firmware (R1 and R2)

1. Install the Arduino IDE (or the Arduino CLI) with the ESP32 board package.
2. Select board **ESP32 Dev Module**.
3. Install the libraries **FastAccelStepper** and **ESP32Servo**.
4. Open the R1 rail firmware (v18) and flash it to the rail's ESP32, then the R2 carousel firmware (v6) to the carousel's ESP32.
5. Set the Wi-Fi network name and password in the firmware to match the laptop hotspot.

> The firmware versions must match what the application expects. The application checks this at start-up and reports any mismatch.

### 4. R3 agent (Raspberry Pi 5)

```bash
# On the Raspberry Pi 5, with NumPy installed
pip3 install numpy
# Copy the r3agent/ package to the robot, then run it as a service (systemd)
```

The agent runs as a systemd service. Updates can be installed from the R3 console's System tab, with a health check and automatic roll-back if the new version does not answer.

### 5. Verify the install

Run the test suite (see [Testing](#testing)) before connecting any hardware.

---

## Running the System

### Start the network and devices

1. Switch on R1 (rail ESP32 and arm), R2 and R3.
2. Start the laptop's Wi-Fi hotspot on the **2.4 GHz** band. Devices join it and take their addresses.

| Device | Address on the hotspot |
|--------|-----------------------|
| Rail (R1 ESP32) | `192.168.137.50` |
| Carousel (R2 ESP32) | `192.168.137.51` |
| Delivery robot (R3) | `192.168.137.4` |
| Arm (R1) | found automatically by the application |

### Start the pharmacy application

```bash
python3 pharmacy_server_v22.py --net 192.168.137
```

Options:

| Flag | Effect |
|------|--------|
| `--net 192.168.137` | Network prefix used to find the devices |
| `--share --pin 1234` | Lets other devices open the pages after entering the PIN |
| `--no-r3` | Starts without handing medicines to R3 |

The application serves its pages on **port 8800** and opens them in the browser.

### Initial checks

1. On the **Robots** page, confirm that the rail, arm, R2 and R3 tiles are online. Press **Home** to find the rail's 0 mm position.
2. On the **Control** page, set the compartment under the funnel with **Set zero** if R2 was moved by hand.
3. On the R3 console (`http://<R3 address>:8080`), confirm that R3 is on the map ("R3 is on the map"). If not, use **Place R3**.

### Pharmacy pages

| Page | Purpose |
|------|---------|
| **Doctor** | Write prescriptions: patient, ward, medicines and quantities |
| **Pharmacy** | Maintain medicines, slots (rail position in mm and stock) and stock |
| **Robots** | Status of each robot; Start, pause, homing; Received button on the R3 tile |
| **Control** | Move the arm, rail and R2 by hand; teach slot positions by clicking a slot |
| **Log** | Time-ordered record of every pick attempt and its result |

A **STOP** button is in the top bar of every page.

### Running a prescription

1. On the **Pharmacy** page, add medicines and their slots once. Teach each rail position on the **Control** page by moving the carriage to the container and pressing **Use this position**.
2. On the **Doctor** page, write the prescription and press **Save**.
3. On the **Robots** page, press **Start**. The Run panel shows the line being picked. R3 is sent to dock if needed.
4. When R3 arrives at the ward, take the medicines and press **Received** on the R3 tile or on the R3 console. R3 drives back and docks.
5. Review picks and their results on the **Log** page.

### Stopping and recovering

Press **STOP** in the top bar. This halts the rail, arm, R2 and R3, and the line being picked returns to waiting. After fixing the cause, press **Start**. The interrupted prescription is sent again once R3 is back under the chute.

If a device shows offline, wait a few seconds (a device is marked offline only after repeated failures), then restart it from the **Robots** page.

### R3 operator console

Served by R3 itself, at `http://<R3 address>:8080`.

| Tab | Use |
|-----|-----|
| **Drive** | Joystick, speed limits, collision-guard status, live camera picture, E-STOP |
| **Map** | Live map from the LiDAR; Place R3; line up the map; start-up choice (Ask, Continue the map, Fresh map) |
| **Deliver** | Teach places (pharmacy, wards); create orders; see the trip as steps; Pause, Skip this stop, Terminate the queue |
| **System** | Software update (upload a zip, Install and restart), Wi-Fi, restart, shutdown |

---

## Robot HTTP Interfaces

All robots are commanded with plain HTTP GET requests and answer in JSON within about one second. A command returns **200** if it was accepted, or **409** with a reason if it was refused. Every status reply carries the same fields.

### Rail (R1 ESP32, firmware v18)

| Request | Effect |
|---------|--------|
| `/status` | Position (mm), target, state (idle, homing, moving, measuring, error), homed, both switches, travel, error text, signal strength |
| `/home` | Fast to the left switch, back off 3 mm, slow second touch (that click is 0 mm), park at 5 mm |
| `/move?mm=X&hb=1` | Move to X mm. With `hb=1` the move stops if the controller hears nothing for 2 s |
| `/toright?hb=1` | Drive to the right limit switch (the drop position over R2), slowly for the last 8 mm |
| `/measure` | Drive to the right switch and store the usable travel length |
| `/stop`, `/release`, `/restart` | Stop; motor off so the carriage can be moved by hand; restart the board |

### Carousel (R2 ESP32, firmware v6)

| Request | Effect |
|---------|--------|
| `/status` | State, busy flag, message, error, compartment at the funnel, compartment at the chute, shutter, last drop, drop count |
| `/setzero` | Declares compartment 1 to be under the funnel (kept through power-off) |
| `/load?comp=k` | Turn compartment k under the funnel to receive a medicine |
| `/dropcomp?comp=k` | Turn k to the chute (180°), wait 2 s, open the shutter 2 s, close |
| `/tochute?comp=k`, `/flap` | Turn k to the chute with the shutter closed; then open the flap, wait and close it |
| `/run`, `/stop`, `/restart` | Single drop cycle (older); stop; restart the board |

### Delivery robot (R3 agent 1.6.0, port 80)

| Request | Effect |
|---------|--------|
| `/status` | Reports only; never moves. Returns `state`, `docked`, `busy`, `msg`, `battery`, `err` |
| `/dock` | Drives under R2's chute (the main pharmacy place) and stops. 200 when started, 409 if it cannot |
| `/deliver?rx=12&ward=Ward%203` | Takes what it holds to that ward. 409 unless docked |
| `/received` | Medicine taken at the ward; R3 returns under the chute. 409 if not waiting |
| `/stop`, `/restart`, `/wards` | Stop all motion (always 200); restart the agent; list wards on the map |

### Quick manual checks

```bash
curl http://192.168.137.50/status     # rail: position, switches, state
curl http://192.168.137.50/move?mm=200
curl http://192.168.137.51/status     # carousel: compartment at funnel and chute
curl http://192.168.137.51/dropcomp?comp=2
curl http://192.168.137.4/status      # R3: state, docked, battery
curl http://192.168.137.4/dock        # R3: drive under the chute
```

---

## R3 Navigation Software

R3 runs one Python process that owns the serial links to the motor ESP32 and the LiDAR, and runs mapping, planning and control at 10 Hz. The navigation core (grid, planner, path follower and policy) is the code developed in Webots. It is included unchanged, and its file hashes are checked by the tests, so what is tested in simulation is what runs on the robot.

### Localisation without a gyroscope

The gyroscope on this unit drifts and reports turns with the wrong sign, and with it in the loop the map rotated while the robot stood still. Pose is therefore estimated from the LiDAR alone:

- The rotation between consecutive scans is found by circular correlation of the two 360-bin range profiles. Distance travelled comes from the track encoders.
- The result is refined by a correlative scan-to-map match over a window of ±12 cm and a few degrees.
- If the robot does not move, two scans in a row are identical, so the pose stays where it is.

### Map rules

The map is a log-odds occupancy grid with 5 cm cells. A plain update erased walls on the real robot, because beams with no return were traced as free floor out to the sensor's range. Four rules correct it:

1. Only beams with a return farther than 0.2 m update the map. Beams with no return, and returns from the robot's own parts, are dropped.
2. Each point is placed from the pose the robot had at that instant of the 0.1 s sweep.
3. No cell within one cell of a return from the same scan is marked free.
4. A cell that is already known on strong evidence (|L| ≥ 1.0 within 2 m) keeps its value, which stops the walls from thickening on every pass.

A scan is added to the map only if it matched, or if few of its beams cross known walls and few end in known free space. After 30 rejected scans in a row, the robot declares itself lost and pauses the delivery. The map saves every 30 s and is reloaded after a restart.

### Relocalisation after restart

At start-up, the robot searches the saved map near its last pose, at the pharmacy and at home, first within ±30° of the saved heading and then at any heading. A pose is accepted only if at least 70% of beams fit, the best fit beats any heading more than 45° away by 0.15, and no more than 10% of beams pass through occupied cells. The search waits for a complete scan.

### Route planning

Routes use A* with a clearance-aware cost. Each metre of route is charged according to its distance *d* from the nearest wall:

> c(d) = 1 + w · ((C − d) / (C − m))²  for m < d < C, and c = 1 for d ≥ C, with m = 0.20 m, C = 0.60 m and w = 2.

The cost keeps the robot in the middle of corridors. Where the robot has previously got stuck at a corner, the planner remembers the spot and steers later routes away from it.

### Local planning with a learned prior

Ten times a second, the dynamic window planner generates about 100 reachable velocity pairs, simulates each for 1.5 s, rejects any whose footprint would touch a LiDAR return before the robot could stop, and scores the rest. The score combines closeness to a pure-pursuit command, progress along the route, clearance, and smoothness. A dueling double deep Q-network policy (119,816 parameters, trained in Webots with a three-stage curriculum) adds a small preference term. **The policy can tilt the choice among safe commands but cannot issue a command of its own.** Its results are reported honestly in [Results](#results).

### Adaptations for the tracked base

- The tracks pull unevenly, so the planner learns a constant turn-rate trim while driving and stores it beside the map.
- Where clearance is under 0.38 m, a narrow mode lowers speed to 0.10 m/s, shortens look-ahead to 0.22 m, and stops and turns on the spot for corners sharper than 35°.
- The left track jams if it runs backwards for long, so the planner prefers pivoting on the left track and backs out only as far as the track allows.

### Docking and trips

Places are taught by driving the robot to them and saving the pose. To dock, the robot follows a route to the pharmacy pose, creeps at no more than 0.08 m/s until within 2.5 cm, and turns to the taught heading within 3°. The hand-off is considered **docked** only when R3 is within 12 cm and 6° of the taught pose, stopped, and not on a trip.

Orders are queued, urgent first. One trip carries up to four orders and visits wards in the order that gives the shortest route on the map. If the software restarts mid-trip, the orders on board are kept and the queue is held until an operator confirms what the robot is carrying.

### Collision guard

Every motion command, from the planner or the operator, passes through a guard. The guard moves the robot's outline along the commanded arc for 0.8 s and compares it with the current scan. It stops the robot if the outline would come within 1.5 cm of a return, and slows it if it would pass within 5 cm. Before any turn on the spot, the guard checks the whole turn in 2.5° steps and takes the long way round if only that way is clear.

---

## Safety and Security

**Implemented:**

- **Hand-off gate:** R2 does not open its shutter unless R3 reports docked.
- **Limit-switch checks:** the arm releases a strip only if the rail reports the right switch pressed and R2 reports an empty compartment under the funnel. A strip can therefore be released only over R2's funnel.
- **Collision guard, dead-man timer (0.4 s on operator commands), 600 ms heartbeat enforced by the R3 ESP32, and an emergency stop** in the R3 console.
- **Heartbeat on rail moves:** a move started with `hb=1` stops if the application falls silent for 2 s.
- **STOP control on every page** of the pharmacy application.
- **PIN** (compared in constant time) for any device other than the laptop that opens the application.
- **Optional token** for the R3 console.
- **Checked software updates on R3**, installed with a health check and rolled back if the robot does not answer.
- **Logs** of every pick attempt.

**Not implemented:** role-based access control, encryption of traffic between the application and the robots, authenticated devices, and signed logs. The network is assumed to be a closed laboratory network. These are listed under [Future Work](#future-work).

---

## Testing

Each subsystem has an automated test suite. Tests are run without hardware, against stand-ins for the devices.

| Subsystem | Checks | Notes |
|-----------|--------|-------|
| R1 (Webots model) | 113 | Runs without the simulator, against a stand-in interface and a synthetic camera image |
| R2 (Webots model and CAD) | 103 geometric + 42 logic | Bed fit, closed solids, interference among 60 parts, sweeps, strip passage; indexing, sorting, handshake |
| Job queue | 6 processes, 61 tasks, 61 distinct claims | Atomic claiming in SQLite with `BEGIN IMMEDIATE` |
| R3 agent v1.6.0 | 542 passed, 0 failed | Sections 1–24 of `tests/run_tests.py`, covering simulated deliveries, mid-trip restarts, the serial protocol on pseudo-terminals, and the interface contract with the pharmacy application |

Run the R3 tests with:

```bash
python3 tests/run_tests.py
```

Run the R3 agent in its simulator without a robot:

```bash
python3 -m r3agent --sim
```

The pharmacy application was tested against stand-ins for the arm, rail and carousel, with R3 in its own simulator.

---

## Results

Results come from three sources that are kept separate throughout: automated tests and simulation, re-runs of the real R3 software in its simulator, and a recorded demonstration on the hardware.

### Simulation

**Complete order in the Webots model** (level 5, one order of two strips): both strips staged in R2 after 15.4 s, the order loaded on the docked R3 after 42.5 s, and delivered after 84.3 s. In level 4, two orders in a row were delivered in about 125 s. R3 docked within 11 mm and 1° of the nominal pose.

**Pharmacy application against stand-ins:** three prescriptions processed, all four drops taken while R3 reported docked, and each prescription delivered in one trip. After a STOP in the middle of the third trip, the application re-docked the robot and sent the same order again, and it was delivered.

**Effect of the map rules:**

| Quantity | Without rules | With rules |
|----------|---------------|------------|
| Returns on mapped free cells (realistic LiDAR) | 25–29% | 0.0–0.1% |
| Pose error after mapping the ward (max / final) | 0.68 / 0.54 m | 0.13 / 0.02 m |
| Distance from pharmacy pose after two round trips | 40–75 cm | 1.3–1.5 cm |

**Steering methods** (realistic LiDAR model, one track 5% slow, means over runs):

| Method | Ward (1.5 m corridor, 1.0 m doors) | Narrow (0.60 m corridor, 0.50 m doors) |
|--------|------------------------------------|------------------------------------------|
| DQN policy alone | 3/3 delivered; 3.6 reversals/m | 0/2 delivered |
| Heading follower | 3/3 delivered; 5.5 reversals/m | 0/2 delivered |
| Dynamic window planner | 3/3 delivered; 0.0 reversals/m | 2/2 delivered |
| Dynamic window planner with policy prior | 3/3 delivered; 0.1 reversals/m | 2/2 delivered |

The dynamic window planner was the only method that got through the 0.5 m doors. The policy prior made no measurable difference, and no benefit is claimed for the present policy.

**Relocalisation after 120 simulated restarts:** the first version found the right pose in 19 cases and returned a wrong pose 3 times. The present version found the right pose in 78 cases and returned a wrong pose once.

**Route planning:** with bins placed beside the doors (not on the map), the shortest-path planner delivered 1 of 3 runs, and the clearance-aware planner delivered 3 of 3 without an escape. Planning time was 26 ms against 51 ms for the ward, and 41 ms against 153 ms for a 25 m corridor, on a desktop.

### Hardware

A complete run of the chain was recorded on the hardware on **4 November 2026** (101 s video). The timeline, read from the video to within about two seconds:

| Time in video | Event |
|---------------|-------|
| about 18 s | R1 releases a strip over R2's funnel |
| about 28 s | Strips are in an R2 compartment |
| about 32–36 s | R3 docked under the chute with the medicines in its container |
| about 40–60 s | R3 drives to the ward desk |
| about 70 s | A person takes the strips from R3 |
| about 100 s | R3 is back under the chute |

This is one run. It is a demonstration of the complete chain, not a measure of repeatability.

### Hardware measurements not yet made

No statistics have been taken on the hardware. The following remain to be measured: R1 pick success rate and time per medicine; R2 drop-cycle time (design value 6.6 s); the fraction of strips that land in R3's container; R3 docking error under the chute; deliveries completed and time per trip; time per prescription; and the R3 control-step time on the Raspberry Pi 5.

---

## Known Limitations

- **Research prototype.** Not a certified medical device and not tested in a clinical environment. Regulatory aspects, controlled-drug handling and electronic prescribing standards are out of scope.
- **R1** serves one shelf and currently runs with one of its two shoulder servos out of service, which limits it to light blister packs. It has no camera check yet.
- **R2** passes each medicine through to R3. On the printed unit, the closed shutter sits 7 mm below the top of the plate, so a thin strip can drop into the pocket beside it. This limits the buffer to two orders at a time until the shutter is made flush. R2 has no homing sensor and does not answer requests for about 2 s while its stepper turns.
- **R3** has one unit. Its depth camera is switched off, so objects below the LiDAR plane are not detected. The 12 cm docking tolerance has not been tested against where a falling strip actually lands.
- **Navigation results** come from simulation with few runs per condition. The sensor model was fitted to faults seen on the robot but is still a model.
- **The learned policy** adds nothing measurable at present. It was saved early in training and has never seen a wall.
- **Security** is limited to a PIN and an optional token on a closed network. There is no encryption and no role-based access.
- **Scheduling** of several delivery robots is outside this work.

---

## Future Work

- Complete the hardware measurements listed above, and test the 12 cm docked tolerance against where a falling strip lands.
- **Higher-capacity buffer:** make the closed shutter flush with the plate so all six compartments can hold orders, add a homing sensor to R2, and let R2 hold several orders while R3 is away.
- **Camera verification at R1:** read the label of each container before picking, to confirm that the medicine matches the prescription. Repair the second shoulder servo.
- **Navigation:** re-enable depth sensing after calibrating the floor plane on the robot; train a policy that has seen walls, or drop it; port and time the stack on all target hardware.
- **Hospital integration and security:** role-based access, encryption and authenticated devices, signed logs, and an interface to an electronic medical record system.
- **Scale-up:** several arms along the shelf rows, an industrial-grade delivery robot, a verification station with vision and weight checking, and a fleet of delivery robots with scheduling.

---

## Documentation

- **Full project report** (Phase 3, 74 pages): [`docs/Team73_Capstone_Phase3_ReportFinal.pdf`](docs/Team73_Capstone_Phase3_ReportFinal.pdf)

The report covers the problem statement, literature review, requirements specification, detailed design (HLD and LLD), methodology, implementation with pseudocode, results, and appendices (definitions, user manual, hardware list and wiring, and datasheet summaries).

---

## Team and Acknowledgements

**Team 73**, Capstone Project Phase-3, UE23CS441A, Department of Computer Science and Engineering, PES University.

| Member | SRN | Contribution |
|--------|-----|--------------|
| Adithya Mallya | PES2UG23CS028 | R1: Webots model and controller (Phases 1–2); physical R1 (rack, rail, arm control); R1 in the pharmacy application |
| Arvind Jayanth BS | PES2UG24CS806 | R2: tray design study and docking design evolution (Phase 2); design and 3D printing of the carousel, CAD checks and the hand-off mechanism (Phase 3) |
| Abhilash S Y | PES2UG23CS018 | R3: LiDAR mapping and navigation (Phase 2); pose from the LiDAR, mapping rules, route planner, dynamic window planner, collision guard, simulator and web interface (Phase 3) |
| Ganesh Jayadev | PES2UG23AM038 | R3 reinforcement learning (Phase 2); DQN policy prior, R3 hand-off in the pharmacy application, integration and testing (Phase 3) |

**Supervisor:** Dr. Gokul Kannan Sadasivam, Professor, PES University.

**Acknowledgements:** the Capstone Project Coordinator, Dr. Vandana M. Ladwani, and the Department of Computer Science and Engineering for laboratory facilities and the loan of the tracked robot kit used for the delivery robot.

---

## License

TBD. Add a `LICENSE` file and update this section before making the repository public.
