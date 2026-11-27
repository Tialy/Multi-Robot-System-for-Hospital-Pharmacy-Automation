# Hardware plan — R3 (delivery robot)

**Corrected 17 Aug:** the ₹10,000 budget is for **R3 alone**, flexible by a
modest amount. My earlier version read it as ₹10,000 for all three robots and
concluded there was a conflict. There isn't one. R1 and R2 are assumed to be
separately funded; this document covers R3 only.

**Constraints:** ≈₹10,000 for R3 · demo payload (carries nothing) · 1–3 months ·
one Raspberry Pi 4 already owned · currently simulation-only by choice.

---

## 1. The answer: R3 gets a real LiDAR

| Item | ₹ | Note |
|---|---|---|
| RPLIDAR A1M8 | 6,777 | **Verified** at Robokits. ₹8,000+ elsewhere — shop around. |
| Raspberry Pi 4 (4 GB) | owned | |
| 4WD chassis + TT motors **with encoders** | 900 | |
| TB6612FNG motor driver | 150 | |
| MPU6050 IMU | 120 | |
| 2S LiPo + charger | 900 | |
| 5V 3A buck converter | 150 | |
| 4× bumper microswitches | 80 | |
| Wiring, standoffs, spares | 300 | |
| **Total** | **≈ 9,400** | |

Everything except the LiDAR price is **my estimate from typical Indian hobby
suppliers (Robu, Robokits, Robocraze) and needs confirming before you order.** I
verified the one that decides the outcome.

This fits, and it keeps the sensor your algorithms were designed around. Good
outcome — the alternative (a servo-scanned ToF at 1–2 Hz) would have meant
rewriting perception and would have deleted the part of the project that is
actually your contribution.

---

## 2. Component reasoning

| Part | Choice | Why not the cheaper thing |
|---|---|---|
| LiDAR | RPLIDAR A1M8 | 5.5 Hz, 360 pts, 12 m, mature Python driver. The only sub-₹10k option with real ROS/Python support. |
| Motor driver | **TB6612FNG**, not L298N | The L298N is ~₹30 cheaper and drops ~2 V across its transistors — wasted battery, and it runs hot. TB6612 is a MOSFET bridge: cooler, more efficient, better at low speeds. |
| IMU | **MPU6050** | BNO055 (~₹1,800) has on-chip sensor fusion and would save real work. At 18% of budget it is hard to justify; MPU6050 plus a complementary filter is fine and I'll write the filter. If the budget stretches, this is the single best upgrade. |
| Motors | TT geared **with encoders** | Encoder-less versions save ~₹100. Do not. Without encoders there is no odometry at all and the entire navigation stack is dead. |
| Battery | 2S LiPo (7.4 V) | Enough for TT motors. **Buy a LiPo-safe charging bag.** |
| Power | **Separate** 5 V 3 A buck for the Pi | Do not share a rail with the motors. Motor inrush browns out the Pi mid-run and you will spend a week blaming your code. |
| Bumpers | 4× microswitch | **Non-negotiable.** The LiDAR cannot see inside 0.12 m — a blind spot larger than the robot's own inscribed radius (0.125 m). We proved this is unfixable in software. ₹80 buys the only real collision protection you will have. |

**Spend priority if the budget flexes upward:** BNO055 instead of MPU6050 → then
better motors → then a spare LiDAR cable. Do not spend it on a faster SBC; the
Pi 4 now runs the control loop at an estimated ~85 Hz.

---

## 3. The simulation is still easier than reality

Unchanged by the budget correction, and still the thing that will bite.

| | Webots today | RPLIDAR A1M8 | Effect |
|---|---|---|---|
| Scan rate | ~31 Hz (`enable(32 ms)`) | **5.5 Hz** | Fresh scans arrive 6× less often |
| Range | 12 m | 12 m | ok |
| Points | 360 | ~360 | ok |
| Noise | 0.01 m | ~0.02 m + dropouts | Map quality |
| Skew | none | beams arrive over ~180 ms | Robot moves *during* a sweep |
| Wheel speed | 15 rad/s = **0.6 m/s** | TT motors ≈ 0.25 m/s loaded | Sim robot is ~2.4× too fast |
| IMU | **none in the PROTO** | MPU6050 | Yaw currently comes from nowhere |
| Pedestrians | no collision geometry (`enableBoundingObject FALSE`) | real people | Robot drives *through* them in sim |

Phase 3b starts by making `SkidBot.proto` and the world honest, then builds
odometry against that. A simulation that is easier than reality tells you that
you are finished when you are not.

---

## 4. Still open

- R1 and R2 budgets and whether they are being built in parallel.
- Whether the ₹6,777 LiDAR price holds when you actually order.
- Confirming the estimated prices above.
