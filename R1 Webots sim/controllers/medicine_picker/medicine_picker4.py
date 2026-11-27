"""
medicine_picker.py  v3
======================
Simple, focused controller:
  • No camera
  • VacuumGripper with presence properly enabled
  • Rail aligns to bin Y
  • Arm reaches down into open-top bin
  • Vacuum ON → lift → slide rail to drop side → vacuum OFF → medicine drops

Arm mounting recap
──────────────────
  Arm base rotated +90° Z on carriage column.
  J1 =  0.00 rad  → arm faces +Y world
  J1 = -1.57 rad  → arm faces -X world (toward rack)

For a TOP-DOWN pick from a bin at X≈0, the arm extends -X (J1=-π/2),
then the shoulder/elbow angle the tool tip downward into the open bin.
"""

from controller import Robot
import math

robot    = Robot()
TIMESTEP = int(robot.getBasicTimeStep())

# ── Rail ──────────────────────────────────────────────────────────────────────
rail_motor  = robot.getDevice("rail_motor")
rail_sensor = robot.getDevice("rail_position")
rail_sensor.enable(TIMESTEP)
rail_motor.setVelocity(0.40)      # m/s, slow for accuracy

# ── Arm joints ────────────────────────────────────────────────────────────────
JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
arm_motors  = []
arm_sensors = []
for jname in JOINT_NAMES:
    m = robot.getDevice(jname)
    if m is None:
        raise RuntimeError(f"Motor '{jname}' not found – check UR5eRailSystem.proto")
    m.setVelocity(0.80)
    s = m.getPositionSensor()
    s.enable(TIMESTEP)
    arm_motors.append(m)
    arm_sensors.append(s)

print(f"✓ {len(arm_motors)} arm joints ready")

# ── VacuumGripper ─────────────────────────────────────────────────────────────
gripper = robot.getDevice("gripper")
if gripper is None:
    raise RuntimeError("VacuumGripper 'gripper' not found – check PROTO")

# FIX: must call enablePresence() before getPresence() to avoid the error:
#   "wb_vacuum_gripper_get_presence() called for a disabled device!"
gripper.enablePresence(TIMESTEP)
print("✓ VacuumGripper ready  (presence sensing enabled)")

# ─────────────────────────────────────────────────────────────────────────────
# BIN LOCATIONS
# Each bin Y centre matches the .wbt Solid translations.
# ─────────────────────────────────────────────────────────────────────────────
BINS = {
    "METOLAR 25MG":  {"y": -1.00},
    "MISOPAL 200MG": {"y": -0.50},
    "SYNAC AB":      {"y":  0.00},
    "MOVEX PLUS":    {"y":  0.50},
    "NICOMNOL 3MG":  {"y":  1.00},
}

# Rail position to move to when dropping (past last bin, to the side)
DROP_Y = 1.20   # rail max is 1.20; arm swings to drop medicine on the floor

# ─────────────────────────────────────────────────────────────────────────────
# ARM POSES  (6 joint angles, radians)
#
# The arm approaches open-top bins from ABOVE:
#   J1 = -π/2  →  arm faces -X (toward rack at X=0)
#   Then shoulder_lift + elbow angle the tool tip downward into the bin
#
# Rail is at X=0.90, bin centre at X=0.00.
# Tool tip needs to reach ~X=0.05 (inside bin), Z≈0.65 (strip surface).
#
# ── Tuning note ──────────────────────────────────────────────────────────────
# These are geometric starting estimates.  In Webots:
#   1. Pause simulation when arm is at GRASP_POSE
#   2. Read actual joint values from Scene Tree → Robot → shoulder_link etc.
#   3. Replace values below with actual readings
# ─────────────────────────────────────────────────────────────────────────────

# Safe compact pose for rail travel
HOME_POSE   = [  0.00, -1.57,  1.57, -1.57, -1.57,  0.00 ]
TRAVEL_POSE = [  0.00, -2.00,  2.00, -1.57, -1.57,  0.00 ]

# Arm positions for top-down bin pick
# J1=-π/2 → facing rack; shoulder+elbow bring tool DOWN into bin
ABOVE_BIN   = [ -1.5708, -0.80,  1.20, -2.00, -1.57,  0.00 ]  # hovering above bin
REACH_DOWN  = [ -1.5708, -0.50,  0.90, -2.00, -1.57,  0.00 ]  # arm going into bin
GRASP_POSE  = [ -1.5708, -0.35,  0.70, -2.00, -1.57,  0.00 ]  # tool at strip surface
LIFT_POSE   = [ -1.5708, -0.80,  1.20, -2.00, -1.57,  0.00 ]  # same as ABOVE, lift clear

# Drop pose: J1=0 → arm faces +Y, extends over drop zone, then vacuum off
DROP_POSE   = [  0.00,  -1.00,  1.40, -2.00, -1.57,  0.00 ]

# ─────────────────────────────────────────────────────────────────────────────
# HELPERS
# ─────────────────────────────────────────────────────────────────────────────

def step(n=1):
    for _ in range(n):
        if robot.step(TIMESTEP) == -1:
            raise SystemExit


def set_arm(pose, steps=80):
    """Send joint targets and wait."""
    for motor, angle in zip(arm_motors, pose):
        motor.setPosition(angle)
    step(steps)


def move_rail(target_y, tol=0.015, timeout=600):
    """Move rail to target_y and wait until settled."""
    rail_motor.setPosition(target_y)
    for _ in range(timeout):
        step()
        if abs(rail_sensor.getValue() - target_y) < tol:
            return
    print(f"  ⚠  Rail timeout  target={target_y:.3f}  "
          f"actual={rail_sensor.getValue():.3f}")


def vacuum_on():
    gripper.turnOn()
    step(20)
    present = gripper.getPresence()   # safe now – presence is enabled
    if present:
        print("  🔒 Vacuum ON  ✓ object attached")
    else:
        print("  🔒 Vacuum ON  (no object yet – check pose)")
    return present


def vacuum_off():
    gripper.turnOff()
    step(20)
    print("  🔓 Vacuum OFF  – medicine released")


# ─────────────────────────────────────────────────────────────────────────────
# PICK SEQUENCE
# ─────────────────────────────────────────────────────────────────────────────

def pick_and_drop(med_name):
    """
    Pick one medicine from its bin and drop it to the floor on the right side.
    Returns True on success.
    """
    if med_name not in BINS:
        print(f"❌  Unknown medicine: '{med_name}'")
        return False

    target_y = BINS[med_name]["y"]

    print(f"\n{'═'*55}")
    print(f"  PICKING  {med_name}")
    print(f"  Bin Y = {target_y:+.2f} m")
    print(f"{'═'*55}")

    # 1 – Travel pose (arm compact for rail movement)
    print("① Travel pose …")
    set_arm(TRAVEL_POSE, steps=60)

    # 2 – Align rail with bin
    print(f"② Rail → Y={target_y:+.2f} m …")
    move_rail(target_y)
    print(f"   Rail at {rail_sensor.getValue():+.3f} m  ✓")

    # 3 – Position arm above bin opening
    print("③ Moving above bin …")
    set_arm(ABOVE_BIN, steps=80)

    # 4 – Reach down into open-top bin
    print("④ Reaching down into bin …")
    set_arm(REACH_DOWN, steps=70)

    # 5 – Final position at strip surface
    print("⑤ At strip surface …")
    set_arm(GRASP_POSE, steps=60)
    step(20)   # brief settle

    # 6 – Vacuum ON
    print("⑥ Vacuum ON …")
    vacuum_on()
    step(25)   # hold for suction to establish

    # 7 – Lift out of bin
    print("⑦ Lifting medicine out …")
    set_arm(LIFT_POSE, steps=70)

    # 8 – Travel pose while carrying
    print("⑧ Travel pose (carrying) …")
    set_arm(TRAVEL_POSE, steps=50)

    # 9 – Rail slides to drop side
    print(f"⑨ Rail → drop side Y={DROP_Y:+.2f} m …")
    move_rail(DROP_Y)
    print(f"   Rail at {rail_sensor.getValue():+.3f} m  ✓")

    # 10 – Extend arm toward drop area
    print("⑩ Drop pose …")
    set_arm(DROP_POSE, steps=70)
    step(20)

    # 11 – Vacuum OFF → medicine drops to floor
    print("⑪ Dropping medicine …")
    vacuum_off()
    step(40)   # let it fall

    # 12 – Return home
    print("⑫ Returning home …")
    set_arm(TRAVEL_POSE, steps=50)
    move_rail(0.0)
    set_arm(HOME_POSE, steps=70)

    print(f"  ✅  {med_name} dropped  ✓\n")
    return True


# ─────────────────────────────────────────────────────────────────────────────
# STARTUP
# ─────────────────────────────────────────────────────────────────────────────

print("\n" + "═"*55)
print("  MEDICINE PICKER  v3")
print("  5 bins  |  open-top  |  vacuum gripper")
print("═"*55 + "\n")

rail_motor.setPosition(0.0)
set_arm(HOME_POSE, steps=120)
step(60)
print("✓ System at HOME – ready\n")

# ─────────────────────────────────────────────────────────────────────────────
# DEMO  –  pick all 5 medicines one by one
# ─────────────────────────────────────────────────────────────────────────────
PICKING_ORDER = [
    "SYNAC AB",
    "METOLAR 25MG",
    "NICOMNOL 3MG",
    "MISOPAL 200MG",
    "MOVEX PLUS",
]

for i, med in enumerate(PICKING_ORDER, 1):
    print(f"{'▼'*55}")
    print(f"  PICK {i} / {len(PICKING_ORDER)}")
    pick_and_drop(med)
    step(40)

print("═"*55)
print(f"  DONE  –  {len(PICKING_ORDER)} medicines picked and dropped")
print("═"*55 + "\n")

# Idle
while robot.step(TIMESTEP) != -1:
    t = robot.getTime()
    if abs(t % 10.0) < (TIMESTEP / 1000.0) + 0.001:
        print(f"[{t:6.1f}s]  rail={rail_sensor.getValue():+.3f} m  idle")
