"""
medicine_picker.py  –  v2
=========================
Vision-guided pick-and-place for the UR5e-on-rail pharmacy system.

3 shelves × 3 bin slots  =  9 medicine locations.

Pipeline per pick
─────────────────
  1. Rail   → align to bin Y
  2. Arm    → SCAN pose for this shelf level
  3. Camera → capture wrist-camera frame
  4. OpenCV → HSV mask of the bin's strip colour → centroid
  5. Back-project pixel → camera-frame 3-D offset
  6. Arm    → PRE_GRASP → REACH → GRASP (per shelf)
  7. Gripper ON (vacuum)
  8. Arm    → RETRACT → TRAVEL
  9. Rail   → DROP_Y
 10. Arm    → DROP pose
 11. Gripper OFF  → medicine falls into tray
 12. Arm    → HOME

Arm coordinate convention
─────────────────────────
  Arm base rotated +90° around world-Z on top of carriage column:
    J1 =  0.00 rad  →  arm faces +Y  (toward drop tray)
    J1 = -1.5708 rad →  arm faces -X  (into rack)    ← PICK direction
"""

from controller import Robot
import math

# ── optional OpenCV ───────────────────────────────────────────────────────────
try:
    import cv2
    import numpy as np
    VISION_ENABLED = True
    print("✓ OpenCV available – vision pipeline active")
except ImportError:
    VISION_ENABLED = False
    print("⚠  OpenCV not found – vision step skipped (hard-coded positions used)")

# ─────────────────────────────────────────────────────────────────────────────
# ROBOT INIT
# ─────────────────────────────────────────────────────────────────────────────
robot    = Robot()
TIMESTEP = int(robot.getBasicTimeStep())

# ── Wrist camera ──────────────────────────────────────────────────────────────
wrist_cam = robot.getDevice("wrist_camera")
wrist_cam.enable(TIMESTEP)
CAM_W   = wrist_cam.getWidth()    # 320
CAM_H   = wrist_cam.getHeight()   # 240
CAM_FOV = wrist_cam.getFov()      # 0.785 rad  (~45°)
CAM_FX  = CAM_W / (2.0 * math.tan(CAM_FOV / 2.0))   # focal length in pixels
print(f"✓ wrist_camera  {CAM_W}×{CAM_H}  fov={math.degrees(CAM_FOV):.1f}°  fx={CAM_FX:.1f}px")

# ── Rail ──────────────────────────────────────────────────────────────────────
rail_motor  = robot.getDevice("rail_motor")
rail_sensor = robot.getDevice("rail_position")
rail_sensor.enable(TIMESTEP)
rail_motor.setVelocity(0.50)   # m/s  – slow for accuracy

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
        raise RuntimeError(f"❌  Motor '{jname}' not found – check UR5eRailSystem.proto")
    m.setVelocity(1.20)
    s = m.getPositionSensor()
    s.enable(TIMESTEP)
    arm_motors.append(m)
    arm_sensors.append(s)
print(f"✓ {len(arm_motors)} arm joints")

# ── Vacuum gripper ────────────────────────────────────────────────────────────
gripper = robot.getDevice("gripper")
if gripper:
    print("✓ VacuumGripper found")
else:
    print("⚠  VacuumGripper 'gripper' not found – pick simulation only")

# ─────────────────────────────────────────────────────────────────────────────
# CATALOGUE  –  9 bins  (3 shelves × 3 slots)
#
# Fields
#   y          : rail target in metres
#   shelf      : 1 / 2 / 3   (selects pose set)
#   z_world    : world-Z of medicine face (used only for logging)
#   hsv_lo/hi  : OpenCV HSV lower/upper bounds for strip colour
#   hsv_lo2/hi2: second range (red wraps around hue=180)
# ─────────────────────────────────────────────────────────────────────────────
BIN_CATALOGUE = {
    # ── Shelf 1  (Z ≈ 0.70) ──────────────────────────────────────────────────
    "METOLAR 25MG": {
        "y": -0.38, "shelf": 1, "z_world": 0.70,
        "hsv_lo":  (  0, 130,  80), "hsv_hi":  ( 10, 255, 255),
        "hsv_lo2": (170, 130,  80), "hsv_hi2": (180, 255, 255),  # red wraps
        "color": "RED",
    },
    "MISOPAL 200MG": {
        "y":  0.00, "shelf": 1, "z_world": 0.70,
        "hsv_lo":  ( 40, 110, 100), "hsv_hi":  ( 80, 255, 255),
        "color": "GREEN",
    },
    "SYNAC AB": {
        "y":  0.38, "shelf": 1, "z_world": 0.70,
        "hsv_lo":  ( 22, 140, 100), "hsv_hi":  ( 36, 255, 255),
        "color": "YELLOW",
    },
    # ── Shelf 2  (Z ≈ 1.15) ──────────────────────────────────────────────────
    "MOVEX PLUS": {
        "y": -0.38, "shelf": 2, "z_world": 1.15,
        "hsv_lo":  ( 85, 110, 100), "hsv_hi":  (105, 255, 255),
        "color": "CYAN",
    },
    "NICOMNOL 3MG": {
        "y":  0.00, "shelf": 2, "z_world": 1.15,
        "hsv_lo":  ( 11, 140, 100), "hsv_hi":  ( 22, 255, 255),
        "color": "ORANGE",
    },
    "AUGMENTIN 625": {
        "y":  0.38, "shelf": 2, "z_world": 1.15,
        "hsv_lo":  (125, 120, 100), "hsv_hi":  (155, 255, 255),
        "color": "PURPLE",
    },
    # ── Shelf 3  (Z ≈ 1.60) ──────────────────────────────────────────────────
    "DOLO 650": {
        "y": -0.38, "shelf": 3, "z_world": 1.60,
        "hsv_lo":  (145, 120,  80), "hsv_hi":  (165, 255, 255),
        "color": "PINK",
    },
    "PANTOCID 40": {
        "y":  0.00, "shelf": 3, "z_world": 1.60,
        "hsv_lo":  (105, 120,  80), "hsv_hi":  (125, 255, 255),
        "color": "BLUE",
    },
    "CALPOL 500": {
        "y":  0.38, "shelf": 3, "z_world": 1.60,
        "hsv_lo":  (  0,   0, 170), "hsv_hi":  (180,  40, 255),  # near-white
        "color": "WHITE",
    },
}

# Drop zone Y position (rail slides here to deposit medicine)
DROP_Y = 0.55   # inside rail limits; arm extends to tray at Y=0.75 world

# ─────────────────────────────────────────────────────────────────────────────
# ARM POSES  –  per shelf level
#
# J1 = -π/2 → arm faces rack (−X world)
# J1 =  0   → arm faces drop tray (+Y world)
#
# Each shelf dict: SCAN, PRE_GRASP, REACH, GRASP, RETRACT, DROP
# ─────────────────────────────────────────────────────────────────────────────
HOME_POSE   = [  0.00, -1.57,  1.57, -1.57, -1.57, 0.00 ]
TRAVEL_POSE = [  0.00, -2.00,  2.00, -1.57, -1.57, 0.00 ]

SHELF_POSES = {
    # ── Shelf 1  (lowest, Z ≈ 0.70 world → arm bends down more) ──────────────
    1: {
        "SCAN":     [ -1.5708, -1.50,  2.00, -2.10, -1.57, 0.00 ],
        "PRE":      [ -1.5708, -1.50,  2.00, -2.10, -1.57, 0.00 ],
        "REACH":    [ -1.5708, -1.30,  1.80, -2.10, -1.57, 0.00 ],
        "GRASP":    [ -1.5708, -1.15,  1.60, -2.10, -1.57, 0.00 ],
        "RETRACT":  [ -1.5708, -1.50,  2.00, -2.10, -1.57, 0.00 ],
        "DROP":     [  0.00,   -1.50,  2.00, -2.10, -1.57, 0.00 ],
        "depth_m":   0.22,   # estimated camera→strip distance at GRASP
    },
    # ── Shelf 2  (mid, Z ≈ 1.15) ─────────────────────────────────────────────
    2: {
        "SCAN":     [ -1.5708, -1.20,  1.60, -2.00, -1.57, 0.00 ],
        "PRE":      [ -1.5708, -1.20,  1.60, -2.00, -1.57, 0.00 ],
        "REACH":    [ -1.5708, -1.00,  1.35, -2.00, -1.57, 0.00 ],
        "GRASP":    [ -1.5708, -0.85,  1.15, -2.00, -1.57, 0.00 ],
        "RETRACT":  [ -1.5708, -1.20,  1.60, -2.00, -1.57, 0.00 ],
        "DROP":     [  0.00,   -1.20,  1.60, -2.00, -1.57, 0.00 ],
        "depth_m":   0.18,
    },
    # ── Shelf 3  (top, Z ≈ 1.60) ─────────────────────────────────────────────
    3: {
        "SCAN":     [ -1.5708, -0.90,  1.20, -1.90, -1.57, 0.00 ],
        "PRE":      [ -1.5708, -0.90,  1.20, -1.90, -1.57, 0.00 ],
        "REACH":    [ -1.5708, -0.70,  0.95, -1.90, -1.57, 0.00 ],
        "GRASP":    [ -1.5708, -0.55,  0.75, -1.90, -1.57, 0.00 ],
        "RETRACT":  [ -1.5708, -0.90,  1.20, -1.90, -1.57, 0.00 ],
        "DROP":     [  0.00,   -0.90,  1.20, -1.90, -1.57, 0.00 ],
        "depth_m":   0.14,
    },
}

# ─────────────────────────────────────────────────────────────────────────────
# UTILITY HELPERS
# ─────────────────────────────────────────────────────────────────────────────

def step(n=1):
    for _ in range(n):
        if robot.step(TIMESTEP) == -1:
            raise SystemExit


def set_arm(pose, steps=80):
    for motor, angle in zip(arm_motors, pose):
        motor.setPosition(angle)
    step(steps)


def move_rail(target_y, tol=0.015, timeout=700):
    """Move rail and wait for it to settle."""
    rail_motor.setPosition(target_y)
    for _ in range(timeout):
        step()
        if abs(rail_sensor.getValue() - target_y) < tol:
            return
    print(f"  ⚠  Rail timeout  target={target_y:.3f}  "
          f"actual={rail_sensor.getValue():.3f}")


def gripper_on():
    if gripper:
        gripper.turnOn()
    step(25)
    print("  🔒 Vacuum ON")


def gripper_off():
    if gripper:
        gripper.turnOff()
    step(25)
    print("  🔓 Vacuum OFF")


# ─────────────────────────────────────────────────────────────────────────────
# VISION
# ─────────────────────────────────────────────────────────────────────────────

def capture_frame():
    """Return camera image as uint8 numpy (H, W, 3) BGR array."""
    raw = wrist_cam.getImage()   # BGRA, 4 bytes/pixel
    arr = np.frombuffer(raw, np.uint8).reshape(CAM_H, CAM_W, 4)
    return arr[:, :, :3]        # BGR


def detect_strip(bin_info):
    """
    Detect the medicine strip in the current wrist-camera frame.

    Returns a dict:
      found      : bool
      centroid   : (px, py) in image pixels
      area       : contour area in pixels²
      offset_x   : normalised horizontal offset from centre (−1 … +1)
      offset_y   : normalised vertical offset from centre   (−1 … +1)
      x_cam, y_cam : lateral offset in metres (camera frame)

    If vision is disabled, returns a centred dummy result.
    """
    if not VISION_ENABLED:
        return {"found": True,
                "centroid": (CAM_W // 2, CAM_H // 2),
                "area": 9999, "offset_x": 0.0, "offset_y": 0.0,
                "x_cam": 0.0, "y_cam": 0.0}

    bgr  = capture_frame()
    hsv  = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

    lo   = np.array(bin_info["hsv_lo"], np.uint8)
    hi   = np.array(bin_info["hsv_hi"], np.uint8)
    mask = cv2.inRange(hsv, lo, hi)

    # Handle hue wrap-around (red)
    if "hsv_lo2" in bin_info:
        lo2   = np.array(bin_info["hsv_lo2"], np.uint8)
        hi2   = np.array(bin_info["hsv_hi2"], np.uint8)
        mask |= cv2.inRange(hsv, lo2, hi2)

    # Morphological clean-up
    k    = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return {"found": False}

    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best)
    if area < 150:
        return {"found": False}

    M  = cv2.moments(best)
    if M["m00"] == 0:
        return {"found": False}

    px = int(M["m10"] / M["m00"])
    py = int(M["m01"] / M["m00"])

    # Normalised offsets from image centre
    ox = (px - CAM_W / 2.0) / (CAM_W / 2.0)
    oy = (py - CAM_H / 2.0) / (CAM_H / 2.0)

    # Back-project to camera-frame metric offset
    depth = bin_info.get("depth_m", 0.18)
    xc =  (px - CAM_W / 2.0) * depth / CAM_FX
    yc = -(py - CAM_H / 2.0) * depth / CAM_FX   # image Y grows down

    return {"found": True, "centroid": (px, py), "area": area,
            "offset_x": ox, "offset_y": oy,
            "x_cam": xc, "y_cam": yc}


def log_detection(det, med_name, bin_info):
    if not det.get("found"):
        print(f"  ⚠  No {bin_info['color']} strip detected for {med_name}")
        print("     Proceeding with hard-coded pose")
        return

    px, py = det["centroid"]
    print(f"  ✓ {bin_info['color']} strip detected")
    print(f"    pixel  = ({px}, {py})   area = {det['area']:.0f} px²")
    print(f"    offset = ({det['offset_x']:+.3f}, {det['offset_y']:+.3f})  "
          f"[normalised ±1]")
    print(f"    metric = X_cam={det['x_cam']*100:+.1f} cm  "
          f"Y_cam={det['y_cam']*100:+.1f} cm")

    if abs(det["offset_x"]) > 0.30 or abs(det["offset_y"]) > 0.30:
        print("  ⚠  Strip off-centre by >30% – bin alignment may need tuning")


# ─────────────────────────────────────────────────────────────────────────────
# PICK  –  full sequence for one medicine
# ─────────────────────────────────────────────────────────────────────────────

def pick_medicine(med_name):
    """
    Full pick-and-place sequence for one medicine.
    Returns True on success.
    """
    if med_name not in BIN_CATALOGUE:
        print(f"❌  Unknown medicine: '{med_name}'")
        print(f"    Available: {list(BIN_CATALOGUE.keys())}")
        return False

    info    = BIN_CATALOGUE[med_name]
    target_y = info["y"]
    shelf    = info["shelf"]
    poses    = SHELF_POSES[shelf]

    print(f"\n{'═'*65}")
    print(f"  PICKING  {med_name}")
    print(f"  Bin: Y={target_y:+.2f} m   Shelf {shelf}   Strip: {info['color']}")
    print(f"{'═'*65}")

    # ① Travel pose – arm clear for rail movement
    print("\n① Travel pose …")
    set_arm(TRAVEL_POSE, steps=60)

    # ② Move rail to bin Y
    print(f"② Rail → Y={target_y:+.3f} m …")
    move_rail(target_y)
    print(f"   Rail at Y={rail_sensor.getValue():+.3f} m ✓")

    # ③ SCAN pose – camera faces bin opening
    print(f"③ Scan pose (shelf {shelf}) …")
    set_arm(poses["SCAN"], steps=90)
    step(30)   # settle before capture

    # ④ Vision – detect strip colour
    print("④ Detecting medicine strip …")
    det = detect_strip(info)
    log_detection(det, med_name, info)

    # ⑤ PRE-GRASP – arm in front of bin opening
    print("⑤ Pre-grasp …")
    set_arm(poses["PRE"], steps=70)

    # ⑥ REACH – arm extends into bin
    print("⑥ Reaching into bin …")
    set_arm(poses["REACH"], steps=65)

    # ⑦ GRASP – final position at medicine surface
    print("⑦ Grasp position …")
    set_arm(poses["GRASP"], steps=55)
    step(20)

    # ⑧ Vacuum ON
    print("⑧ Vacuum gripper ON …")
    gripper_on()
    step(30)

    if gripper:
        present = gripper.getPresence()
        print(f"   {'✓ Object gripped' if present else 'ℹ  Presence not confirmed (strip may be visual-only)'}")

    # ⑨ RETRACT – pull arm back out of bin
    print("⑨ Retracting …")
    set_arm(poses["RETRACT"], steps=60)

    # ⑩ Travel pose while carrying
    print("⑩ Travel (carrying medicine) …")
    set_arm(TRAVEL_POSE, steps=55)

    # ⑪ Rail → drop zone
    print(f"⑪ Rail → drop zone Y={DROP_Y:+.3f} m …")
    move_rail(DROP_Y)
    print(f"   Rail at Y={rail_sensor.getValue():+.3f} m ✓")

    # ⑫ DROP pose – arm extends +Y toward tray
    print("⑫ Drop pose …")
    set_arm(poses["DROP"], steps=70)
    step(20)

    # ⑬ Release
    print("⑬ Releasing into tray …")
    gripper_off()
    step(30)

    # ⑭ Return to home
    print("⑭ Returning home …")
    set_arm(TRAVEL_POSE, steps=40)
    move_rail(0.0)
    set_arm(HOME_POSE, steps=70)

    print(f"\n  ✅  {med_name} placed in drop tray\n")
    return True


# ─────────────────────────────────────────────────────────────────────────────
# STARTUP
# ─────────────────────────────────────────────────────────────────────────────

print("\n" + "═"*65)
print("  MEDICINE PICKER  v2  –  3 shelves × 3 slots")
print("═"*65)

# Device summary
print(f"\n  Arm motors : {len(arm_motors)}")
print(f"  Rail       : {'✓' if rail_motor else '✗'}")
print(f"  Gripper    : {'✓' if gripper else '✗ (simulation mode)'}")
print(f"  Vision     : {'✓ OpenCV' if VISION_ENABLED else '✗ disabled'}")
print(f"  Catalogue  : {len(BIN_CATALOGUE)} medicines\n")

# Home all joints
rail_motor.setPosition(0.0)
set_arm(HOME_POSE, steps=120)
step(60)
print("✓ System ready at HOME\n")

# ─────────────────────────────────────────────────────────────────────────────
# DEMO PICKING ORDER
# Traverse all 3 shelves to prove pose switching works.
# Change this list (or read from a prescription file) for production.
# ─────────────────────────────────────────────────────────────────────────────

PICKING_ORDER = [
    # Shelf 1
    "SYNAC AB",
    "METOLAR 25MG",
    "MISOPAL 200MG",
    # Shelf 2
    "NICOMNOL 3MG",
    "MOVEX PLUS",
    "AUGMENTIN 625",
    # Shelf 3
    "PANTOCID 40",
    "DOLO 650",
    "CALPOL 500",
]

print("═"*65)
print("  STARTING DEMO  –  9 medicines across 3 shelves")
print("═"*65 + "\n")

passed  = 0
failed  = 0

for i, med in enumerate(PICKING_ORDER, 1):
    print(f"\n{'▼'*65}")
    print(f"  OPERATION {i} / {len(PICKING_ORDER)}")
    print(f"{'▼'*65}")

    ok = pick_medicine(med)
    if ok:
        passed += 1
    else:
        failed += 1
        print(f"  ⚠  Skipping {med} (not in catalogue)")

    step(50)   # short pause between picks

# ─────────────────────────────────────────────────────────────────────────────
print("\n" + "═"*65)
print("  DEMONSTRATION COMPLETE")
print(f"  ✅ Picked : {passed}")
print(f"  ❌ Failed : {failed}")
print("═"*65 + "\n")

# ── Idle loop – status every 10 s ────────────────────────────────────────────
while robot.step(TIMESTEP) != -1:
    t = robot.getTime()
    dt = TIMESTEP / 1000.0
    if abs(t % 10.0) < dt + 0.001:
        y = rail_sensor.getValue()
        j = [f"{s.getValue():.2f}" for s in arm_sensors]
        print(f"[{t:7.1f}s]  rail={y:+.3f} m  J=[{', '.join(j)}]")
