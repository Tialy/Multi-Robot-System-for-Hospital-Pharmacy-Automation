"""
vision_debug.py
===============
Standalone helper controller that:
  1. Moves the arm to SCAN pose for each shelf level
  2. Captures the wrist-camera frame
  3. Applies the HSV mask for every medicine in the catalogue
  4. Saves annotated PNG files to  <world_dir>/vision_debug/

Run this instead of "medicine_picker" to tune HSV ranges without
having to do full pick cycles.

Set the controller field of UR5eRailSystem to "vision_debug" in the
.wbt file, or rename this file to medicine_picker.py temporarily.

Output files:
  vision_debug/raw_shelf<N>_Y<y>.png     – raw camera frame
  vision_debug/mask_<medicine>_shelf<N>.png – HSV mask overlay
"""

from controller import Robot
import math
import os

try:
    import cv2
    import numpy as np
    HAVE_CV2 = True
except ImportError:
    HAVE_CV2 = False
    print("❌  OpenCV required for vision_debug.  pip install opencv-python")

# ─────────────────────────────────────────────────────────────────────────────
robot    = Robot()
TIMESTEP = int(robot.getBasicTimeStep())

wrist_cam = robot.getDevice("wrist_camera")
wrist_cam.enable(TIMESTEP)
CAM_W   = wrist_cam.getWidth()
CAM_H   = wrist_cam.getHeight()
CAM_FOV = wrist_cam.getFov()
CAM_FX  = CAM_W / (2.0 * math.tan(CAM_FOV / 2.0))

rail_motor  = robot.getDevice("rail_motor")
rail_sensor = robot.getDevice("rail_position")
rail_sensor.enable(TIMESTEP)
rail_motor.setVelocity(0.40)

JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint",
]
arm_motors  = []
arm_sensors = []
for jn in JOINT_NAMES:
    m = robot.getDevice(jn)
    if m:
        m.setVelocity(1.0)
        s = m.getPositionSensor()
        s.enable(TIMESTEP)
        arm_motors.append(m)
        arm_sensors.append(s)

# ─────────────────────────────────────────────────────────────────────────────
# Same catalogue as medicine_picker.py
# ─────────────────────────────────────────────────────────────────────────────
BIN_CATALOGUE = {
    "METOLAR 25MG":  {"y": -0.38, "shelf": 1,
                      "hsv_lo":  (  0,130, 80), "hsv_hi":  ( 10,255,255),
                      "hsv_lo2": (170,130, 80), "hsv_hi2": (180,255,255),
                      "color": "RED"},
    "MISOPAL 200MG": {"y":  0.00, "shelf": 1,
                      "hsv_lo":  ( 40,110,100), "hsv_hi":  ( 80,255,255),
                      "color": "GREEN"},
    "SYNAC AB":      {"y":  0.38, "shelf": 1,
                      "hsv_lo":  ( 22,140,100), "hsv_hi":  ( 36,255,255),
                      "color": "YELLOW"},
    "MOVEX PLUS":    {"y": -0.38, "shelf": 2,
                      "hsv_lo":  ( 85,110,100), "hsv_hi":  (105,255,255),
                      "color": "CYAN"},
    "NICOMNOL 3MG":  {"y":  0.00, "shelf": 2,
                      "hsv_lo":  ( 11,140,100), "hsv_hi":  ( 22,255,255),
                      "color": "ORANGE"},
    "AUGMENTIN 625": {"y":  0.38, "shelf": 2,
                      "hsv_lo":  (125,120,100), "hsv_hi":  (155,255,255),
                      "color": "PURPLE"},
    "DOLO 650":      {"y": -0.38, "shelf": 3,
                      "hsv_lo":  (145,120, 80), "hsv_hi":  (165,255,255),
                      "color": "PINK"},
    "PANTOCID 40":   {"y":  0.00, "shelf": 3,
                      "hsv_lo":  (105,120, 80), "hsv_hi":  (125,255,255),
                      "color": "BLUE"},
    "CALPOL 500":    {"y":  0.38, "shelf": 3,
                      "hsv_lo":  (  0,  0,170), "hsv_hi":  (180, 40,255),
                      "color": "WHITE"},
}

SCAN_POSES = {
    1: [ -1.5708, -1.50,  2.00, -2.10, -1.57, 0.00 ],
    2: [ -1.5708, -1.20,  1.60, -2.00, -1.57, 0.00 ],
    3: [ -1.5708, -0.90,  1.20, -1.90, -1.57, 0.00 ],
}
HOME_POSE   = [  0.00, -1.57,  1.57, -1.57, -1.57, 0.00 ]
TRAVEL_POSE = [  0.00, -2.00,  2.00, -1.57, -1.57, 0.00 ]

# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

def step(n=1):
    for _ in range(n):
        if robot.step(TIMESTEP) == -1:
            raise SystemExit

def set_arm(pose, steps=80):
    for m, a in zip(arm_motors, pose):
        m.setPosition(a)
    step(steps)

def move_rail(y, tol=0.015, timeout=600):
    rail_motor.setPosition(y)
    for _ in range(timeout):
        step()
        if abs(rail_sensor.getValue() - y) < tol:
            return

def capture_bgr():
    raw = wrist_cam.getImage()
    arr = np.frombuffer(raw, np.uint8).reshape(CAM_H, CAM_W, 4)
    return arr[:, :, :3].copy()

def apply_mask(bgr, info):
    hsv  = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo   = np.array(info["hsv_lo"], np.uint8)
    hi   = np.array(info["hsv_hi"], np.uint8)
    mask = cv2.inRange(hsv, lo, hi)
    if "hsv_lo2" in info:
        mask |= cv2.inRange(hsv,
                            np.array(info["hsv_lo2"], np.uint8),
                            np.array(info["hsv_hi2"], np.uint8))
    k    = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask

def overlay_mask(bgr, mask, color_bgr):
    """Colour-tint the masked region on the frame."""
    out   = bgr.copy()
    alpha = 0.45
    colour_layer        = np.zeros_like(bgr)
    colour_layer[mask > 0] = color_bgr
    out = cv2.addWeighted(out, 1 - alpha, colour_layer, alpha, 0)

    # Draw centroid if blob found
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        best = max(contours, key=cv2.contourArea)
        if cv2.contourArea(best) > 150:
            M  = cv2.moments(best)
            if M["m00"] > 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                cv2.drawContours(out, [best], -1, (0, 255, 0), 2)
                cv2.circle(out, (cx, cy), 6, (0, 255, 255), -1)
                cv2.putText(out, f"({cx},{cy})",
                            (cx + 8, cy - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return out

COLOUR_OVERLAY = {
    "RED":    (  0,   0, 220),
    "GREEN":  (  0, 200,   0),
    "YELLOW": (  0, 220, 220),
    "CYAN":   (220, 220,   0),
    "ORANGE": (  0, 140, 255),
    "PURPLE": (200,   0, 200),
    "PINK":   (180,   0, 255),
    "BLUE":   (220,  80,   0),
    "WHITE":  (220, 220, 220),
}

# ─────────────────────────────────────────────────────────────────────────────
# Main debug loop
# ─────────────────────────────────────────────────────────────────────────────
if not HAVE_CV2:
    print("OpenCV missing – idle loop only")
    while robot.step(TIMESTEP) != -1:
        pass

OUT_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "vision_debug")
os.makedirs(OUT_DIR, exist_ok=True)
print(f"✓ Output directory: {os.path.abspath(OUT_DIR)}")

print("\nInitialising …")
rail_motor.setPosition(0.0)
set_arm(HOME_POSE, steps=100)
step(60)

# Collect medicines by shelf
from collections import defaultdict
by_shelf = defaultdict(list)
for med, info in BIN_CATALOGUE.items():
    by_shelf[info["shelf"]].append(med)

for shelf_num in sorted(by_shelf.keys()):
    meds = by_shelf[shelf_num]
    print(f"\n── Shelf {shelf_num}  ({len(meds)} medicines) ──")

    for med in meds:
        info     = BIN_CATALOGUE[med]
        target_y = info["y"]

        print(f"  → {med}  Y={target_y:+.2f} m  ({info['color']})")

        # Travel
        set_arm(TRAVEL_POSE, steps=50)
        # Rail align
        move_rail(target_y)
        # Scan pose
        set_arm(SCAN_POSES[shelf_num], steps=90)
        step(40)   # settle

        bgr  = capture_bgr()
        mask = apply_mask(bgr, info)

        # Count detected pixels
        pixel_count = int(np.sum(mask > 0))
        detected    = pixel_count > 150

        # Save raw frame
        raw_path = os.path.join(OUT_DIR,
                                f"raw_shelf{shelf_num}_Y{target_y:+.2f}.png")
        cv2.imwrite(raw_path, bgr)

        # Save annotated overlay
        overlay  = overlay_mask(bgr, mask,
                                COLOUR_OVERLAY.get(info["color"], (128,128,128)))
        label    = f"{med} | {info['color']} | {'DETECTED' if detected else 'NOT FOUND'}"
        cv2.putText(overlay, label, (6, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.putText(overlay, f"pixels={pixel_count}", (6, 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (200, 200, 200), 1)

        safe_name    = med.replace(" ", "_").replace("/", "-")
        overlay_path = os.path.join(OUT_DIR,
                                    f"mask_{safe_name}_shelf{shelf_num}.png")
        cv2.imwrite(overlay_path, overlay)

        status = "✓ DETECTED" if detected else "⚠  NOT FOUND"
        print(f"     {status}  ({pixel_count} px)  → {os.path.basename(overlay_path)}")

    # Return to travel between shelves
    set_arm(TRAVEL_POSE, steps=40)

# Home
move_rail(0.0)
set_arm(HOME_POSE, steps=80)

print(f"\n✓ Vision debug complete.  Images saved to:\n  {os.path.abspath(OUT_DIR)}\n")
print("Check the mask_*.png files.")
print("If a medicine shows 'NOT FOUND', adjust its hsv_lo/hi in the catalogue.\n")

# Idle
while robot.step(TIMESTEP) != -1:
    step()
