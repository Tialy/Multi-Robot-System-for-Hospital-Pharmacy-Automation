"""mapping_controller controller."""

# ============================================================
#  TurtleBot3 – Mapping & Occupancy Grid Generation
#  Keyboard: W/A/S/D to drive,  Q to save and exit
#
#  Pressing Q saves THREE files automatically:
#    • map_data.npy       – binary occupancy grid (numpy)
#    • map_meta.json      – resolution & origin metadata
#    • occupancy_map.png  – human-readable labelled floor-plan
#
# ──────────────────────────────────────────────────────────────
#  DEVICE SETUP (first-time only)
#  The default TurtleBot3Burger world does NOT include GPS or
#  InertialUnit.  Add them in Webots Scene Tree:
#    1. Click TurtleBot3Burger → children field → Add node
#    2. Add GPS         → set name = "gps"
#    3. Add InertialUnit → set name = "inertial unit"
#    4. Ctrl+S  (save world)
#
#  Or insert into your .wbt inside TurtleBot3Burger { children [:
#    GPS { name "gps" }
#    InertialUnit { name "inertial unit" }
# ============================================================

import json
import math
import numpy as np
from controller import Robot

# ─────────────────────────── Constants ────────────────────────────

MAX_SPEED       = 6.28    # rad/s  (TurtleBot3 motor limit)
LINEAR_SPEED    = 10.3     # m/s
ANGULAR_SPEED   = 1.5     # rad/s

MAP_RESOLUTION  = 0.05    # metres per cell
MAP_WIDTH_M     = 10.0    # total map width  [m]
MAP_HEIGHT_M    = 10.0    # total map height [m]
MAP_ORIGIN_X    = -5.0    # world-x at grid col = 0
MAP_ORIGIN_Y    = -5.0    # world-y at grid row = 0

LOG_ODDS_OCC    =  0.85   # log-odds increment – occupied hit
LOG_ODDS_FREE   = -0.40   # log-odds increment – free (ray passes through)
LOG_ODDS_MAX    =  3.5    # saturation cap (+)
LOG_ODDS_MIN    = -3.5    # saturation cap (-)
LIDAR_MAX_RANGE =  3.5    # LDS-01 max range [m]
SAVE_KEY        = ord('Q')

WHEEL_RADIUS    = 0.033   # m  – TurtleBot3 Burger
WHEEL_BASE      = 0.160   # m

# ── Device names – edit here if yours differ ──────────────────────
DEV_LIDAR = "LDS-01"
DEV_GPS   = "gps"
DEV_IMU   = "inertial unit"
DEV_LEFT  = "left wheel motor"
DEV_RIGHT = "right wheel motor"


# ═══════════════════════════════════════════════════════════════════
#  Safe device helper
# ═══════════════════════════════════════════════════════════════════
def get_device_safe(robot_instance, name):
    """Returns the device or None, printing all available names on failure."""
    device = robot_instance.getDevice(name)
    if device is None:
        print(f"\n[ERROR] Device '{name}' not found on robot!")
        print("  Available devices:")
        for i in range(robot_instance.getNumberOfDevices()):
            d = robot_instance.getDeviceByIndex(i)
            print(f"    [{i}]  '{d.getName()}'  ({type(d).__name__})")
        print("  → Fix the DEV_* constants at the top of this script,")
        print("    or add the missing node to your .wbt world.\n")
    return device


# ═══════════════════════════════════════════════════════════════════
#  MapManager  –  log-odds occupancy grid + visualisation
# ═══════════════════════════════════════════════════════════════════
class MapManager:
    """
    Builds and stores a 2-D log-odds occupancy grid.

    LiDAR point projection  (robot frame → world frame)
    ────────────────────────────────────────────────────
    For ray i with measured range r_i and local bearing φ_i:

      Global bearing  =  robot_yaw + φ_i

      P_world.x  =  robot_x  +  r_i · cos( robot_yaw + φ_i )
      P_world.y  =  robot_y  +  r_i · sin( robot_yaw + φ_i )

    This is equivalent to rotating the local point by the 2-D
    rotation matrix R(θ) and adding the GPS translation t:

        R(θ) = | cos θ  -sin θ |       t = | robot_x |
               | sin θ   cos θ |           | robot_y |

        P_world = R(θ) · [r·cosφ, r·sinφ]ᵀ + t

    World → Grid cell:
        col = floor( (P_world.x - origin_x) / resolution )
        row = floor( (P_world.y - origin_y) / resolution )

    Log-odds update:
        Cells along the beam       → l += LOG_ODDS_FREE
        Cell at the beam endpoint  → l += LOG_ODDS_OCC   (if < max range)
        All values clamped to [LOG_ODDS_MIN, LOG_ODDS_MAX]
    """

    def __init__(self, width_m, height_m, resolution, origin_x, origin_y):
        self.resolution = resolution
        self.origin_x   = origin_x
        self.origin_y   = origin_y
        self.cols       = int(round(width_m  / resolution))
        self.rows       = int(round(height_m / resolution))
        # 0.0 = unknown (p = 0.5)
        self.log_odds   = np.zeros((self.rows, self.cols), dtype=np.float32)

    # ── coordinate helpers ────────────────────────────────────────

    def world_to_grid(self, wx, wy):
        """Return (row, col) or None if outside map bounds."""
        col = int((wx - self.origin_x) / self.resolution)
        row = int((wy - self.origin_y) / self.resolution)
        if 0 <= row < self.rows and 0 <= col < self.cols:
            return row, col
        return None

    def grid_to_world(self, row, col):
        """Return world (x, y) at the centre of cell (row, col)."""
        wx = self.origin_x + (col + 0.5) * self.resolution
        wy = self.origin_y + (row + 0.5) * self.resolution
        return wx, wy

    # ── Bresenham ray-trace ───────────────────────────────────────

    @staticmethod
    def _bresenham(r0, c0, r1, c1):
        """Yield every (row, col) on the line from (r0,c0) to (r1,c1),
        excluding the endpoint itself."""
        dr = abs(r1 - r0);  dc = abs(c1 - c0)
        sr = 1 if r1 > r0 else -1
        sc = 1 if c1 > c0 else -1
        err = dr - dc
        r, c = r0, c0
        while (r, c) != (r1, c1):
            yield r, c
            e2 = 2 * err
            if e2 > -dc: err -= dc;  r += sr
            if e2 <  dr: err += dr;  c += sc

    # ── main grid update ──────────────────────────────────────────

    def update(self, lidar_ranges, lidar_angles,
               robot_x, robot_y, robot_yaw):
        """Integrate one full LiDAR scan into the log-odds grid."""
        robot_cell = self.world_to_grid(robot_x, robot_y)
        if robot_cell is None:
            return
        r0, c0 = robot_cell

        for r_meas, phi in zip(lidar_ranges, lidar_angles):
            if math.isnan(r_meas) or math.isinf(r_meas):
                continue

            is_hit  = r_meas < (LIDAR_MAX_RANGE - 0.01)
            r_trace = r_meas if is_hit else LIDAR_MAX_RANGE

            # Project beam endpoint to world frame
            ga    = robot_yaw + phi
            hit_x = robot_x + r_trace * math.cos(ga)
            hit_y = robot_y + r_trace * math.sin(ga)

            hit_cell = self.world_to_grid(hit_x, hit_y)
            if hit_cell is None:
                continue
            r1, c1 = hit_cell

            # Mark cells along beam as free
            for rr, cc in self._bresenham(r0, c0, r1, c1):
                self.log_odds[rr, cc] = np.clip(
                    self.log_odds[rr, cc] + LOG_ODDS_FREE,
                    LOG_ODDS_MIN, LOG_ODDS_MAX)

            # Mark endpoint as occupied
            if is_hit:
                self.log_odds[r1, c1] = np.clip(
                    self.log_odds[r1, c1] + LOG_ODDS_OCC,
                    LOG_ODDS_MIN, LOG_ODDS_MAX)

    # ── save: .npy  +  .json  +  .png ────────────────────────────

    def save(self,
             npy_path  = "map_data.npy",
             json_path = "map_meta.json",
             png_path  = "occupancy_map.png"):
        """
        Save all three outputs:
          1. map_data.npy      – uint8 binary grid (0=free, 1=occupied)
          2. map_meta.json     – metadata (resolution, origin, size)
          3. occupancy_map.png – human-readable labelled floor-plan
        """
        # 1 ── binary grid
        prob = 1.0 / (1.0 + np.exp(-self.log_odds))
        grid = (prob > 0.5).astype(np.uint8)
        np.save(npy_path, grid)
        print(f"[MapManager] Grid saved  → {npy_path}")

        # 2 ── metadata
        meta = {
            "resolution": self.resolution,
            "origin_x":   self.origin_x,
            "origin_y":   self.origin_y,
            "rows":       self.rows,
            "cols":       self.cols,
        }
        with open(json_path, "w") as fh:
            json.dump(meta, fh, indent=2)
        print(f"[MapManager] Meta saved  → {json_path}")

        # 3 ── PNG visualisation
        self._save_png(grid, png_path)

    # ── PNG renderer ─────────────────────────────────────────────

    def _save_png(self, grid, png_path):
        """
        Render the binary occupancy grid as a publication-quality
        labelled floor-plan PNG with:
          • World-frame axes (metres) + secondary grid-cell axes
          • 1 m / 0.5 m reference grid lines
          • Origin cross-hair, compass rose, scale bar
          • Stats info box and colour legend
        """
        try:
            import matplotlib
            matplotlib.use('Agg')       # headless – no display needed
            import matplotlib.pyplot as plt
            import matplotlib.patches as mpatches
        except ImportError:
            print("[MapManager] matplotlib not found – PNG skipped.")
            print("             Install:  pip install matplotlib")
            return

        ROWS, COLS = grid.shape
        ox   = self.origin_x
        oy   = self.origin_y
        res  = self.resolution
        x_max = ox + COLS * res
        y_max = oy + ROWS * res

        # ── Build RGBA image ───────────────────────────────────────
        # origin='lower' → row 0 = bottom (south), matches world Y-up
        img = np.zeros((ROWS, COLS, 4), dtype=np.float32)
        free_mask = (grid == 0)
        occ_mask  = (grid == 1)
        img[free_mask] = [0.96, 0.96, 0.96, 1.0]   # near-white  = free space
        img[occ_mask]  = [0.12, 0.12, 0.18, 1.0]   # dark navy   = wall / obstacle
        # cells never visited remain [0,0,0,0] → transparent over dark background

        # ── Figure & axes ──────────────────────────────────────────
        fig, ax = plt.subplots(figsize=(12, 12), facecolor='#1a1a2e')
        ax.set_facecolor('#1a1a2e')

        ax.imshow(img, origin='lower',
                  extent=[ox, x_max, oy, y_max],
                  interpolation='nearest', zorder=1)

        # ── Reference grid lines ───────────────────────────────────
        # Major: every 1 m (dashed)
        for xv in np.arange(ox, x_max + 0.01, 1.0):
            ax.axvline(xv, color='#4a4a6a', lw=0.5,  ls='--', alpha=0.6, zorder=2)
        for yv in np.arange(oy, y_max + 0.01, 1.0):
            ax.axhline(yv, color='#4a4a6a', lw=0.5,  ls='--', alpha=0.6, zorder=2)
        # Minor: every 0.5 m (dotted, faint)
        for xv in np.arange(ox, x_max + 0.01, 0.5):
            ax.axvline(xv, color='#3a3a5a', lw=0.25, ls=':',  alpha=0.35, zorder=2)
        for yv in np.arange(oy, y_max + 0.01, 0.5):
            ax.axhline(yv, color='#3a3a5a', lw=0.25, ls=':',  alpha=0.35, zorder=2)

        # ── Origin cross-hair ──────────────────────────────────────
        ax.plot(0, 0, '+', color='#ff6b6b', markersize=16,
                markeredgewidth=2.5, zorder=6)
        ax.annotate('Origin\n(0, 0)', xy=(0, 0), xytext=(0.15, 0.15),
                    fontsize=9, color='#ff6b6b', fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color='#ff6b6b', lw=1.2),
                    zorder=7)

        # ── Compass rose (top-right corner of map) ─────────────────
        cx, cy  = x_max - 0.7, y_max - 0.7
        alen    = 0.35
        ax.annotate('', xy=(cx, cy + alen), xytext=(cx, cy),
                    arrowprops=dict(arrowstyle='->', color='#ff6b6b', lw=2),
                    zorder=8)
        ax.annotate('', xy=(cx + alen, cy), xytext=(cx, cy),
                    arrowprops=dict(arrowstyle='->', color='#4fc3f7', lw=2),
                    zorder=8)
        ax.text(cx,        cy + alen + 0.1, 'N',
                ha='center', va='bottom', fontsize=11,
                color='#ff6b6b', fontweight='bold', zorder=8)
        ax.text(cx + alen + 0.1, cy,        'E',
                ha='left',   va='center', fontsize=11,
                color='#4fc3f7', fontweight='bold', zorder=8)

        # ── Scale bar (1 m, bottom-left corner) ───────────────────
        sb_x0, sb_y0 = ox + 0.2, oy + 0.2
        ax.plot([sb_x0, sb_x0 + 1.0], [sb_y0, sb_y0],
                '-', color='#ffd700', lw=4, zorder=7,
                solid_capstyle='round')
        for xv in [sb_x0, sb_x0 + 1.0]:
            ax.plot([xv, xv], [sb_y0 - 0.05, sb_y0 + 0.05],
                    '-', color='#ffd700', lw=2, zorder=7)
        ax.text(sb_x0 + 0.5, sb_y0 - 0.18, '1 m',
                ha='center', va='top', fontsize=9,
                color='#ffd700', fontweight='bold', zorder=7)

        # ── Map-width dimension arrow (above the map) ──────────────
        ax.annotate('', xy=(x_max, y_max + 0.35), xytext=(ox, y_max + 0.35),
                    arrowprops=dict(arrowstyle='<->', color='#b0bec5', lw=1.2),
                    annotation_clip=False, zorder=5)
        ax.text((ox + x_max) / 2, y_max + 0.55,
                f'{x_max - ox:.1f} m  ({COLS} cells @ {res} m/cell)',
                ha='center', va='bottom', fontsize=9,
                color='#b0bec5', zorder=5)

        # ── Stats info box (right of map) ──────────────────────────
        n_occ  = int(np.sum(occ_mask))
        n_free = int(np.sum(free_mask))
        info   = (f'Occupied : {n_occ:,} cells  ({n_occ * res**2:.2f} m²)\n'
                  f'Free       : {n_free:,} cells  ({n_free * res**2:.2f} m²)\n'
                  f'Resolution: {res} m/cell')
        ax.text(x_max + 0.1, oy, info,
                ha='left', va='bottom', fontsize=8.5,
                color='#cfd8dc', family='monospace',
                bbox=dict(boxstyle='round,pad=0.5', facecolor='#0d0d1e',
                          edgecolor='#4a4a6a', alpha=0.85),
                zorder=8)

        # ── Legend ─────────────────────────────────────────────────
        patches = [
            mpatches.Patch(facecolor='#f5f5f5', edgecolor='#888',
                           label='Free space'),
            mpatches.Patch(facecolor='#1e1e2e', edgecolor='#888',
                           label='Wall / Obstacle'),
            mpatches.Patch(facecolor='#1a1a2e', edgecolor='#888',
                           label='Unmapped'),
        ]
        ax.legend(handles=patches, loc='lower right', fontsize=9,
                  framealpha=0.85, facecolor='#0d0d1e',
                  edgecolor='#4a4a6a', labelcolor='#cfd8dc')

        # ── Axes labels, ticks, title ──────────────────────────────
        ax.set_xlabel('World X  [metres]', fontsize=11,
                      color='#b0bec5', labelpad=8)
        ax.set_ylabel('World Y  [metres]', fontsize=11,
                      color='#b0bec5', labelpad=8)
        ax.set_title('TurtleBot3 — 2D Occupancy Grid Map',
                     fontsize=15, color='#e0e0e0',
                     fontweight='bold', pad=18)

        ax.set_xlim(ox - 0.5,  x_max + 2.0)   # extra right margin for info box
        ax.set_ylim(oy - 0.5,  y_max + 0.8)
        ax.set_xticks(np.arange(ox, x_max + 0.01, 1.0))
        ax.set_yticks(np.arange(oy, y_max + 0.01, 1.0))
        ax.tick_params(colors='#90a4ae', labelsize=9)
        for spine in ax.spines.values():
            spine.set_edgecolor('#4a4a6a')

        # ── Secondary axes: grid-cell indices ─────────────────────
        ax2 = ax.secondary_xaxis(
            'top',
            functions=(lambda x: (x - ox) / res,
                       lambda c:  c * res + ox))
        ax3 = ax.secondary_yaxis(
            'right',
            functions=(lambda y: (y - oy) / res,
                       lambda r:  r * res + oy))
        ax2.set_xlabel('Grid column  [cells]', fontsize=9,
                       color='#78909c', labelpad=6)
        ax3.set_ylabel('Grid row  [cells]',    fontsize=9,
                       color='#78909c', labelpad=6)
        ax2.set_xticks([0, 50, 100, 150, COLS])
        ax3.set_yticks([0, 50, 100, 150, ROWS])
        ax2.tick_params(colors='#78909c', labelsize=8)
        ax3.tick_params(colors='#78909c', labelsize=8)

        plt.tight_layout()
        plt.savefig(png_path, dpi=180, bbox_inches='tight',
                    facecolor=fig.get_facecolor())
        plt.close(fig)
        print(f"[MapManager] Map PNG saved → {png_path}")


# ═══════════════════════════════════════════════════════════════════
#  MotorController  –  differential drive wrapper
# ═══════════════════════════════════════════════════════════════════
class MotorController:
    """
    Converts (v_linear, v_angular) to individual wheel speeds:
        ω_L = (v_lin - v_ang · L/2) / R
        ω_R = (v_lin + v_ang · L/2) / R
    where L = wheelbase, R = wheel radius.
    """

    def __init__(self, left_motor, right_motor):
        self.lm = left_motor
        self.rm = right_motor
        for m in (self.lm, self.rm):
            m.setPosition(float("inf"))   # velocity-control mode
            m.setVelocity(0.0)

    def set_velocity(self, v_lin, v_ang):
        wl = (v_lin - v_ang * WHEEL_BASE / 2.0) / WHEEL_RADIUS
        wr = (v_lin + v_ang * WHEEL_BASE / 2.0) / WHEEL_RADIUS
        self.lm.setVelocity(float(np.clip(wl, -MAX_SPEED, MAX_SPEED)))
        self.rm.setVelocity(float(np.clip(wr, -MAX_SPEED, MAX_SPEED)))

    def stop(self):
        self.set_velocity(0.0, 0.0)


# ═══════════════════════════════════════════════════════════════════
#  Webots boilerplate – Robot instance + device setup
# ═══════════════════════════════════════════════════════════════════

robot    = Robot()
timestep = int(robot.getBasicTimeStep())

# ── Get & validate devices ────────────────────────────────────────
lidar = get_device_safe(robot, DEV_LIDAR)
gps   = get_device_safe(robot, DEV_GPS)
imu   = get_device_safe(robot, DEV_IMU)
lm    = get_device_safe(robot, DEV_LEFT)
rm    = get_device_safe(robot, DEV_RIGHT)

if None in (lidar, gps, imu, lm, rm):
    print("[FATAL] One or more devices missing. Fix DEV_* names and restart.")
    raise SystemExit(1)

# ── Enable sensors ────────────────────────────────────────────────
keyboard = robot.getKeyboard()
keyboard.enable(timestep)

lidar.enable(timestep)
lidar.enablePointCloud()
gps.enable(timestep)
imu.enable(timestep)

# ── Initialise subsystems ─────────────────────────────────────────
motors = MotorController(lm, rm)
mapper = MapManager(MAP_WIDTH_M, MAP_HEIGHT_M,
                    MAP_RESOLUTION, MAP_ORIGIN_X, MAP_ORIGIN_Y)

# Pre-compute LiDAR bearing array (constant for LDS-01: 360 rays, 0→2π CCW)
num_rays     = lidar.getNumberOfPoints()
lidar_fov    = lidar.getFov()
lidar_angles = np.linspace(0.0, lidar_fov, num_rays, endpoint=False)

map_saved = False

print("=" * 44)
print("  TurtleBot3 Mapping Controller")
print("=" * 44)
print("  W  – forward      S  – backward")
print("  A  – turn left    D  – turn right")
print("  Q  – SAVE MAP (npy + json + png) and exit")
print("=" * 44)

# ═══════════════════════════════════════════════════════════════════
#  Main loop
# ═══════════════════════════════════════════════════════════════════
while robot.step(timestep) != -1:

    # ── Read sensors ──────────────────────────────────────────────
    gps_vals  = gps.getValues()          # [x, y, z]
    robot_x   = gps_vals[0]
    robot_y   = gps_vals[1]
    robot_yaw = imu.getRollPitchYaw()[2] # yaw (rotation about world Z)

    ranges = np.array(lidar.getRangeImage(), dtype=np.float32)

    # ── Update occupancy grid ─────────────────────────────────────
    mapper.update(ranges, lidar_angles, robot_x, robot_y, robot_yaw)

    # ── Keyboard teleoperation ────────────────────────────────────
    key   = keyboard.getKey()
    v_lin = 0.0
    v_ang = 0.0

    if   key == ord('W'):
        v_lin =  LINEAR_SPEED
    elif key == ord('S'):
        v_lin = -LINEAR_SPEED
    elif key == ord('A'):
        v_ang =  ANGULAR_SPEED
    elif key == ord('D'):
        v_ang = -ANGULAR_SPEED
    elif key == SAVE_KEY and not map_saved:
        motors.stop()
        print("[Controller] Saving map …")
        mapper.save("map_data.npy", "map_meta.json", "occupancy_map.png")
        map_saved = True
        print("[Controller] Done – all 3 files saved. Simulation may be stopped.")
        break

    motors.set_velocity(v_lin, v_ang)

# ── Exit cleanup ──────────────────────────────────────────────────
motors.stop()