"""
Live Visualiser  (Phase 2 -- understands zlib-compressed frames) — Occupancy Grid + A* Path Display
Run OUTSIDE Webots in a normal terminal.

pip install numpy matplotlib

Usage:
  1. python visualizer.py       ← start first (or after controller, auto-reconnects)
  2. Press Play in Webots
  3. Drive around in MANUAL mode to build the map
  4. Press P in Webots to switch to AUTO mode
  5. LEFT-CLICK anywhere on the map to set a navigation goal
  6. Watch the robot plan and follow the A* path in real time
"""

import socket, struct, json, threading, time, zlib
import numpy as np
import matplotlib
matplotlib.use('TkAgg')          # change to 'Qt5Agg' if TkAgg unavailable
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.lines import Line2D
from matplotlib.animation import FuncAnimation

# ──────────────────────────────────────────────────────────────
#  CONFIG  (must match controller.py)
# ──────────────────────────────────────────────────────────────
VIS_HOST = '127.0.0.1'
MAP_PORT = 54321
CMD_PORT = 54322

# ──────────────────────────────────────────────────────────────
#  SHARED STATE
# ──────────────────────────────────────────────────────────────
state = {
    'grid': None, 'robot_row': 100, 'robot_col': 100, 'robot_yaw': 0.0,
    'rows': 200, 'cols': 200, 'res': 0.05,
    'path': [],           # [[r,c], ...]
    'goal': None,         # [r,c] or None
    'mode': 'MANUAL',
    'updated': False,
}
state_lock = threading.Lock()

# ──────────────────────────────────────────────────────────────
#  SOCKET: receive grid from controller
# ──────────────────────────────────────────────────────────────
def recv_exact(s, n):
    buf = b''
    while len(buf) < n:
        chunk = s.recv(n - len(buf))
        if not chunk: raise ConnectionError("Disconnected")
        buf += chunk
    return buf

def receiver_thread():
    while True:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            print(f"[Vis] Connecting to controller {VIS_HOST}:{MAP_PORT}...")
            s.connect((VIS_HOST, MAP_PORT))
            print("[Vis] Connected to controller!")
            while True:
                flen  = struct.unpack('>I', recv_exact(s, 4))[0]
                frame = recv_exact(s, flen)
                mlen  = struct.unpack('>I', frame[:4])[0]
                meta  = json.loads(frame[4:4+mlen].decode())
                rows, cols = meta['rows'], meta['cols']
                payload = frame[4+mlen:]
                # Phase 2: the controller may zlib-compress the grid. It is a
                # 3-valued array, so it packs ~3.5x -- 48 Mbit/s of Wi-Fi
                # becomes 2.7 Mbit/s. `zlib` in the metadata keeps this
                # backward compatible with an uncompressed sender.
                if meta.get('zlib'):
                    payload = zlib.decompress(payload)
                grid  = np.frombuffer(payload, dtype=np.int8).reshape(rows, cols).copy()
                with state_lock:
                    state.update({
                        'grid': grid, 'rows': rows, 'cols': cols,
                        'res':  meta['res'],
                        'robot_row': meta['robot_row'], 'robot_col': meta['robot_col'],
                        'robot_yaw': meta['robot_yaw'],
                        'path': meta.get('path', []),
                        'goal': meta.get('goal', None),
                        'mode': meta.get('mode', 'MANUAL'),
                        'updated': True,
                    })
        except Exception as e:
            print(f"[Vis] Connection error: {e}. Retrying in 2 s...")
            time.sleep(2)

# ──────────────────────────────────────────────────────────────
#  SOCKET: send goal to controller
# ──────────────────────────────────────────────────────────────
def send_goal(row, col):
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(2.0)
        s.connect((VIS_HOST, CMD_PORT))
        s.sendall(json.dumps({'type': 'goal', 'row': row, 'col': col}).encode())
        s.close()
        print(f"[Vis] Goal sent → row={row}  col={col}")
    except Exception as e:
        print(f"[Vis] Could not send goal: {e}")

# ──────────────────────────────────────────────────────────────
#  RENDERING HELPERS
# ──────────────────────────────────────────────────────────────
MODE_COLORS = {
    'MANUAL':   '#4fc3f7',
    'AUTO':     '#a5d6a7',
    'AVOIDING': '#ef9a9a',
}

def grid_to_rgb(grid):
    rgb = np.full((*grid.shape, 3), 200, dtype=np.uint8)   # default: grey (unknown)
    rgb[grid == 0]   = [240, 240, 240]   # free  → light
    rgb[grid == 1]   = [28,  37,  58]    # occ   → dark navy
    return rgb

# ──────────────────────────────────────────────────────────────
#  MAIN
# ──────────────────────────────────────────────────────────────
def main():
    threading.Thread(target=receiver_thread, daemon=True).start()

    plt.style.use('dark_background')
    fig, ax = plt.subplots(figsize=(10, 10))
    fig.patch.set_facecolor('#0d1117')
    ax.set_facecolor('#0d1117')

    fig.suptitle('TurtleBot3 — Occupancy Grid  |  A* Navigation',
                 fontsize=13, color='#e0e0e0', fontweight='bold', y=0.975)

    # Map image
    im = ax.imshow(np.full((200, 200, 3), 200, dtype=np.uint8),
                   origin='upper', interpolation='nearest', zorder=1)

    # Path line
    path_line, = ax.plot([], [], '-', color='#00e5ff', linewidth=1.8,
                         alpha=0.85, zorder=3, label='A* path')

    # Goal marker
    goal_marker, = ax.plot([], [], '*', color='#ffd600', markersize=16,
                           zorder=5, label='Goal')

    # Robot dot + arrow
    robot_dot,   = ax.plot([], [], 'o', color='#ff1744', markersize=10, zorder=6)
    robot_arrow  = [None]

    # Waypoint scatter
    wp_scatter   = [None]

    # Mode badge
    mode_box = ax.text(0.01, 0.01, 'MANUAL', transform=ax.transAxes,
                       fontsize=11, fontweight='bold', va='bottom',
                       color='#0d1117',
                       bbox=dict(facecolor='#4fc3f7', edgecolor='none',
                                 boxstyle='round,pad=0.4'),
                       zorder=10)

    # Stats text
    stats_txt = ax.text(0.01, 0.97, '', transform=ax.transAxes,
                        fontsize=8, va='top', color='#b0bec5',
                        family='monospace', zorder=10)

    # Instruction text
    ax.text(0.99, 0.01,
            'LEFT-CLICK = set goal (AUTO mode)\nSwitch mode: press P in Webots',
            transform=ax.transAxes, fontsize=7.5, va='bottom', ha='right',
            color='#546e7a', style='italic')

    # Legend
    legend_handles = [
        mpatches.Patch(color=np.array([28,37,58])/255,    label='Occupied'),
        mpatches.Patch(color=np.array([240,240,240])/255, label='Free'),
        mpatches.Patch(color=np.array([200,200,200])/255, label='Unknown'),
        Line2D([0],[0], color='#00e5ff', lw=2,            label='A* path'),
        Line2D([0],[0], marker='*', color='#ffd600',
               markersize=10, linestyle='None',            label='Goal'),
        Line2D([0],[0], marker='o', color='#ff1744',
               markersize=8,  linestyle='None',            label='Robot'),
    ]
    ax.legend(handles=legend_handles, loc='lower right', fontsize=8,
              facecolor='#161b22', edgecolor='#30363d', labelcolor='#c9d1d9')

    ax.set_xlabel('Column  (W ←  → E)', color='#555', fontsize=9)
    ax.set_ylabel('Row     (N ↑  ↓ S)', color='#555', fontsize=9)
    ax.tick_params(colors='#444')
    plt.tight_layout(rect=[0, 0, 1, 0.965])

    # ── Click handler ────────────────────────────────────────
    def on_click(event):
        if event.inaxes != ax: return
        if event.button != 1:  return   # left click only
        col = int(round(event.xdata))
        row = int(round(event.ydata))
        with state_lock:
            rows = state['rows']; cols = state['cols']
        if 0 <= row < rows and 0 <= col < cols:
            send_goal(row, col)

    fig.canvas.mpl_connect('button_press_event', on_click)

    # ── Artists that need clean removal ──────────────────────
    artists = {'dot_arrow': None, 'wp': None}

    def update(_):
        with state_lock:
            if not state['updated']: return [im]
            grid    = state['grid'].copy()
            rr      = state['robot_row']
            rc      = state['robot_col']
            yaw     = state['robot_yaw']
            path    = list(state['path'])
            goal    = state['goal']
            mode    = state['mode']
            rows    = state['rows']
            cols    = state['cols']
            res     = state['res']
            state['updated'] = False

        # Map image
        im.set_data(grid_to_rgb(grid))
        im.set_extent([0, cols, rows, 0])
        ax.set_xlim(0, cols); ax.set_ylim(rows, 0)

        # Path line
        if path:
            pc = np.array(path)
            path_line.set_data(pc[:,1], pc[:,0])
        else:
            path_line.set_data([], [])

        # Goal marker
        if goal:
            goal_marker.set_data([goal[1]], [goal[0]])
        else:
            goal_marker.set_data([], [])

        # Robot
        robot_dot.set_data([rc], [rr])
        if artists['dot_arrow']:
            artists['dot_arrow'].remove()
        alen = 12
        arrow = ax.annotate('', xy=(rc + alen*np.cos(yaw), rr - alen*np.sin(yaw)),
                            xytext=(rc, rr),
                            arrowprops=dict(arrowstyle='->', color='#ff9100', lw=2.5),
                            zorder=7)
        artists['dot_arrow'] = arrow

        # Waypoint dots
        if artists['wp']:
            artists['wp'].remove(); artists['wp'] = None
        if path and len(path) > 2:
            pc = np.array(path[::5])   # every 5th point
            sc = ax.scatter(pc[:,1], pc[:,0], s=6, color='#00bcd4',
                            alpha=0.5, zorder=4)
            artists['wp'] = sc

        # Mode badge
        mode_box.set_text(f'  {mode}  ')
        mode_box.get_bbox_patch().set_facecolor(MODE_COLORS.get(mode, '#ffffff'))

        # Stats
        wx =  (rc - cols//2) * res
        wy = -(rr - rows//2) * res
        n_occ  = int(np.sum(grid == 1))
        n_free = int(np.sum(grid == 0))
        goal_str = f"({goal[0]},{goal[1]})" if goal else "—"
        stats_txt.set_text(
            f"Pose:  x={wx:+.2f} m  y={wy:+.2f} m  θ={np.degrees(yaw):+.1f}°\n"
            f"Map:   occ={n_occ}  free={n_free}\n"
            f"Goal:  {goal_str}   Path pts: {len(path)}"
        )
        return [im]

    ani = FuncAnimation(fig, update, interval=200, blit=False, cache_frame_data=False)
    plt.show()


if __name__ == '__main__':
    main()