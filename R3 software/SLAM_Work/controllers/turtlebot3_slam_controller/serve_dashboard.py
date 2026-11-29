"""
serve_dashboard.py
==================
Run this from inside your controller folder:

    cd D:/New Volume G/HOME/ASY/PESU/Capstone/webot/controllers/turtlebot3_slam_controller
    python serve_dashboard.py

Then open:  http://localhost:8765/slam_dashboard.html

Serves slam_state.json with correct CORS + no-cache headers so the
dashboard can poll it from the browser without stale-data issues.
"""

import http.server
import socketserver
import os
import sys

PORT           = 8765
CONTROLLER_DIR = os.path.dirname(os.path.abspath(__file__))
os.chdir(CONTROLLER_DIR)


class CORSHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Access-Control-Allow-Origin",  "*")
        self.send_header("Access-Control-Allow-Methods", "GET, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma",  "no-cache")
        self.send_header("Expires", "0")
        super().end_headers()

    def do_OPTIONS(self):
        self.send_response(200)
        self.end_headers()

    def log_message(self, fmt, *args):
        # Only log errors, not every single poll request
        if args and str(args[1]) not in ("200", "304"):
            super().log_message(fmt, *args)


print("=" * 55)
print(f"  SLAM Dashboard Server")
print("=" * 55)
print(f"  Serving : {CONTROLLER_DIR}")
print(f"  URL     : http://localhost:{PORT}/slam_dashboard.html")
print(f"  Press Ctrl+C to stop")
print("=" * 55)
sys.stdout.flush()

# Allow port reuse so you can restart quickly without "address in use" error
socketserver.TCPServer.allow_reuse_address = True

with socketserver.TCPServer(("", PORT), CORSHandler) as httpd:
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[Server] Stopped.")