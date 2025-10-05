#!/usr/bin/env python3
# miro_dashboard.py

import argparse
import subprocess
import sys
import atexit
import signal
from dash import dcc, html
import dash
import dash_bootstrap_components as dbc

# --------------------------
# Argument parsing
# --------------------------
parser = argparse.ArgumentParser(
    description="Run the MiRo Dashboard with configurable options.",
    formatter_class=argparse.ArgumentDefaultsHelpFormatter
)
parser.add_argument("--host", default="0.0.0.0", help="Host IP address to run the server on")
parser.add_argument("--port", type=int, default=8050, help="TCP port to run the server on")
parser.add_argument("--debug", type=bool, default=False, help="Enable debug mode (hot reload)")
parser.add_argument("--help-ports", action="store_true", help="Show help about port cleanup behavior and exit")
args = parser.parse_args()

if args.help_ports:
    print("""
Port Cleanup Behavior:
- The dashboard automatically frees the port on exit.
- It first tries to kill the process using the port as the current user.
- If that fails, it will attempt to use 'sudo' (you may be prompted for a password).
- Works for normal exit, Ctrl+C, or termination signals.
""")
    sys.exit(0)

# --------------------------
# Port management
# --------------------------
def kill_port(port):
    """Kill process using TCP port, with optional sudo fallback."""
    try:
        subprocess.run(["fuser", f"{port}/tcp", "-k"], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        print(f"[INFO] Port {port} cleared (without sudo).")
    except subprocess.CalledProcessError:
        try:
            print(f"[INFO] Attempting to clear port {port} with sudo...")
            subprocess.run(["sudo", "fuser", f"{port}/tcp", "-k"], check=True)
            print(f"[INFO] Port {port} cleared (with sudo).")
        except subprocess.CalledProcessError:
            print(f"[WARN] Failed to clear port {port}. It may not be in use or permission denied.")

atexit.register(lambda: kill_port(args.port))

def handle_exit(signum, frame):
    print(f"[INFO] Caught signal {signum}, cleaning up...")
    kill_port(args.port)
    sys.exit(0)

for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, handle_exit)

# --------------------------
# Dash app initialization
# --------------------------
app = dash.Dash(
    __name__,
    external_stylesheets=[dbc.themes.FLATLY],
    suppress_callback_exceptions=True
)
app.title = "MiRo Dashboard"

# --------------------------
# Import layout components
# --------------------------
from views.modals import dashboard_modals
from views.rows import dashboard_rows
from views.tooltips import dashboard_tooltips
from controllers.intervals import dashboard_intervals

# --------------------------
# Dynamic layout generation
# --------------------------
def generate_dashboard_layout():
    """Generate dashboard layout dynamically from dashboard_rows."""
    row_keys = [k for k in dashboard_rows.keys() if k != "Row_btm"]
    layout_children = [dashboard_rows[k] for k in sorted(row_keys)]
    layout_children += [
        dashboard_rows.get("Row_btm", html.Div()),
        dashboard_modals,
        dashboard_tooltips,
        dashboard_intervals,
        dcc.Store(
            id="motivation_memory",
            data={"social": [], "ball": []}
        ),
    ]
    return html.Div(layout_children)

app.layout = generate_dashboard_layout()

# --------------------------
# ScatterGL helper
# --------------------------
def scatter_or_scattergl(x, y, mode="lines+markers", use_gl=True, **kwargs):
    """Return Scatter or ScatterGL based on use_gl flag."""
    import plotly.graph_objects as go
    cls = go.Scattergl if use_gl else go.Scatter
    return cls(x=x, y=y, mode=mode, **kwargs)

# --------------------------
# Register all callbacks
# --------------------------
from models.callback_fast import register_callbacks as register_fast
from models.callback_medium import register_callbacks as register_medium
from models.callback_slow import register_callbacks as register_slow
from models.callback_modal import register_callbacks as register_modal

for register in [register_fast, register_medium, register_slow, register_modal]:
    register(app)

# --------------------------
# Run server (Dash 3.x)
# --------------------------
if __name__ == "__main__":
    print(f"[INFO] Starting MiRo Dashboard on {args.host}:{args.port} (debug={args.debug})")
    app.run(debug=args.debug, host=args.host, port=args.port, threaded=True)
