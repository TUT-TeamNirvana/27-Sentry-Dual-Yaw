"""Start project-local PlotJuggler in the current user's logged-in desktop."""
import os
from pathlib import Path
import subprocess
out = Path(__file__).resolve().parent
root = out.parents[1]
prefix = root / 'build/plotjuggler-local/root'
env = os.environ.copy()
if not env.get('DISPLAY'):
    raise SystemExit('Run from the logged-in desktop terminal, with DISPLAY and X11 authorization.')
env['XDG_CONFIG_HOME'] = str(out/'gui_config')
env['LD_LIBRARY_PATH'] = ':'.join([str(prefix/'opt/ros/humble/lib'), str(prefix/'usr/lib/aarch64-linux-gnu'), '/opt/ros/humble/lib', env.get('LD_LIBRARY_PATH','')])
env['AMENT_PREFIX_PATH'] = str(prefix/'opt/ros/humble')+':/opt/ros/humble'
args = [str(prefix/'opt/ros/humble/lib/plotjuggler/plotjuggler'), '--nosplash', '--disable_opengl', '--plugin_folders', str(prefix/'opt/ros/humble/lib/plotjuggler'), '--layout', str(out/'mpc_live_layout.xml'), '--start_streamer', 'UDP Server', '--window_title', 'Tongji MPC - command and feedback (NO FIRE)']
raise SystemExit(subprocess.call(args, env=env))
