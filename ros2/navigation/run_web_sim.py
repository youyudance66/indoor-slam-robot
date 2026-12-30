"""Preview the web interface with simulated motion and no hardware network."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Thread
import webbrowser

from web_server import Server

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'bringup'))
from check_live import WSL, as_wsl


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--no-browser', action='store_true')
    p.add_argument('--auto-avoid', action='store_true')
    keyboard = p.add_mutually_exclusive_group()
    keyboard.add_argument('--manual', action='store_true', default=True, help='enable keyboard control (default)')
    keyboard.add_argument('--auto-only', dest='manual', action='store_false', help='disable keyboard control')
    a = p.parse_args()
    manual_flags = ['--manual'] if a.manual else []
    room = HERE/'sim_maps'/'room_centered.yaml'
    if not room.exists():
        p.error('Missing local simulation map')
    directory = Path(tempfile.mkdtemp(prefix='ros_click_web_sim_'))
    child = subprocess.Popen([*WSL, 'unshare','-Urn','bash','-c',
        'ip link set lo up && exec "$@"','bash','env','NAV_AUTO_AVOID='+str(int(a.auto_avoid)),
        'bash',as_wsl(HERE/'run.sh'),'test-drive',as_wsl(room),
        '--no-rviz','--web-sim',as_wsl(directory),*manual_flags])
    try:
        with Server(directory,0,'sim',manual=a.manual) as server:
            thread = Thread(target=server.serve_forever,daemon=True)
            thread.start()
            url = 'http://'+server.host+'/'
            print('Simulation only; no physical robot. Logs: '+str(directory),flush=True)
            print('Web navigation: '+url+'  (Ctrl+C to close)',flush=True)
            if not a.no_browser:
                webbrowser.open(url)
            try:
                return child.wait()
            except KeyboardInterrupt:
                return 0
            finally:
                server.shutdown()
                thread.join()
    finally:
        (directory/'finish').touch()
        try:
            child.wait(timeout=4)
        except subprocess.TimeoutExpired:
            child.terminate()
            child.wait(timeout=4)


if __name__ == '__main__':
    sys.exit(main())
