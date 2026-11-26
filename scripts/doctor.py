#!/usr/bin/env python3
"""Read-only portability/dependency checks; never starts or moves a robot."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-only', action='store_true')
    args = parser.parse_args()
    checks = []
    def check(name, passed, detail=''):
        checks.append(bool(passed))
        print(f'{"OK" if passed else "FAIL"}: {name}' + (f' — {detail}' if detail else ''))
    meta = json.loads((ROOT/'config/static_navigation_map.json').read_text())
    map_keys = ('known_grid', 'ground_grid', 'world')
    if 'octomap' in meta:
        map_keys += ('octomap',)
    for key in map_keys:
        f = ROOT/meta[key]['file']
        check(key, f.is_file() and hashlib.sha256(f.read_bytes()).hexdigest() == meta[key]['sha256'])
    if meta.get('map_source') == 'gazebo_collision':
        for path in (ROOT/'scripts', ROOT/'src/uav_dog_nav2/scripts'):
            sys.path.insert(0, str(path))
        try:
            from click_nav_core import resolve_navigation_grid
            resolve_navigation_grid(ROOT)
        except (ImportError, OSError, ValueError, KeyError) as exc:
            check('geometry map metadata and safety guard', False, str(exc))
        else:
            check('geometry map metadata and safety guard', True)
    packages = sorted(ROOT.glob('src/**/package.xml'))
    check('source packages', len(packages) >= 8, str(len(packages)))
    check('ROS-independent planner', (ROOT/'scripts/plan_3d.py').is_file())
    if not args.source_only:
        deps = Path(os.environ.get('PX4_DEPS_DIR', ROOT/'_deps')).resolve()
        markers = []
        for package in packages:
            name = ET.parse(package).getroot().findtext('name')
            markers.append(ROOT/'install'/name/'share/ament_index/resource_index/packages'/name)
        missing = [str(p.relative_to(ROOT/'install')) for p in markers if not p.is_file()]
        check('workspace packages installed', (ROOT/'install/local_setup.bash').is_file() and not missing,
              ', '.join(missing))
        for command in ('ros2', 'gz'):
            check(command, shutil.which(command) is not None)
        for name in ('rclpy', 'numpy', 'px4_msgs.msg', 'control_input_msgs.msg', 'nav2_msgs.action', 'sensor_msgs_py.point_cloud2'):
            try:
                __import__(name)
                check(name, True)
            except ImportError as exc:
                check(name, False, str(exc))
        for rel in ('px4_runtime_v1.17.0/bin/px4', 'px4_runtime_v1.17.0/bin/px4-alias.sh',
                    'px4_runtime_v1.17.0/bin/px4-commander', 'agent_system_build/MicroXRCEAgent',
                    'px4_runtime_v1.17.0/rootfs/etc/init.d-posix/rcS', 'px4_runtime_v1.17.0/server.config',
                    'px4_runtime_v1.17.0/models/x500/model.sdf', 'px4_runtime_v1.17.0/models/x500_base/model.sdf'):
            check(rel, (deps/rel).is_file())
        for rel in ('px4_runtime_v1.17.0/bin/px4','agent_system_build/MicroXRCEAgent'):
            binary = deps/rel
            if binary.is_file() and shutil.which('ldd'):
                result = subprocess.run(['ldd',str(binary)], capture_output=True,text=True)
                check('dynamic libraries '+rel, result.returncode == 0 and 'not found' not in result.stdout,
                      result.stdout.strip() if 'not found' in result.stdout else '')
    return 0 if all(checks) else 1

if __name__ == '__main__':
    raise SystemExit(main())
