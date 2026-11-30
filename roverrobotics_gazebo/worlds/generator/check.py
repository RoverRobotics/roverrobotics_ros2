#!/usr/bin/env python3
"""Check that the committed generated files match a fresh build of the generator (for CI).

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.

    python3 check.py            # exit 0: identical; exit 1: lists changed, missing and stale files

Runs gen_assets.py and gen_worlds.py with --out into a temporary directory and compares every
generated file byte for byte with the package. Files in the generated directories that the
generator no longer writes are reported as stale. Tested with Python 3.12, numpy 1.26, OpenCV 4.6
(cv2.aruco), Pillow 10.2 and fonts-dejavu-core (requirements.txt).
"""

import filecmp
import os
import subprocess
import sys
import tempfile

from paths import HERE, SRC_PKG

# generated outputs, relative to the package; the logo source files (--import inputs) are excluded
GENERATED_DIRS = ['models/rr_world_assets', 'models/rr_markers', 'models/rover_robotics_logo/meshes']
GENERATED_FILES = ['models/rover_robotics_logo/model.sdf', 'models/rover_robotics_logo/model.config',
                   'models/rover_robotics_logo/materials/textures/rr_logo_billboard.png',
                   'models/rover_robotics_logo/materials/textures/rr_logo_ad_panel.png',
                   'models/rover_robotics_logo/materials/textures/rr_rover_land_arch.png',
                   'models/rover_robotics_logo/materials/textures/rr_logo_farm_gate.png',
                   'models/rover_robotics_logo/materials/textures/rr_logo_shop_sign.png',
                   'worlds/rover_proving_ground.sdf', 'worlds/rover_sidewalk.sdf', 'worlds/warehouse.sdf',
                   'worlds/pro_climb.sdf', 'worlds/zones.yaml', 'worlds/markers.yaml', 'worlds/city_traffic.yaml']


def files_under(root, rel):
    out = set()
    for d, _, fs in os.walk(os.path.join(root, rel)):
        for f in fs:
            out.add(os.path.relpath(os.path.join(d, f), root))
    return out


def main():
    with tempfile.TemporaryDirectory(prefix='rr_gen_') as tmp:
        for script in ('gen_assets.py', 'gen_worlds.py'):
            subprocess.run([sys.executable, os.path.join(HERE, script), '--out', tmp], check=True,
                           cwd=HERE, stdout=subprocess.DEVNULL)
        fresh = set()
        for rel in GENERATED_DIRS:
            fresh |= files_under(tmp, rel)
        fresh |= {f for f in GENERATED_FILES if os.path.exists(os.path.join(tmp, f))}
        committed = set(GENERATED_FILES)
        for rel in GENERATED_DIRS:
            committed |= files_under(SRC_PKG, rel)
        bad = []
        for f in sorted(fresh):
            p = os.path.join(SRC_PKG, f)
            if not os.path.exists(p):
                bad.append('missing in package: ' + f)
            elif not filecmp.cmp(p, os.path.join(tmp, f), shallow=False):
                bad.append('differs: ' + f)
        for f in sorted(committed - fresh):
            bad.append('stale (no longer generated): ' + f)
    for line in bad:
        print(line)
    print('generated files: %d, problems: %d' % (len(fresh), len(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
