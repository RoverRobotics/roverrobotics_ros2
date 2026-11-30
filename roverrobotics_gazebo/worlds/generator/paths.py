"""Where the generator reads its inputs and writes its outputs.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.

SRC_PKG is the roverrobotics_gazebo source tree this generator lives in (inputs: the packaged logo
files). OUT_PKG is where everything generated goes: the package itself by default, or the directory
given with `--out DIR` (or the RR_GEN_OUT environment variable), laid out like the package
(DIR/worlds, DIR/models/...). check.py uses that to compare a fresh build with the committed files.
"""

import argparse
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC_PKG = os.path.normpath(os.path.join(HERE, '..', '..'))


def _out_arg():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--out')
    a, _ = p.parse_known_args()
    return a.out


OUT_PKG = os.path.abspath(_out_arg() or os.environ.get('RR_GEN_OUT') or SRC_PKG)
OUT_WORLDS = os.path.join(OUT_PKG, 'worlds')
