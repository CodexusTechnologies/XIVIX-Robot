#!/bin/sh
# Rebuild everything that is derived from config/xivix.yaml, in the right order.
set -e
cd "$(dirname "$0")"
python3 mechanical/build.py                       # FreeCAD: STEP, STL, meshes, mass data
cd python
python3 -m xivix.gen_config                       # firmware constants
python3 -m xivix.export                           # URDF, MuJoCo, Webots, dashboard models
python3 -m xivix.study                            # torque, power, walking, push and standing results
python3 -m xivix.athletics test                   # jumps, running, getting up, carrying: approve what passes
python3 -m xivix.gen_config && python3 -m xivix.export
cd ..
python3 mechanical/fem.py                         # knee-bracket stress with the new loads
python3 mechanical/fit_check.py                   # do the motors fit, does the armour clear itself, are the sizes identical?
