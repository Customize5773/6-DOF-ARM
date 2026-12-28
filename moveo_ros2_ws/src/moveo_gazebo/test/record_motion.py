"""Rekam satu gerak enam joint dari Gazebo untuk dibandingkan dengan analisis_moveo.m.

    docker/moveo.sh bash -c 'python3 src/moveo_gazebo/test/record_motion.py' > matlab/gerak_gazebo.csv
Kolom: waktu, posisi J1-J6, kecepatan J1-J6, effort J1-J6 (100 Hz).
"""
import sys

import numpy as np

from sim import ARM, Sim

sim = Sim(64, "/tmp/record_motion.log")
try:
    assert sim.move([-1.2, -0.9, -0.6, -1.5, 0.8, -1.0]) == 0
    assert sim.move([1.2, 1.0, 0.9, 1.5, -0.8, 1.0]) == 0
    col = sim.column(ARM)
    rows = [[s[0] - sim.samples[0][0], *(s[k][c] for k in (1, 2, 3) for c in col)] for s in sim.samples[::5]]
    np.savetxt(sys.stdout, rows, fmt="%.6g", delimiter=",")
finally:
    sim.close()
