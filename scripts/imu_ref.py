"""Reference for src/imu.rs's Madgwick: what the Python daemon's
bmi088.get_quat computes (ahrs.filters.Madgwick().updateIMU, gain 0.033),
on fixed samples. Prints the quaternion after steps 1, 10 and 50, for the
Rust test. Run with any venv that has ahrs (reachy_mini's, on Linux):

    <reachy_mini>/.venv/bin/python -I scripts/imu_ref.py
"""

import math

import numpy as np
from ahrs.filters import Madgwick


def sample(i):
    """Gyro (rad/s) and accel (g), as get_quat feeds them; step 5 has a
    zero gyro (the filter then keeps q), step 7 a zero accel."""
    gyr = [0.3 * math.sin(i / 7), -0.2 + 0.01 * i, 0.05 * math.cos(i / 3)]
    acc = [0.1 * math.sin(i / 5), 0.2, 0.98 + 0.01 * math.cos(i)]
    if i == 5:
        gyr = [0.0, 0.0, 0.0]
    if i == 7:
        acc = [0.0, 0.0, 0.0]
    return gyr, acc


m = Madgwick()
q = np.array([1.0, 0.0, 0.0, 0.0])
for i in range(1, 51):
    gyr, acc = sample(i)
    q = m.updateIMU(q=q, gyr=np.array(gyr), acc=np.array(acc), dt=0.02)
    if i in (1, 10, 50):
        print(f"({i}, [{', '.join(f'{v:.15f}' for v in q)}]),")
