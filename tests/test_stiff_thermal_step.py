from dataclasses import replace
import math

import numpy as np
import pytest

from robot_thermal_performance import thermal
from robot_thermal_performance.drives.jmc_60asm400_ad60_thermal import thermal as JMC


def reference(params, initial, current, duration, extra=0.0):
    a, b = thermal.matrices(params, current, extra)
    steps = math.ceil(duration / thermal.max_substep_s(params))
    generator = np.zeros((5, 5))
    generator[:4, :4] = a
    generator[:4, 4] = b
    transition = np.eye(5) + (duration / steps) * generator
    return (np.linalg.matrix_power(transition, steps) @ [*initial, 1])[:4]


@pytest.mark.parametrize("capacity", [2.0, 0.00001])
def test_stiff_fit_trial_matches_discrete_euler_under_changing_current(capacity):
    params = replace(JMC, winding_heat_capacity_j_per_k=capacity)
    initial = [85., 42., 31., 19.]
    times = [0., 7., 14., 14., 22., 29.]
    currents = [0., 10., 10., 3., 3., 10.]
    expected = [initial]
    for index in range(1, len(times)):
        duration = times[index] - times[index-1]
        expected.append(reference(params, expected[-1], currents[index], duration) if duration else expected[-1])
    np.testing.assert_allclose(thermal.simulate(params, initial, times, currents), expected, rtol=5e-9)
    np.testing.assert_allclose(thermal.step(params, initial, 7., 3., 5.), reference(params, initial, 7., 3., 5.), rtol=5e-9)
