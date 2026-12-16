import json
import re
from pathlib import Path

import numpy as np
import pytest

from pcv_align.dual_calibrate import (
    NOMINAL_R_AB,
    NOMINAL_T_AB,
    CalibrationResult,
    _axis_angle,
    result_json,
    rotation_to_xyzw,
    se3,
)

TS_MODULE = Path(__file__).resolve().parents[2] / "src" / "dual-head-extrinsics.ts"


def xyzw_to_matrix(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def test_nominal_hinge_is_the_sensor_x_axis():
    np.testing.assert_allclose(NOMINAL_R_AB @ [1, 0, 0], [1, 0, 0])
    np.testing.assert_allclose(NOMINAL_R_AB @ [0, 0, 1], [0, 1, 0])
    assert np.isclose(np.linalg.det(NOMINAL_R_AB), 1.0)


def test_nominal_agrees_with_the_replay_module():
    # Two languages hold this constant; a change to one must not drift silently.
    text = TS_MODULE.read_text()
    block = text[text.index("export const NOMINAL_DUAL_HEAD_AB") :]
    t = json.loads(re.search(r"translation_m: (\[[^\]]+\])", block).group(1))
    q = re.search(r"rotation_xyzw: \[([^\]]+)\]", block).group(1)
    q = [float(v.replace("Math.SQRT1_2", "0.7071067811865476")) for v in q.split(",")]
    np.testing.assert_allclose(NOMINAL_T_AB, t)
    np.testing.assert_allclose(NOMINAL_R_AB, xyzw_to_matrix(q), atol=1e-12)


@pytest.mark.parametrize("deg", [0.0, 1.7, 90.0, 179.9, 180.0])
def test_quaternion_round_trip(deg):
    r = _axis_angle(np.array([0.3, -0.8, 0.5]), np.deg2rad(deg))
    np.testing.assert_allclose(xyzw_to_matrix(rotation_to_xyzw(r)), r, atol=1e-9)


def test_json_out_has_the_keys_the_replay_loads():
    result = CalibrationResult(
        x_ab=se3(NOMINAL_R_AB, NOMINAL_T_AB),
        map_fitness=0.9,
        map_rmse=0.01,
        ref_spread_deg=0.1,
        ref_spread_m=0.001,
        handeye_axis_ratio=0.5,
    )
    doc = json.loads(json.dumps(result_json(result, "test")))
    np.testing.assert_allclose(xyzw_to_matrix(doc["rotation_xyzw"]), NOMINAL_R_AB, atol=1e-12)
    np.testing.assert_allclose(doc["translation_m"], NOMINAL_T_AB)
