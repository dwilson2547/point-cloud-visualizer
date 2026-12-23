import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from pcv_rko_lio.head_fit import fit, fit_with_quarters, flat_clouds

ELEVATIONS = np.radians(np.arange(-15, 16, 2))
AZIMUTHS = np.radians(np.arange(0, 360, 0.4))
CAD_T = [0, 0.09998, -0.09998]
OFF = [0.4, -0.9, 1.1]  # degrees from CAD about x, y, z
TRUE_R = (Rotation.from_rotvec(np.radians(OFF)) * Rotation.from_euler("x", -90, degrees=True)).as_matrix()
TRUE_T = np.array([0.004, 0.09998, -0.09998])


def scan(rotation, origin, noise, rng):
    """What a lidar at `origin` sees of a 6 x 4.4 x 2.6 m room, in its own axes."""
    rays = np.stack(
        [
            np.cos(ELEVATIONS)[:, None] * np.cos(AZIMUTHS),
            np.cos(ELEVATIONS)[:, None] * np.sin(AZIMUTHS),
            np.repeat(np.sin(ELEVATIONS)[:, None], len(AZIMUTHS), 1),
        ],
        -1,
    )
    world = rays @ rotation.T
    low, high = np.array([-3.0, -2.2, -1.2]), np.array([3.0, 2.2, 1.4])
    with np.errstate(divide="ignore"):
        distance = np.where(world > 0, (high - origin) / world, (low - origin) / world).min(-1)
    return rays * (distance + rng.normal(0, noise, distance.shape))[..., None]


def head(noise=0.005, count=30):
    rng = np.random.default_rng(1)
    grids = []
    for _ in range(count):
        r = Rotation.from_euler("zyx", [rng.uniform(-180, 180), rng.uniform(-15, 15), 45 + rng.uniform(-15, 15)], degrees=True).as_matrix()
        at = rng.uniform([-1.5, -1, -0.3], [1.5, 1, 0.3])
        grids.append([scan(r, at, noise, rng), scan(r @ TRUE_R, at + r @ TRUE_T, noise, rng)])
    return np.array(grids)


def test_finds_how_b_is_turned_from_the_cad_drawing():
    start = (Rotation.from_euler("x", -90, degrees=True).as_matrix(), CAD_T)
    got = fit_with_quarters(head(count=40), start)
    np.testing.assert_allclose(got["off_cad_deg"], OFF, atol=0.1)
    np.testing.assert_allclose(got["translation_m"], TRUE_T, atol=0.0015)
    assert len(got["quarters_off_cad_deg"]) == 4
    np.testing.assert_allclose(np.mean(got["quarters_off_cad_deg"], axis=0), OFF, atol=0.15)


def test_says_so_when_the_lidars_share_nothing():
    grids = head(count=8)
    apart = grids.copy()
    apart[:, 1] = np.nan
    with pytest.raises(ValueError, match="flat surfaces in both"):
        fit(flat_clouds(apart), (TRUE_R, TRUE_T))
    grids[:, 1] += 50
    with pytest.raises(ValueError, match="too few"):
        fit(flat_clouds(grids), (TRUE_R, TRUE_T))
