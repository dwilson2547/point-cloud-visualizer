"""IMU-prior registration over KISS-ICP components.

KISS-ICP's `register_frame` predicts each spin's motion with a constant-velocity
prior (`last_delta`) and lets ICP correct it, unconditionally — indoors that is a
divergence machine: handheld swings violate constant velocity at 10 Hz, and one
bad match poisons the local map for every scan after it (a 2-floor house
reconstructing as 4 levels). The estimator in handheld products keeps the IMU
*inside the loop*: it propagates the pose with the gyro between scans, lets ICP
only correct small residuals, and REJECTS gross corrections, coasting on the
prediction instead of accepting a lie.

This module is that estimator, built from KISS-ICP's own public components
(preprocessor, voxelizer, adaptive threshold, local map, registration):

    register_frame_with_prior(kiss, frame, timestamps, imu_delta,
                              gate_angle_deg, gate_translation_m)

`imu_delta` (4x4, rotation from the gyro integral, translation carried from the
last accepted delta) replaces the constant-velocity prior as the ICP initial
guess. After ICP, the accepted motion is compared against the prediction; a
correction larger than the gate is REJECTED: the frame is placed at the
prediction, the local map is updated at the predicted pose only (never with the
divergent one), and the adaptive threshold is not fed the rejected deviation.
Returns (deskewed_frame, source_points, gated_flag).
"""

from __future__ import annotations

import numpy as np

from kiss_icp.kiss_icp import KissICP


def _rotation_angle(matrix: np.ndarray) -> float:
    trace = np.clip(matrix[0, 0] + matrix[1, 1] + matrix[2, 2], -1.0, 3.0)
    return float(np.arccos((trace - 1.0) / 2.0))


def rodrigues(vec: np.ndarray) -> np.ndarray:
    """Rotation matrix from a rotation vector (axis * angle, rad)."""
    theta = float(np.linalg.norm(vec))
    if theta < 1e-12:
        return np.eye(3)
    k = vec / theta
    kmat = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(theta) * kmat + (1.0 - np.cos(theta)) * (kmat @ kmat)


def _restore_gravity_tilt(
    rotation: np.ndarray, decay: float = 0.2, max_tilt_deg: float = 3.0
) -> np.ndarray:
    """Softly pull a rotation matrix's +z axis toward world +z without changing yaw."""
    z_world = rotation[:, 2]
    cos_t = float(np.clip(z_world[2], -1.0, 1.0))
    theta = float(np.arccos(cos_t))
    if theta < 1e-6:
        return rotation
    max_rad = float(np.deg2rad(max_tilt_deg))
    target_theta = min(theta * (1.0 - decay), max_rad)
    corr_angle = theta - target_theta
    if corr_angle <= 1e-7:
        return rotation
    # Axis = z_world x [0, 0, 1] = [z_world[1], -z_world[0], 0]
    axis = np.array([z_world[1], -z_world[0], 0.0])
    axis_norm = float(np.linalg.norm(axis))
    if axis_norm < 1e-9:
        return rotation
    axis /= axis_norm
    return rodrigues(axis * corr_angle) @ rotation


# A gated spin coasts on the prediction; the carried translation decays by this
# factor per consecutive gated spin so a long gated stretch (corridor, stairwell)
# cannot plow forward at a stale velocity forever.
COAST_TRANSLATION_DECAY = 0.5


def register_frame_with_prior(
    kiss: KissICP,
    frame: np.ndarray,
    timestamps: np.ndarray,
    imu_delta: np.ndarray | None,
    gate_angle_deg: float = 8.0,
    gate_translation_m: float = 0.25,
    yaw_only: bool = False,
) -> tuple[np.ndarray, np.ndarray, bool]:
    # Motion compensation (identity when config.data.deskew is off — our gyro
    # deskew has already produced the frame).
    frame = kiss.preprocessor.preprocess(frame, timestamps, kiss.last_delta)
    source, frame_downsample = kiss.voxelize(frame)
    sigma = kiss.adaptive_threshold.get_threshold()

    # The prior: the IMU prediction when the gyro covered the window, else the
    # constant-velocity fallback (exactly KISS-ICP's stock behavior).
    prior_delta = imu_delta if imu_delta is not None else kiss.last_delta
    initial_guess = kiss.last_pose @ prior_delta

    new_pose = kiss.registration.align_points_to_map(
        points=source,
        voxel_map=kiss.local_map,
        initial_guess=initial_guess,
        max_correspondance_distance=3 * sigma,
        kernel=sigma,
    )
    if yaw_only:
        new_pose = new_pose.copy()
        new_pose[:3, :3] = _restore_gravity_tilt(new_pose[:3, :3])

    # Gate: how far did ICP move the pose away from the prediction?
    correction = np.linalg.inv(initial_guess) @ new_pose
    correction_angle = _rotation_angle(correction)
    correction_translation = float(np.linalg.norm(correction[:3, 3]))
    gated = (
        correction_angle > np.deg2rad(gate_angle_deg)
        or correction_translation > gate_translation_m
    )
    import os as _os
    if _os.environ.get("PCV_PRIOR_DEBUG"):
        import sys as _sys
        _sys.stderr.write(
            f"CORR {np.rad2deg(correction_angle):.3f} {correction_translation:.4f} {int(gated)}\n"
        )

    if gated:
        # Trust the prediction, not the match: keep the local map consistent
        # with the (IMU-propagated) trajectory and never let the divergent pose
        # touch the map or the adaptive threshold. The carried translation decays
        # so repeated gates converge to a stop instead of plowing on stale speed.
        new_pose = initial_guess
        kiss.local_map.update(frame_downsample, new_pose)
        kiss.last_delta = prior_delta.copy()
        kiss.last_delta[:3, 3] *= COAST_TRANSLATION_DECAY
        kiss.last_pose = new_pose
        return frame, source, True

    # Accepted: the stock KISS-ICP update path.
    kiss.adaptive_threshold.update_model_deviation(correction)
    kiss.local_map.update(frame_downsample, new_pose)
    kiss.last_delta = np.linalg.inv(kiss.last_pose) @ new_pose
    kiss.last_pose = new_pose
    return frame, source, False
