import numpy as np
import pytest

from yahboomcar_nav.scan_deskew import beam_offsets, compensate


def test_ros_beam_times_keep_original_indices():
    np.testing.assert_allclose(beam_offsets(np.array([2, 12]), 360, 0.0005, 0, 0, 0),
                               [0.001, 0.006])


def test_missing_timing_and_legacy_wrap():
    index = np.array([0, 1, 2, 359])
    np.testing.assert_allclose(beam_offsets(index, 360, 0, 0, 0, 0), 0)
    np.testing.assert_allclose(beam_offsets(index, 360, 0, 0.18, 1, 0.02),
                               [-0.1995, -0.02, -0.0205, -0.199])


@pytest.mark.parametrize('speed', [-np.pi / 2, 0, np.pi / 2])
def test_stationary_wall_with_moving_robot(speed):
    times = np.linspace(-0.056, 0.056, 97)
    reference = np.array([0.0, 0.0, np.pi])
    # The sample poses cross the +/-pi wrap, as TF yaw does.
    angle = reference[2] + speed * times + speed * times**2
    knots = times[::16]
    knot_angle = reference[2] + speed * knots + speed * knots**2
    poses = np.column_stack((0.15 * knots, -0.05 * knots,
                             (knot_angle + np.pi) % (2 * np.pi) - np.pi))
    wall = np.column_stack((np.full(len(times), 2.0), np.linspace(-0.8, 0.8, len(times))))
    dx, dy = (wall - np.column_stack((0.15 * times, -0.05 * times))).T
    raw = np.column_stack((np.cos(angle) * dx + np.sin(angle) * dy,
                           -np.sin(angle) * dx + np.cos(angle) * dy))
    corrected = compensate(raw, times, knots, poses, reference)
    before = np.max(np.abs(raw[:, 0] + 2))
    after = np.max(np.abs(corrected[:, 0] + 2))
    print(f'{speed:+.3f} rad/s: max wall error {1000*before:.1f} -> {1000*after:.2f} mm')
    np.testing.assert_allclose(corrected, -wall, atol=0.001)
    assert after < before
