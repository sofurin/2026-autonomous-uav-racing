import numpy as np

from racing_perception.gate_tracker import (
    GateCenterTracker,
    GateTargetLock,
    TargetLockConfig,
    TrackerConfig,
)


def test_tracker_confirms_and_smooths_consistent_observations() -> None:
    tracker = GateCenterTracker(
        TrackerConfig(smoothing_alpha=0.5, min_confirmations=3)
    )

    first = tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.0)
    second = tracker.update(np.array([0.2, 0.0, 2.0]), stamp_s=0.2)
    third = tracker.update(np.array([0.2, 0.0, 2.0]), stamp_s=0.4)

    assert not first.confirmed
    assert not second.confirmed
    assert third.confirmed
    np.testing.assert_allclose(third.center, np.array([0.15, 0.0, 2.0]))


def test_tracker_resets_confirmation_on_large_center_jump() -> None:
    tracker = GateCenterTracker(
        TrackerConfig(max_center_jump_m=0.3, min_confirmations=2)
    )
    tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.0)
    confirmed = tracker.update(np.array([0.1, 0.0, 2.0]), stamp_s=0.2)

    jumped = tracker.update(np.array([0.8, 0.0, 2.0]), stamp_s=0.4)

    assert confirmed.confirmed
    assert not jumped.confirmed
    assert jumped.confirmations == 1
    np.testing.assert_allclose(jumped.center, np.array([0.8, 0.0, 2.0]))


def test_tracker_preserves_track_across_short_miss() -> None:
    tracker = GateCenterTracker(TrackerConfig(min_confirmations=2, timeout_s=0.7))
    tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.0)
    tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.2)

    tracker.miss(stamp_s=0.4)
    resumed = tracker.update(np.array([0.05, 0.0, 2.0]), stamp_s=0.6)

    assert resumed.confirmed
    assert resumed.confirmations == 3


def test_tracker_restarts_after_timeout() -> None:
    tracker = GateCenterTracker(TrackerConfig(min_confirmations=2, timeout_s=0.5))
    tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.0)
    tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=0.2)

    tracker.miss(stamp_s=0.8)
    restarted = tracker.update(np.array([0.0, 0.0, 2.0]), stamp_s=1.0)

    assert not restarted.confirmed
    assert restarted.confirmations == 1


def test_tracker_explicit_reset_releases_completed_target_immediately(
) -> None:
    tracker = GateCenterTracker(
        TrackerConfig(min_confirmations=2, timeout_s=5.0)
    )
    tracker.update(np.array([0.0, 0.0, 0.4]), stamp_s=0.0)
    assert tracker.update(
        np.array([0.0, 0.0, 0.4]), stamp_s=0.2
    ).confirmed

    tracker.reset()
    next_target = tracker.update(np.array([0.0, 0.0, 1.4]), stamp_s=0.3)

    assert not next_target.confirmed
    assert next_target.confirmations == 1


def test_confirmed_square_lock_ignores_higher_ranked_lateral_distractor() -> None:
    target_lock = GateTargetLock(
        TargetLockConfig(
            max_horizontal_jump_m=0.35,
            max_vertical_jump_m=0.75,
            max_depth_jump_m=0.35,
        )
    )
    target_lock.observe(np.array([0.02, -0.57, 1.98]), confirmed=True)

    selected = target_lock.select_index(
        [
            np.array([0.79, -0.20, 2.10]),
            np.array([0.01, -0.07, 2.09]),
        ]
    )

    assert selected == 1


def test_confirmed_square_lock_waits_instead_of_switching_targets() -> None:
    target_lock = GateTargetLock(TargetLockConfig(max_horizontal_jump_m=0.35))
    target_lock.observe(np.array([0.02, -0.57, 1.98]), confirmed=True)

    assert target_lock.locked
    assert target_lock.select_index([np.array([-0.45, -0.08, 2.06])]) is None
    assert target_lock.select_index([np.array([0.08, -0.22, 1.98])]) == 0


def test_target_lock_can_release_completed_gate_before_next_acquisition() -> None:
    target_lock = GateTargetLock(TargetLockConfig(max_depth_jump_m=0.35))
    target_lock.observe(np.array([0.0, 0.0, 0.4]), confirmed=True)
    assert target_lock.select_index([np.array([0.0, 0.0, 1.4])]) is None

    target_lock.reset()

    assert not target_lock.locked
    assert target_lock.select_index([np.array([0.0, 0.0, 1.4])]) == 0
