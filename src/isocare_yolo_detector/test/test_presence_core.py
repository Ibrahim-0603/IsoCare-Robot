"""Tests for the ROS-free patient-presence core."""

from pathlib import Path
import sys

try:
    from isocare_yolo_detector.presence_core import Detection, PresenceCore
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from isocare_yolo_detector.presence_core import Detection, PresenceCore


def detector_with(outputs):
    """Return a detector fake that provides one detection set per frame."""
    values = iter(outputs)
    return lambda frame: next(values)


def test_person_confirmed_after_consecutive_frames_and_best_confidence_returned():
    """A person is confirmed after the configured count and reports best confidence."""
    core = PresenceCore(
        detector=detector_with([
            [Detection('person', 0.72)],
            [Detection('person', 0.91)],
            [Detection('person', 0.81)],
        ]),
    )
    core.start(1.0)

    assert core.observe_frame(object(), 1.1).outcome is None
    assert core.observe_frame(object(), 1.2).outcome is None
    outcome = core.observe_frame(object(), 1.3).outcome

    assert outcome.success
    assert outcome.present
    assert outcome.confidence == 0.91
    assert outcome.reason == ''


def test_timeout_with_frames_returns_successful_absence():
    """Processed frames without a confirmed person mean a successful negative check."""
    core = PresenceCore(detector=lambda frame: [])
    core.start(10.0)

    assert core.observe_frame(object(), 11.0).outcome is None
    outcome = core.poll(20.0)

    assert outcome.success
    assert not outcome.present
    assert outcome.confidence == 0.0
    assert outcome.reason == 'person not detected before timeout'


def test_missed_frame_resets_consecutive_confirmation():
    """A frame without a qualifying person resets the current streak."""
    core = PresenceCore(
        detector=detector_with([
            [Detection('person', 0.8)],
            [],
            [Detection('person', 0.8)],
            [Detection('person', 0.8)],
        ]),
    )
    core.start(0.0)

    assert core.observe_frame(object(), 1.0).outcome is None
    assert core.observe_frame(object(), 2.0).outcome is None
    assert core.observe_frame(object(), 3.0).outcome is None
    assert core.observe_frame(object(), 4.0).outcome is None


def test_low_confidence_person_is_ignored_and_resets_streak():
    """A below-threshold person does not advance the confirmation count."""
    core = PresenceCore(
        detector=detector_with([
            [Detection('person', 0.8)],
            [Detection('person', 0.49)],
            [Detection('person', 0.8)],
        ]),
        confirm_frames=2,
    )
    core.start(0.0)

    assert core.observe_frame(object(), 1.0).outcome is None
    assert core.observe_frame(object(), 2.0).outcome is None
    assert core.observe_frame(object(), 3.0).outcome is None


def test_non_person_detection_is_ignored():
    """A confident object from another COCO class cannot confirm presence."""
    core = PresenceCore(detector=lambda frame: [Detection('chair', 0.99)])
    core.start(0.0)

    assert core.observe_frame(object(), 1.0).outcome is None


def test_no_frames_is_a_failed_check_at_timeout():
    """No received camera frames makes the check itself unsuccessful."""
    core = PresenceCore(detector=lambda frame: [])
    core.start(5.0)

    assert core.poll(14.9) is None
    outcome = core.poll(15.0)

    assert not outcome.success
    assert not outcome.present
    assert outcome.confidence == 0.0
    assert outcome.reason == 'no camera frames received before timeout'
