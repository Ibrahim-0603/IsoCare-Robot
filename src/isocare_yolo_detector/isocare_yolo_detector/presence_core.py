"""ROS-free patient-presence confirmation logic."""

from dataclasses import dataclass
import math
from typing import Callable, Iterable, Optional, Tuple


class DetectorError(Exception):
    """A frame could not be evaluated by the injected detector."""


@dataclass(frozen=True)
class Detection:
    """One detector result used by the core and image annotator."""

    class_name: str
    confidence: float
    box: Optional[Tuple[int, int, int, int]] = None


@dataclass(frozen=True)
class PresenceResult:
    """Result of one patient-presence check."""

    success: bool
    present: bool = False
    confidence: float = 0.0
    reason: str = ''


@dataclass(frozen=True)
class FrameObservation:
    """Detections and any terminal result produced by one frame."""

    detections: Tuple[Detection, ...]
    outcome: Optional[PresenceResult]


class PresenceCore:
    """Confirm a person across consecutive frames and enforce a deadline."""

    def __init__(self, detector: Callable[[object], Iterable[Detection]],
                 min_confidence: float = 0.5, confirm_frames: int = 3,
                 timeout_s: float = 10.0):
        """Create a core with a detector that can be replaced by a test fake."""
        min_confidence = float(min_confidence)
        timeout_s = float(timeout_s)
        confirm_frames = int(confirm_frames)
        if not math.isfinite(min_confidence) or not 0.0 <= min_confidence <= 1.0:
            raise ValueError('min_confidence must be between 0.0 and 1.0')
        if confirm_frames < 1:
            raise ValueError('confirm_frames must be at least 1')
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError('timeout_s must be a positive finite number')
        self.detector = detector
        self.min_confidence = min_confidence
        self.confirm_frames = confirm_frames
        self.timeout_s = timeout_s
        self._started_at: Optional[float] = None
        self._frames_seen = 0
        self._streak = 0
        self._streak_best_confidence = 0.0
        self._result: Optional[PresenceResult] = None

    def start(self, now: float) -> None:
        """Start a fresh check at the supplied monotonic time."""
        self._started_at = float(now)
        self._frames_seen = 0
        self._streak = 0
        self._streak_best_confidence = 0.0
        self._result = None

    def remaining_s(self, now: float) -> float:
        """Return the time left in this check."""
        if self._started_at is None:
            return self.timeout_s
        return max(0.0, self.timeout_s - (float(now) - self._started_at))

    @property
    def streak(self) -> int:
        """Return the current number of consecutive confirming frames."""
        return self._streak

    def poll(self, now: float) -> Optional[PresenceResult]:
        """Return a terminal result when presence is confirmed or time expires."""
        if self._result is not None:
            return self._result
        if self._started_at is None or self.remaining_s(now) > 0.0:
            return None
        if self._frames_seen == 0:
            self._result = PresenceResult(
                False, reason='no camera frames received before timeout')
        else:
            self._result = PresenceResult(
                True, reason='person not detected before timeout')
        return self._result

    def detect_frame(self, frame: object) -> Tuple[Detection, ...]:
        """Run the injected detector for a frame without changing confirmation state."""
        return tuple(self.detector(frame))

    def observe_frame(self, frame: object, now: float) -> FrameObservation:
        """Detect and evaluate a frame at the supplied monotonic time."""
        return self.observe_detections(self.detect_frame(frame), now)

    def observe_detections(self, detections: Iterable[Detection],
                           now: float) -> FrameObservation:
        """Update the confirmation streak from one newly processed frame."""
        items = tuple(detections)
        terminal = self.poll(now)
        if terminal is not None:
            return FrameObservation(items, terminal)
        self._frames_seen += 1
        confidence = max(
            (float(item.confidence) for item in items
             if str(item.class_name) == 'person'
             and float(item.confidence) >= self.min_confidence),
            default=None,
        )
        if confidence is None:
            self._streak = 0
            self._streak_best_confidence = 0.0
        else:
            self._streak += 1
            self._streak_best_confidence = max(self._streak_best_confidence, confidence)
            if self._streak >= self.confirm_frames:
                self._result = PresenceResult(
                    True, True, float(self._streak_best_confidence))
        return FrameObservation(items, self._result)
