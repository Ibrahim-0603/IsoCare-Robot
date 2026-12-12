"""ROS action server for YOLO-based patient-presence checks."""

import math
import os
import threading
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from isocare_interfaces.action import CheckPresence
from isocare_yolo_detector.presence_core import (
    Detection,
    DetectorError,
    PresenceCore,
    PresenceResult,
)
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class ImageProcessingError(Exception):
    """An image could not be prepared for annotated publication."""


class YoloDetector(Node):
    """Serve `/patient/check_presence` and continuously publish annotated images."""

    def __init__(self):
        """Declare settings, load a local model, and start the image worker."""
        super().__init__('yolo_detector')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('model_path', '~/.isocare/yolov8n.pt')
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('check_timeout_s', 10.0)
        self.declare_parameter('annotate_rate_hz', 5.0)
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.model_path = os.path.expanduser(str(self.get_parameter('model_path').value))
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.check_timeout_s = float(self.get_parameter('check_timeout_s').value)
        self.annotate_rate_hz = float(self.get_parameter('annotate_rate_hz').value)
        if not math.isfinite(self.annotate_rate_hz) or self.annotate_rate_hz <= 0.0:
            raise ValueError('annotate_rate_hz must be a positive finite number')

        self.bridge = CvBridge()
        self.condition = threading.Condition()
        self.shutdown_worker = False
        self.active_goal = False
        self.active_core = None
        self.goal_start_version = 0
        self.goal_started_at = 0.0
        self.worker_error = ''
        self.latest_image_msg = None
        self.latest_received_at = 0.0
        self.frame_version = 0
        self.claimed_version = 0
        self.processed_version = 0
        self.worker_version = 0
        self.worker_received_at = 0.0
        self.model = None
        self.model_error = self._load_model()
        PresenceCore(
            detector=self._detect_person,
            min_confidence=self.min_confidence,
            confirm_frames=self.confirm_frames,
            timeout_s=self.check_timeout_s,
        )

        callback_group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self._on_image, qos, callback_group=callback_group)
        self.image_pub = self.create_publisher(Image, '/yolo/image', 1)
        self.action_server = ActionServer(
            self,
            CheckPresence,
            '/patient/check_presence',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=callback_group,
        )
        self.image_worker = threading.Thread(
            target=self._process_images, name='yolo-image-worker', daemon=True)
        self.image_worker.start()
        self.get_logger().info(
            f'yolo_detector ready: /patient/check_presence, image topic {self.image_topic}, '
            f'annotated topic /yolo/image')

    def _load_model(self):
        """Load the configured local weights without allowing an implicit download."""
        if not os.path.isfile(self.model_path):
            message = f'model file not found: {self.model_path}'
            self.get_logger().error(message)
            return message
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.model_path)
        except Exception as error:
            message = f'YOLO model could not be loaded: {error}'
            self.get_logger().error(message)
            return message
        return ''

    def _on_goal(self, goal_request):
        """Accept only one presence-check goal at a time."""
        with self.condition:
            if self.active_goal:
                return GoalResponse.REJECT
            self.active_goal = True
            self.goal_start_version = self.frame_version
            self.goal_started_at = time.monotonic()
            self.worker_error = ''
            return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        """Allow cancellation and wake the executing goal."""
        with self.condition:
            self.condition.notify_all()
        return CancelResponse.ACCEPT

    def _on_image(self, message):
        """Keep only the newest camera message; conversion and inference run elsewhere."""
        with self.condition:
            self.latest_image_msg = message
            self.latest_received_at = time.monotonic()
            self.frame_version += 1
            self.condition.notify_all()

    def _detect_person(self, frame):
        """Run YOLO on the COCO person class and return normalized detections."""
        try:
            results = self.model.predict(source=frame, classes=[0], verbose=False)
            result = results[0]
            detections = []
            for box in result.boxes:
                class_id = int(box.cls[0].item())
                confidence = float(box.conf[0].item())
                coordinates = tuple(int(value) for value in box.xyxy[0].tolist())
                detections.append(Detection(
                    str(result.names[class_id]), confidence, coordinates))
            return tuple(detections)
        except Exception as error:
            raise DetectorError(f'YOLO inference failed: {error}') from error

    @staticmethod
    def _annotate(frame, detections):
        """Draw person boxes and confidence labels on a BGR frame."""
        annotated = frame.copy()
        try:
            for detection in detections:
                if detection.box is None:
                    continue
                x1, y1, x2, y2 = detection.box
                label = f'{detection.class_name} {float(detection.confidence):.2f}'
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(
                    annotated, label, (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
                )
        except cv2.error as error:
            raise ImageProcessingError(f'image annotation failed: {error}') from error
        return annotated

    def _process_images(self):
        """Convert, infer, annotate, and publish at the configured maximum rate."""
        interval = 1.0 / self.annotate_rate_hz
        last_process_at = 0.0
        while True:
            with self.condition:
                while self.frame_version <= self.claimed_version and not self.shutdown_worker:
                    self.condition.wait()
                if self.shutdown_worker:
                    return
                if (
                    self.active_goal
                    and self.active_core is None
                    and self.frame_version > self.goal_start_version
                ):
                    self.condition.wait(timeout=0.05)
                    continue
                wait_s = interval - (time.monotonic() - last_process_at)
                if wait_s > 0.0:
                    self.condition.wait(timeout=wait_s)
                    continue
                version = self.frame_version
                message = self.latest_image_msg
                received_at = self.latest_received_at
                core = self.active_core
                start_version = self.goal_start_version
                self.claimed_version = version
                self.worker_version = version
                self.worker_received_at = received_at
                last_process_at = time.monotonic()

            try:
                if not self.model_error:
                    frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
                    if core is not None and version > start_version:
                        detections = core.detect_frame(frame)
                    else:
                        detections = self._detect_person(frame)
                    annotated = self._annotate(frame, detections)
                    output = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                    output.header = message.header
                    self.image_pub.publish(output)

                    if core is not None and version > start_version:
                        with self.condition:
                            if self.active_core is core and version > self.goal_start_version:
                                core.observe_detections(detections, received_at)
                                self.condition.notify_all()
            except (CvBridgeError, DetectorError, ImageProcessingError) as error:
                self._report_worker_error(core, version, start_version, str(error))
            finally:
                with self.condition:
                    self.processed_version = max(self.processed_version, version)
                    self.condition.notify_all()

    def _report_worker_error(self, core, version, start_version, message):
        """Expose conversion or inference errors to the active action goal."""
        with self.condition:
            if core is not None and self.active_core is core and version > start_version:
                self.worker_error = str(message)
                self.condition.notify_all()
            else:
                self.get_logger().warning(str(message))

    @staticmethod
    def _fill_result(result, outcome):
        """Copy the core outcome into the action's exact wire types."""
        result.success = bool(outcome.success)
        result.present = bool(outcome.present)
        result.confidence = float(outcome.confidence)
        result.reason = str(outcome.reason)
        return result

    @staticmethod
    def _publish_feedback(goal_handle, feedback, status):
        """Publish the current presence-check status."""
        feedback.status = str(status)
        goal_handle.publish_feedback(feedback)

    def _execute(self, goal_handle):
        """Return confirmation, absence, camera/model failure, or cancellation."""
        action_result = CheckPresence.Result()
        feedback = CheckPresence.Feedback()
        core = None
        try:
            if self.model_error:
                outcome = PresenceResult(False, reason=self.model_error)
                goal_handle.succeed()
                return self._fill_result(action_result, outcome)

            with self.condition:
                started_at = self.goal_started_at
                core = PresenceCore(
                    detector=self._detect_person,
                    min_confidence=self.min_confidence,
                    confirm_frames=self.confirm_frames,
                    timeout_s=self.check_timeout_s,
                )
                core.start(started_at)
                self.active_core = core
                self.condition.notify_all()
            last_status = 'waiting for camera image'
            self._publish_feedback(goal_handle, feedback, last_status)

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._fill_result(
                        action_result, PresenceResult(False, reason='canceled'))
                    goal_handle.canceled()
                    return action_result

                now = time.monotonic()
                with self.condition:
                    if self.worker_error:
                        outcome = PresenceResult(False, reason=self.worker_error)
                    else:
                        pending = (
                            (
                                self.worker_version > self.goal_start_version
                                and self.worker_version > self.processed_version
                                and self.worker_received_at <= started_at + self.check_timeout_s
                            )
                            or (
                                self.frame_version > self.processed_version
                                and self.frame_version > self.goal_start_version
                                and self.latest_received_at <= started_at + self.check_timeout_s
                            )
                        )
                        outcome = None if pending else core.poll(now)
                    if outcome is None:
                        if core.streak:
                            status = (
                                f'confirming person {core.streak} of '
                                f'{core.confirm_frames}')
                        else:
                            status = 'scanning for person'
                        if status != last_status:
                            last_status = status
                            self._publish_feedback(goal_handle, feedback, status)
                        self.condition.wait(timeout=min(0.1, core.remaining_s(now) or 0.1))
                        continue

                if goal_handle.is_cancel_requested:
                    self._fill_result(
                        action_result, PresenceResult(False, reason='canceled'))
                    goal_handle.canceled()
                    return action_result
                goal_handle.succeed()
                return self._fill_result(action_result, outcome)

            outcome = PresenceResult(False, reason='ROS is shutting down')
            goal_handle.succeed()
            return self._fill_result(action_result, outcome)
        finally:
            with self.condition:
                if self.active_core is core:
                    self.active_core = None
                self.active_goal = False
                self.condition.notify_all()

    def stop_worker(self):
        """Stop the background image worker before destroying the ROS node."""
        with self.condition:
            self.shutdown_worker = True
            self.condition.notify_all()
        self.image_worker.join(timeout=2.0)


def main(args=None):
    """Run the YOLO patient-presence action server."""
    rclpy.init(args=args)
    node = YoloDetector()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_worker()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
