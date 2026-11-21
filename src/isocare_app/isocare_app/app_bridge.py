"""app_bridge: the nurse's web page and the visit log, as one ROS 2 node.

    serves       /nurse/approval   isocare_interfaces/Approval  (blocks until the nurse answers)
                 /nurse/alert      isocare_interfaces/Alert     (blocks until a nurse acknowledges)
    calls        /mission/start    isocare_interfaces/StartVisit
    subscribes   /mission/state (latched), /drawer/status (latched), /esp_status (latched)
    web server   http://<host>:<port>/ in a background thread (see web.py)

All the logic is in app_core.py (database, visit log, waiting requests) and web.py (the pages and
the JSON API). This file only moves data between ROS and those two.

Parameters (change them with --ros-args -p name:=value):
    host             address the web server listens on (default 0.0.0.0, every interface)
    port             web server port, an integer (default 8080)
    db_path          SQLite file (default ~/isocare_app.db)
    beds             bed ids the nurse may pick (default ['A', 'B'])
    static_dir       folder with the pages (default: the installed share/isocare_app/static)
    start_timeout_s  seconds to wait for /mission/start to answer (default 5.0)
    poll_s           seconds between WebSocket change checks (default 0.3)
"""

import importlib.util
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
from isocare_app.app_core import AppCore
from isocare_app.web import create_app
from isocare_interfaces.action import Alert, Approval
from isocare_interfaces.msg import DrawerStatus, EspStatus
from isocare_interfaces.srv import StartVisit
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import uvicorn

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

WEB_START_TIMEOUT_S = 5.0       # how long the node waits for the web server to come up

ESP_FLAGS = ('estop', 'watchdog', 'obstacle_slow', 'obstacle_stop', 'imu_fault',
             'vitals_fault', 'range_fault', 'gyro_cal')


class AppBridge(Node):
    """The nurse app: two action servers, one service client, three subscriptions, a web page."""

    def __init__(self):
        """Declare parameters, open the database, create the ROS interfaces, start the web."""
        super().__init__('app_bridge')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('db_path', '')
        self.declare_parameter('beds', ['A', 'B'])
        self.declare_parameter('static_dir', '')
        self.declare_parameter('start_timeout_s', 5.0)
        self.declare_parameter('poll_s', 0.3)

        db_path = str(self.get_parameter('db_path').value) or '~/isocare_app.db'
        self._core = AppCore(os.path.expanduser(db_path), time.time())

        group = ReentrantCallbackGroup()    # goals wait for the nurse, so they must not block
        self._start_client = self.create_client(StartVisit, '/mission/start',
                                                callback_group=group)
        self._web_server = None
        self._web_thread = None
        # The page comes first: a node that cannot serve it (port busy) raises here and never
        # advertises /nurse/approval or /nurse/alert, so the manager alerts at once instead of
        # waiting for an approval nobody can see.
        self._start_web()
        self._action_servers = [
            ActionServer(self, Approval, '/nurse/approval',
                         execute_callback=self._execute_approval,
                         cancel_callback=lambda goal: CancelResponse.ACCEPT,
                         callback_group=group),
            ActionServer(self, Alert, '/nurse/alert',
                         execute_callback=self._execute_alert,
                         cancel_callback=lambda goal: CancelResponse.ACCEPT,
                         callback_group=group),
        ]
        self.create_subscription(String, '/mission/state', self._on_state, LATCHED,
                                 callback_group=group)
        self.create_subscription(DrawerStatus, '/drawer/status', self._on_drawers, LATCHED,
                                 callback_group=group)
        self.create_subscription(EspStatus, '/esp_status', self._on_esp, LATCHED,
                                 callback_group=group)

    # ------------------------------------------------------------------
    # Web server
    # ------------------------------------------------------------------

    def _start_web(self):
        """Run uvicorn in a background thread; raise RuntimeError if it does not come up."""
        if not any(importlib.util.find_spec(name) for name in ('websockets', 'wsproto')):
            self.get_logger().error(
                'no WebSocket library found (websockets or wsproto): the nurse page will NOT '
                'receive live approvals or alerts, only the REST API works. Fix: '
                'sudo apt install python3-websockets (or pip install websockets), then restart.')
        static_dir = str(self.get_parameter('static_dir').value)
        if not static_dir:
            static_dir = os.path.join(get_package_share_directory('isocare_app'), 'static')
        beds = [str(bed) for bed in self.get_parameter('beds').value]
        app = create_app(self._core, self.start_visit, beds, static_dir=static_dir,
                         poll_s=float(self.get_parameter('poll_s').value))
        host = str(self.get_parameter('host').value)
        port = int(self.get_parameter('port').value)
        server = uvicorn.Server(uvicorn.Config(app, host=host, port=port, log_level='warning'))
        thread = threading.Thread(target=server.run, name='web', daemon=True)
        self._web_server = server
        self._web_thread = thread
        thread.start()
        deadline = time.monotonic() + WEB_START_TIMEOUT_S
        while not server.started and thread.is_alive() and time.monotonic() < deadline:
            time.sleep(0.1)
        if not server.started or not thread.is_alive():
            server.should_exit = True
            message = (f'the nurse page could not start on http://{host}:{port}/ (is the port '
                       'already in use? set another one with --ros-args -p port:=8081)')
            self.get_logger().error(message)
            raise RuntimeError(message)
        self.get_logger().info(f'nurse page on http://{host}:{port}/ (beds {beds})')

    def stop_web(self):
        """Ask the web server to stop and wait a moment for it (safe if it never started)."""
        if self._web_server is not None:
            self._web_server.should_exit = True
        if self._web_thread is not None:
            self._web_thread.join(timeout=2.0)

    def start_visit(self, bed_id):
        """Call /mission/start from the web thread. Return (accepted, message)."""
        if not self._start_client.wait_for_service(timeout_sec=0.5):
            return False, 'the robot is not reachable (no /mission/start service)'
        request = StartVisit.Request()
        request.bed_id = str(bed_id)
        done = threading.Event()
        future = self._start_client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(float(self.get_parameter('start_timeout_s').value)):
            return False, 'the robot did not answer in time'
        response = future.result()
        return bool(response.accepted), str(response.message)

    # ------------------------------------------------------------------
    # Robot status
    # ------------------------------------------------------------------

    def _on_state(self, msg):
        """Pass /mission/state to the core (it opens and closes the visit rows)."""
        self._core.set_mission_state(str(msg.data), time.time())

    def _on_drawers(self, msg):
        """Pass /drawer/status to the core (it detects a dispensed drawer)."""
        self._core.set_drawer_status(list(msg.unlocked), list(msg.open), time.time())

    def _on_esp(self, msg):
        """Pass /esp_status to the core for the dashboard."""
        status = {flag: bool(getattr(msg, flag)) for flag in ESP_FLAGS}
        status['battery_mv'] = int(msg.battery_mv)
        self._core.set_esp_status(status)

    # ------------------------------------------------------------------
    # The two action servers
    # ------------------------------------------------------------------

    def _execute_approval(self, goal_handle):
        """Show the request to the nurse; block until she answers or the manager cancels."""
        request = goal_handle.request
        try:
            pending = self._core.request_approval(
                str(request.patient_id), str(request.bed_id), int(request.drawer_id),
                str(request.identity_source), str(request.summary), time.time())
        except Exception as error:  # a broken database must still end in a normal result
            self.get_logger().error(f'approval: could not record the request: {error}')
            goal_handle.succeed()
            result = Approval.Result()
            result.approved = False
            result.reason = f'app error, nothing was dispensed: {error}'
            return result
        self.get_logger().info(f'approval: waiting for the nurse (bed {request.bed_id})')
        feedback = Approval.Feedback()
        feedback.status = 'waiting for the nurse'
        goal_handle.publish_feedback(feedback)
        if not self._wait_for_nurse(goal_handle, pending, self._core.cancel_approval):
            return Approval.Result()
        result = Approval.Result()
        result.approved = bool(pending.result.get('approved', False))
        result.reason = str(pending.result.get('reason', ''))
        goal_handle.succeed()
        self.get_logger().info(f'approval: approved={result.approved} {result.reason}')
        return result

    def _execute_alert(self, goal_handle):
        """Show the alert; block until a nurse acknowledges or the manager cancels."""
        request = goal_handle.request
        try:
            pending = self._core.request_alert(str(request.bed_id), str(request.reason),
                                               time.time())
        except Exception as error:  # a broken database must still end in a normal result
            self.get_logger().error(f'alert: could not record the alert: {error}')
            goal_handle.succeed()
            result = Alert.Result()
            result.acknowledged = False
            return result
        self.get_logger().info(f'alert: bed {request.bed_id}: {request.reason}')
        feedback = Alert.Feedback()
        feedback.status = 'waiting for a nurse'
        goal_handle.publish_feedback(feedback)
        if not self._wait_for_nurse(goal_handle, pending, self._core.cancel_alert):
            return Alert.Result()
        result = Alert.Result()
        result.acknowledged = bool(pending.result.get('acknowledged', False))
        goal_handle.succeed()
        return result

    def _wait_for_nurse(self, goal_handle, pending, cancel):
        """Wait on a Pending. Return True when answered, False after a cancel or a shutdown."""
        while True:
            if pending.wait(0.1):
                return True
            if goal_handle.is_cancel_requested:
                cancel(pending, time.time())
                goal_handle.canceled()
                self.get_logger().info(f'{pending.kind}: cancelled')
                return False
            if not rclpy.ok():
                cancel(pending, time.time())
                goal_handle.abort()
                return False


def main(args=None):
    """Run the nurse app until Ctrl-C."""
    rclpy.init(args=args)
    node = AppBridge()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_web()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
