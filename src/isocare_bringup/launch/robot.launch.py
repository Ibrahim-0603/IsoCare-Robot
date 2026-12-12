"""Launch the IsoCare robot nodes. Nodes are added here as they are built."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _is_true(arg):
    """Return PythonExpression parts that are true when a launch argument is 'true' or '1'.

    One test for every condition below, so use_stubs and use_app can never be read differently.
    """
    return ["('", arg, "'.lower() in ('true', '1'))"]


def generate_launch_description():
    """Return the launch description: serial, odometry, planner, navigator, mission (+ stubs)."""
    serial_port = LaunchConfiguration('serial_port')
    use_stubs = LaunchConfiguration('use_stubs')
    marker_file = LaunchConfiguration('marker_file')
    use_app = LaunchConfiguration('use_app')
    identify_mode = LaunchConfiguration('identify_mode')
    return LaunchDescription([
        DeclareLaunchArgument(
            'identify_mode', default_value='nurse',
            description='Patient identity source: qr, nurse, or skip'),
        DeclareLaunchArgument(
            'serial_port', default_value='/tmp/esp_pi',
            description='Serial port of the ESP32 (the fake ESP32 uses /tmp/esp_pi via socat)'),
        DeclareLaunchArgument(
            'use_stubs', default_value='false',
            description='Also start demo_stubs: throw-away navigator, patient_id, '
                        'decision_engine and app_bridge so a whole visit can run '
                        '(accepted values: true or 1)'),
        Node(
            package='isocare_serial',
            executable='serial_bridge',
            name='serial_bridge',
            output='screen',
            parameters=[{'port': serial_port}],
        ),
        DeclareLaunchArgument(
            'use_app', default_value='false',
            description='Also start app_bridge: the nurse web page, approvals, alerts and the '
                        'visit log (accepted values: true or 1). With use_stubs:=true, '
                        'demo_stubs then skips its approval and alert stubs automatically'),
        DeclareLaunchArgument(
            'marker_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('isocare_bringup'), 'config', 'markers.yaml']),
            description='Marker table (positions and connections); placeholders until measured'),
        Node(
            package='isocare_navigation',
            executable='odometry',
            name='odometry',
            output='screen',
            # Placeholders until the chassis exists; floats must be written as floats.
            parameters=[{'ticks_per_mm': 2.0, 'wheelbase_mm': 150.0}],
        ),
        Node(
            package='isocare_navigation',
            executable='route_planner',
            name='route_planner',
            output='screen',
            parameters=[{'marker_file': marker_file}],
        ),
        Node(
            package='isocare_navigation',
            executable='navigator',
            name='navigator',
            output='screen',
            # Placeholders until the real chassis exists; floats must be written as floats.
            parameters=[{'dock_standoff_m': 0.4, 'bed_standoff_m': 0.5, 'steer_gain': 1.5}],
        ),
        Node(
            package='isocare_mission',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[{
                'identify_mode': identify_mode,
                'bed_patients': ['A=P001', 'B=P002'],   # bed id = assigned patient id
                'drawer_hold_s': 20,
            }],
        ),
        Node(
            package='isocare_patient_id',
            executable='patient_id',
            name='patient_id',
            output='screen',
            condition=UnlessCondition(use_stubs),
        ),
        Node(
            package='isocare_mission',
            executable='demo_stubs',
            name='demo_stubs',
            output='screen',
            condition=IfCondition(PythonExpression(
                _is_true(use_stubs) + [' and not '] + _is_true(use_app))),
        ),
        # With the nurse app running, the stubs must never answer approvals or alerts: the stub
        # approves by default, so a drawer could unlock without the nurse.
        Node(
            package='isocare_mission',
            executable='demo_stubs',
            name='demo_stubs',
            output='screen',
            condition=IfCondition(PythonExpression(
                _is_true(use_stubs) + [' and '] + _is_true(use_app))),
            parameters=[{'skip': ['approval', 'alert']}],
        ),
        Node(
            package='isocare_decision',
            executable='decision_engine',
            name='decision_engine',
            output='screen',
            condition=UnlessCondition(use_stubs),
        ),
        Node(
            package='isocare_app',
            executable='app_bridge',
            name='app_bridge',
            output='screen',
            condition=IfCondition(PythonExpression(_is_true(use_app))),
            # Bed ids must match the marker names in config/markers.yaml.
            parameters=[{'port': 8080, 'beds': ['A', 'B']}],
        ),
    ])
