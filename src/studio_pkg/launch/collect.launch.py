"""수집 스택: 안전 노드 (watchdog · 조향 한계) + 기록기 + 수집 GUI.

    ros2 launch studio_pkg collect.launch.py              # 시뮬 (먼저 simulation_pkg sim.launch.py)
    ros2 launch studio_pkg collect.launch.py real:=true   # 실제 차량 (Gazebo 화면 없음, 벽시계)
    ros2 launch studio_pkg collect.launch.py course:=offline   # 11-16 실습 과정 (online | offline): 문장 묶음 · 폴더 · 오라클
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from common_pkg.commands import SIM_MAX_SPEED


def generate_launch_description():
    real = LaunchConfiguration("real")
    sim_time = PythonExpression(["'", real, "' != 'true'"])
    common = [{"use_sim_time": sim_time}]
    course = LaunchConfiguration("course")
    studio = ["--course", course]
    return LaunchDescription([
        DeclareLaunchArgument("course", default_value=""),
        DeclareLaunchArgument("real", default_value="false"),
        # 실차: 카메라 → /camera/image_raw, /cmd_vel → 아두이노 시리얼. 빈 값 = config/vehicle.json
        DeclareLaunchArgument("camera", default_value=""),
        DeclareLaunchArgument("port", default_value=""),
        DeclareLaunchArgument("baud", default_value="0"),
        Node(package="camera_perception_pkg", executable="image_publisher_node", output="screen", condition=IfCondition(real),
             parameters=[{"camera": ParameterValue(LaunchConfiguration("camera"), value_type=str)}]),
        Node(package="serial_communication_pkg", executable="serial_sender_node", output="screen", condition=IfCondition(real),
             parameters=[{"port": ParameterValue(LaunchConfiguration("port"), value_type=str),
                          "baud": ParameterValue(LaunchConfiguration("baud"), value_type=int)}]),
        Node(package="vla_pkg", executable="safety_node", output="screen",
             parameters=[*common, {"max_speed": PythonExpression([
                 "0.0 if '", real, "' == 'true' else ", str(SIM_MAX_SPEED)])}]),
        Node(package="data_collection_pkg", executable="episode_recorder", output="screen",
             parameters=[*common, {"course": course, "source": PythonExpression(
                 ["'real' if '", real, "' == 'true' else 'sim'"])}]),
        Node(package="studio_pkg", executable="collect_studio", output="screen", on_exit=Shutdown(),
             arguments=studio, condition=UnlessCondition(real)),
        Node(package="studio_pkg", executable="collect_studio", output="screen", on_exit=Shutdown(),
             arguments=["--no-sim", *studio], condition=IfCondition(real)),
    ])
