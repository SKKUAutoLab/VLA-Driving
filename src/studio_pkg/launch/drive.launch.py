"""테스트 스택: 안전 노드 (watchdog · 조향 한계) + SmolVLA 로컬 추론 (GPU, 없으면 CPU) + 테스트 GUI.

    ros2 launch studio_pkg drive.launch.py checkpoint:=data/models/<모델>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from common_pkg.commands import SIM_MAX_SPEED


def generate_launch_description():
    real = LaunchConfiguration("real")
    sim_time = PythonExpression(["'", real, "' != 'true'"])
    common = [{"use_sim_time": sim_time}]
    studio_args = ["--sentences", LaunchConfiguration("sentences")]
    return LaunchDescription([
        DeclareLaunchArgument("real", default_value="false"),
        # 실차: 카메라 → /camera/image_raw, /cmd_vel → 아두이노 시리얼. 빈 값 = config/vehicle.json
        DeclareLaunchArgument("camera", default_value=""),
        DeclareLaunchArgument("port", default_value=""),
        DeclareLaunchArgument("baud", default_value="0"),
        DeclareLaunchArgument("policy_speed_scale", default_value="1.0"),
        DeclareLaunchArgument("policy_steer_trim_deg", default_value="0.0"),
        Node(package="camera_perception_pkg", executable="image_publisher_node", output="screen", condition=IfCondition(real),
             parameters=[{"camera": ParameterValue(LaunchConfiguration("camera"), value_type=str)}]),
        Node(package="serial_communication_pkg", executable="serial_sender_node", output="screen", condition=IfCondition(real),
             parameters=[{"port": ParameterValue(LaunchConfiguration("port"), value_type=str),
                          "baud": ParameterValue(LaunchConfiguration("baud"), value_type=int),
                          "policy_speed_scale": ParameterValue(
                              LaunchConfiguration("policy_speed_scale"), value_type=float),
                          "policy_steer_trim_deg": ParameterValue(
                              LaunchConfiguration("policy_steer_trim_deg"), value_type=float)}]),
        # 실차 VLA 주행 자동 기록 → data/drive_logs (끄기: drive_log:=false). 듣기만 하며, 죽어도 주행은 계속한다.
        # ExecuteProcess: 새 실행 파일을 등록하지 않으므로 이미 설치한 노트북에서 colcon build 를 다시 안 해도 된다.
        DeclareLaunchArgument("drive_log", default_value="true"),
        ExecuteProcess(
            cmd=["python3", "-m", "data_collection_pkg.drive_log_node", "--ros-args",
                 "-p", ["checkpoint:='", LaunchConfiguration("checkpoint"), "'"],
                 "-p", ["policy_speed_scale:=", LaunchConfiguration("policy_speed_scale")],
                 "-p", ["policy_steer_trim_deg:=", LaunchConfiguration("policy_steer_trim_deg")]],
            output="screen",
            condition=IfCondition(PythonExpression([
                "'", real, "' == 'true' and '", LaunchConfiguration("drive_log"), "' == 'true'"]))),
        DeclareLaunchArgument("action_format", default_value="vw"),
        DeclareLaunchArgument("se2_alat", default_value="0.6"),
        DeclareLaunchArgument("se2_curve_drop", default_value="0.0"),
        DeclareLaunchArgument("se2_path_left_offset_m", default_value="0.0"),
        DeclareLaunchArgument("checkpoint", default_value=EnvironmentVariable("COURSE_MODEL", default_value="")),
        DeclareLaunchArgument("probe", default_value=""),
        DeclareLaunchArgument("sentences", default_value="Drive in lane 1 at normal speed.|Drive in lane 2 at normal speed."),
        Node(package="vla_pkg", executable="safety_node", output="screen",
             parameters=[*common, {"max_speed": PythonExpression([
                 "0.0 if '", real, "' == 'true' else ", str(SIM_MAX_SPEED)])}]),
        # 10-19: 테스트 GUI 는 지연 보정을 켠다 (10-18 진단: 정책 지연 1 스텝만 건너뛰어도 늘 벗어나던 굽이를 0/3 → 3/3 통과)
        DeclareLaunchArgument("skip_latency", default_value="true"),
        DeclareLaunchArgument("smooth_sim_steering", default_value="false"),
        Node(package="vla_pkg", executable="smolvla_node", output="screen", on_exit=Shutdown(),
             parameters=[*common, {"no_odom": PythonExpression(["'", real, "' == 'true'"]),
                                   "checkpoint": ParameterValue(LaunchConfiguration("checkpoint"), value_type=str),
                                   "probe": ParameterValue(LaunchConfiguration("probe"), value_type=str),
                                   "action_format": LaunchConfiguration("action_format"),
                                   "se2_alat": ParameterValue(LaunchConfiguration("se2_alat"), value_type=float),
                                   "se2_curve_drop": ParameterValue(LaunchConfiguration("se2_curve_drop"), value_type=float),
                                   "se2_path_left_offset_m": ParameterValue(
                                       LaunchConfiguration("se2_path_left_offset_m"), value_type=float),
                                   "smooth_sim_steering": PythonExpression([
                                       "'", real, "' != 'true' and '",
                                       LaunchConfiguration("smooth_sim_steering"), "' == 'true'"]),
                                   "skip_latency": PythonExpression(["'", LaunchConfiguration("skip_latency"), "' == 'true'"])}]),
        Node(package="studio_pkg", executable="drive_studio", output="screen", arguments=studio_args,
             additional_env={"COURSE_MODEL": LaunchConfiguration("checkpoint")},
             on_exit=Shutdown(), condition=UnlessCondition(real)),   # 창을 닫으면 launch 전체 종료 (10-16)
        Node(package="studio_pkg", executable="drive_studio", output="screen", arguments=["--no-sim", *studio_args],
             additional_env={"COURSE_MODEL": LaunchConfiguration("checkpoint")},
             on_exit=Shutdown(), condition=IfCondition(real)),
    ])
