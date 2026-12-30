"""단기강좌 시뮬레이터: 서버(헤드리스) + ROS 브리지.

3D 화면은 학습 스튜디오(studio_pkg)가 자기 창 안에 띄운다.
스튜디오 없이 Gazebo 창만 보고 싶으면 gui:=true.

토픽 (ROS 쪽)
  /camera/image_raw        sensor_msgs/Image      전방 카메라 640x480, 15 Hz  ← VLA 입력
  /ego_top_camera/image_raw sensor_msgs/Image     차량 위 근접 탑뷰, 10 Hz     (화면용)
  /odom                    nav_msgs/Odometry      출발점 기준 오도메트리
  /ego_pose                geometry_msgs/PoseStamped 월드 좌표 (평가·화면 전용, 모델 입력 금지)
  /cmd_vel                 geometry_msgs/Twist    차량 구동 (안전 노드만 발행)
  /clock                   100 Hz 로 스로틀
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nvidia_env():
    # PRIME 노트북에서 GPU 하나만 쓰게 고정 (sant-vla 에서 겪은 깜빡임 방지).
    egl = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    if not os.path.exists(egl):
        return []
    return [SetEnvironmentVariable(k, v) for k, v in (
        ("__NV_PRIME_RENDER_OFFLOAD", "1"), ("__GLX_VENDOR_LIBRARY_NAME", "nvidia"),
        ("__VK_LAYER_NV_optimus", "NVIDIA_only"), ("__EGL_VENDOR_LIBRARY_FILENAMES", egl))]


def _runtime_world(share):
    # albedo_map 의 model:// URI 는 일부 환경에서 풀리지 않아 절대경로로 바꾼다.
    src = os.path.join(share, "worlds", "track.world")
    tex = os.path.join(share, "models", "race_track", "materials", "textures", "track.png")
    text = open(src, encoding="utf-8").read().replace(
        "model://race_track/materials/textures/track.png", "file://" + tex)
    out = os.path.join(tempfile.gettempdir(), f"course_sim_track_{os.getuid()}.world")
    with open(out, "w", encoding="utf-8") as f:
        f.write(text)
    return out


def _bridge(name, args, remaps=()):
    return Node(package="ros_gz_bridge", executable="parameter_bridge", name=name,
                arguments=list(args), remappings=list(remaps), output="screen")


def generate_launch_description():
    share = get_package_share_directory("simulation_pkg")
    models = os.path.join(share, "models")
    gui_config = os.path.join(share, "gui", "studio_gazebo.config")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false",
                              description="독립 Gazebo 창 (스튜디오를 쓰면 false)"),
        *_nvidia_env(),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               models + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-r -s {_runtime_world(share)}",
                              "gz_version": "8", "on_exit_shutdown": "true"}.items()),
        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration("gui")),
            cmd=["gz", "sim", "-g", "--gui-config", gui_config, "--force-version", "8"],
            output="screen"),
        # /clock 원본은 ~1 kHz → 모든 use_sim_time 노드를 깨운다. 100 Hz 로 줄여서 재발행.
        _bridge("gz_bridge_clock", ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                [("/clock", "/clock_raw")]),
        Node(package="simulation_pkg", executable="clock_throttle_node", output="screen",
             parameters=[{"rate_hz": 100.0}]),
        _bridge("gz_bridge_control", [
            "/model/ego_vehicle/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/model/ego_vehicle/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/model/ego_vehicle/front_steer_cmd@std_msgs/msg/Float64]gz.msgs.Double",
            "/model/ego_vehicle/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
        ], [("/model/ego_vehicle/odometry", "/odom"),
            ("/model/ego_vehicle/cmd_vel", "/cmd_vel"),
            ("/model/ego_vehicle/front_steer_cmd", "/front_steer_cmd"),
            ("/model/ego_vehicle/pose", "/ego_pose")]),
        # 카메라는 무거워서 브리지 프로세스를 따로 둔다.
        _bridge("gz_bridge_camera", ["/camera@sensor_msgs/msg/Image[gz.msgs.Image"],
                [("/camera", "/camera/image_raw")]),
        _bridge("gz_bridge_top_camera", ["/ego_top_camera@sensor_msgs/msg/Image[gz.msgs.Image"],
                [("/ego_top_camera", "/ego_top_camera/image_raw")]),
        # 앞바퀴 조향은 보이기용 (구동은 DiffDrive).
        Node(package="simulation_pkg", executable="ackermann_cmd_adapter_node", output="screen"),
    ])
