from datetime import datetime
import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_bool(val: str) -> bool:
    return val.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context, *args, **kwargs):
    profile = LaunchConfiguration("profile").perform(context).strip()
    rs_profile = profile.replace("@", "x")
    out = LaunchConfiguration("out").perform(context).strip()
    record = _parse_bool(LaunchConfiguration("record").perform(context))
    ir_exposure = int(LaunchConfiguration("ir_exposure").perform(context).strip())
    ir_gain = int(LaunchConfiguration("ir_gain").perform(context).strip())
    ir_auto_raw = LaunchConfiguration("ir_auto_exposure").perform(context).strip()
    if ir_auto_raw:
        ir_auto_exposure = _parse_bool(ir_auto_raw)
    else:
        ir_auto_exposure = ir_exposure <= 0

    if not out:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_prof = profile.replace("@", "_")
        out = os.path.join("dataset", "rosbags", f"d455_{safe_prof}_{ts}")

    parent_dir = os.path.dirname(out)
    if parent_dir:
        os.makedirs(parent_dir, exist_ok=True)

    ir_json_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "d455_ir_grayscale.json"
    )

    camera_params = {
        "camera_name": "camera",
        "enable_color": True,
        "enable_infra1": True,
        "enable_infra2": True,
        "enable_depth": False,
        "enable_gyro": False,
        "enable_accel": False,
        "enable_sync": True,
        "rgb_camera.color_profile": rs_profile,
        "rgb_camera.auto_exposure_priority": False,
        "depth_module.infra_profile": rs_profile,
        "depth_module.emitter_enabled": 0,
        "depth_module.enable_auto_exposure": ir_auto_exposure,
        "publish_tf": True,
    }
    if ir_auto_exposure:
        camera_params["json_file_path"] = ir_json_path
    else:
        if ir_exposure > 0:
            camera_params["depth_module.exposure"] = ir_exposure
        if ir_gain > 0:
            camera_params["depth_module.gain"] = ir_gain

    actions = [
        Node(
            package="realsense2_camera",
            executable="realsense2_camera_node",
            name="camera",
            namespace="camera",
            parameters=[camera_params],
            output="screen",
        ),
        Node(
            package="rqt_image_view",
            executable="rqt_image_view",
            name="record_image_viewer",
            arguments=["/camera/camera/color/image_raw"],
            output="screen",
        ),
    ]

    if record:
        topics = [
            "/camera/camera/color/image_raw",
            "/camera/camera/color/camera_info",
            "/camera/camera/infra1/image_rect_raw",
            "/camera/camera/infra1/camera_info",
            "/camera/camera/infra2/image_rect_raw",
            "/camera/camera/infra2/camera_info",
            "/tf_static",
        ]
        rec_cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", out, "--topics"] + topics
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    LogInfo(msg=f"[record_bag] Recording bag -> {out} (profile={profile})"),
                    ExecuteProcess(
                        cmd=rec_cmd,
                        output="screen",
                        sigterm_timeout="10",
                        sigkill_timeout="5",
                    ),
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "profile",
            default_value="848x480@30",
            description="Color/IR stream profile WxH@FPS (e.g. 640x480@30, 848x480@30, 1280x720@30).",
        ),
        DeclareLaunchArgument(
            "out",
            default_value="",
            description="Output bag path (default: dataset/rosbags/d455_<profile>_<timestamp>).",
        ),
        DeclareLaunchArgument(
            "record",
            default_value="true",
            description="Enable ros2 bag record (set false for camera preview only).",
        ),
        DeclareLaunchArgument(
            "ir_auto_exposure",
            default_value="",
            description="Set true/false for IR auto-exposure (default: false if ir_exposure > 0 else true).",
        ),
        DeclareLaunchArgument(
            "ir_exposure",
            default_value="0",
            description="Manual IR exposure in microseconds (0 = leave default/auto).",
        ),
        DeclareLaunchArgument(
            "ir_gain",
            default_value="0",
            description="Manual IR gain (0 = leave default/auto).",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
