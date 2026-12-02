import os
import platform
import shutil
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

_VALID_OUTPUT_ADAPTERS = ("ros_joint", "visualizer")


def _parse_bool(val: str) -> bool:
    norm = val.strip().lower()
    if norm in ("true", "1", "yes", "on"):
        return True
    if norm in ("false", "0", "no", "off"):
        return False
    raise ValueError(
        f"Unsupported boolean value: '{val}' (expected true/false/1/0/yes/no/on/off)"
    )


def _parse_profile_fps(profile: str) -> int:
    parts = profile.strip().lower().split("x")
    if len(parts) == 3 and parts[2].isdigit():
        return int(parts[2])
    return 0


def _resolve_frame_stride(raw: str, enable_camera: bool, infra_profile: str) -> int:
    norm = raw.strip().lower()
    if norm == "auto":
        return 2 if (enable_camera and _parse_profile_fps(infra_profile) >= 60) else 1
    stride = int(norm)
    if stride < 1:
        raise ValueError(f"frame_stride must be >= 1 or 'auto' (got '{raw}')")
    return stride


def _resolve_container_affinity(raw: str) -> str:
    norm = raw.strip().lower()
    if not norm or norm == "none":
        return ""
    if norm == "auto":
        if platform.machine() == "aarch64" and (os.cpu_count() or 0) >= 8:
            return "0-3"
        return ""
    return raw.strip()


def _parse_cpu_list(spec: str) -> list[int]:
    cpus: list[int] = []
    for tok in spec.split(","):
        part = tok.strip()
        if not part:
            continue
        if "-" in part:
            lo_s, hi_s = part.split("-", 1)
            lo, hi = int(lo_s.strip()), int(hi_s.strip())
            if lo < 0 or hi < lo:
                raise ValueError(f"Invalid CPU range '{part}' in '{spec}'")
            cpus.extend(range(lo, hi + 1))
        else:
            c = int(part)
            if c < 0:
                raise ValueError(f"Invalid CPU index '{part}' in '{spec}'")
            cpus.append(c)
    return list(dict.fromkeys(cpus))


def _resolve_overlay_affinity(raw: str, container_affinity: str) -> list[int]:
    norm = raw.strip().lower()
    if not norm or norm == "none":
        return []
    if norm == "auto":
        if container_affinity == "0-3" and (os.cpu_count() or 0) >= 8:
            return [4, 5, 6, 7]
        return []
    return _parse_cpu_list(raw)


def _parse_output_adapters(raw: str, udp_target: str) -> list[str]:
    stripped = raw.strip().lower()
    if not stripped or stripped == "none":
        if udp_target:
            raise ValueError(
                "output_adapters is 'none' but 'udp_target' is non-empty; "
                "either omit 'udp_target' or include 'visualizer' in output_adapters"
            )
        return []
    tokens = [tok.strip() for tok in stripped.split(",") if tok.strip()]
    unknown = [tok for tok in tokens if tok not in _VALID_OUTPUT_ADAPTERS]
    if unknown:
        raise ValueError(
            f"Unsupported output_adapters token(s): {unknown} "
            f"(expected comma-separated subset of {list(_VALID_OUTPUT_ADAPTERS)} or 'none')"
        )
    selected = list(dict.fromkeys(tokens))
    if udp_target and "visualizer" not in selected:
        selected.append("visualizer")
    if "visualizer" in selected and not udp_target:
        raise ValueError(
            "output_adapters includes 'visualizer' but 'udp_target' is empty "
            "(expected '<host_or_ip>:<port>')"
        )
    return selected


def _build_output_nodes(
    selected_adapters: list[str],
    ros_output_type: str,
    udp_target: str,
) -> list[ComposableNode]:
    nodes: list[ComposableNode] = []
    for adapter in selected_adapters:
        if adapter == "ros_joint":
            nodes.append(
                ComposableNode(
                    package="teleop_output_adapter",
                    plugin="teleop_output_adapter::RosJointOutputNode",
                    name="ros_joint_output_node",
                    parameters=[{
                        "target_topic": "hand_joint_targets",
                        "output_topic": "joint_targets",
                        "ros_output_type": ros_output_type,
                    }],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )
        elif adapter == "visualizer":
            nodes.append(
                ComposableNode(
                    package="teleop_output_adapter",
                    plugin="teleop_output_adapter::VisualizerOutputNode",
                    name="visualizer_output_node",
                    parameters=[{
                        "target_topic": "hand_joint_targets",
                        "udp_target": udp_target,
                    }],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )
    return nodes


def _launch_setup(context, *args, **kwargs):
    use_npu = _parse_bool(LaunchConfiguration("use_npu").perform(context))
    preprocess_backend = LaunchConfiguration("preprocess_backend").perform(context).strip()
    precision = LaunchConfiguration("precision").perform(context).strip()
    enable_camera = _parse_bool(LaunchConfiguration("enable_camera").perform(context))
    use_color_detector = _parse_bool(LaunchConfiguration("use_color_detector").perform(context))
    input_transport = LaunchConfiguration("input_transport").perform(context).strip().lower()
    color_profile = LaunchConfiguration("color_profile").perform(context).strip()
    infra_profile = LaunchConfiguration("infra_profile").perform(context).strip()
    rs2_backend = LaunchConfiguration("rs2_backend").perform(context).strip().lower()
    ir_emitter_enabled = int(LaunchConfiguration("ir_emitter_enabled").perform(context).strip())
    ir_auto_exposure = _parse_bool(LaunchConfiguration("ir_auto_exposure").perform(context))
    ir_exposure = int(LaunchConfiguration("ir_exposure").perform(context).strip())
    ir_gain = int(LaunchConfiguration("ir_gain").perform(context).strip())
    frame_stride = _resolve_frame_stride(
        LaunchConfiguration("frame_stride").perform(context), enable_camera, infra_profile
    )
    enable_latency_stats = _parse_bool(LaunchConfiguration("enable_latency_stats").perform(context))
    container_cpu_affinity = _resolve_container_affinity(
        LaunchConfiguration("container_cpu_affinity").perform(context)
    )
    overlay_cpu_affinity = _resolve_overlay_affinity(
        LaunchConfiguration("overlay_cpu_affinity").perform(context), container_cpu_affinity
    )
    workspace_dir = LaunchConfiguration("workspace_dir").perform(context).strip()
    retargeting_params_file = LaunchConfiguration("retargeting_params_file").perform(context).strip()
    if not retargeting_params_file:
        retargeting_params_file = os.path.join(
            get_package_share_directory("teleop_action"), "config", "teleop_action.yaml"
        )
    retargeting_adapter = LaunchConfiguration("retargeting_adapter").perform(context).strip()
    hand_config = LaunchConfiguration("hand_config").perform(context).strip()
    output_adapters_raw = LaunchConfiguration("output_adapters").perform(context)
    ros_output_type = LaunchConfiguration("ros_output_type").perform(context).strip()
    udp_target = LaunchConfiguration("udp_target").perform(context).strip()
    selected_adapters = _parse_output_adapters(output_adapters_raw, udp_target)

    if input_transport == "auto":
        input_transport = "qirp" if enable_camera else "standard"
    elif input_transport not in ("qirp", "standard"):
        raise ValueError(
            f"Unsupported input_transport: '{input_transport}' (expected 'auto', 'qirp', or 'standard')"
        )

    model_dir = os.path.join(workspace_dir, "models", "rtmpose_hand")

    staged_ort_qnn = os.path.join(get_package_prefix("teleop_detection"), "lib", "ort_qnn")
    actions = []
    ld_prepend: list[str] = []
    if enable_camera:
        if rs2_backend == "auto":
            use_rsusb = color_profile.startswith("1280x") or infra_profile.startswith("1280x")
        elif rs2_backend == "rsusb":
            use_rsusb = True
        elif rs2_backend == "v4l2":
            use_rsusb = False
        else:
            raise ValueError(
                f"Unsupported rs2_backend: '{rs2_backend}' (expected 'auto', 'v4l2', or 'rsusb')"
            )
        if use_rsusb:
            rsusb_lib = os.path.join(workspace_dir, "colcon_ws", "install", "librealsense2", "lib")
            if os.path.isdir(rsusb_lib):
                ld_prepend.append(rsusb_lib)
            else:
                print(
                    f"[teleop_live.launch] WARNING: rsusb backend requested but '{rsusb_lib}' not found",
                    flush=True,
                )
        else:
            apt_lrs_lib = "/opt/ros/jazzy/lib/aarch64-linux-gnu"
            if os.path.isdir(apt_lrs_lib):
                ld_prepend.append(apt_lrs_lib)
    if use_npu:
        if os.path.isdir(staged_ort_qnn):
            ld_prepend.append(staged_ort_qnn)
        else:
            print(
                f"[teleop_live.launch] WARNING: use_npu=true but staged ORT/QNN dir '{staged_ort_qnn}' not found",
                flush=True,
            )
    if ld_prepend:
        cur_ld = os.environ.get("LD_LIBRARY_PATH", "")
        parts = ld_prepend + ([cur_ld] if cur_ld else [])
        actions.append(SetEnvironmentVariable("LD_LIBRARY_PATH", ":".join(parts)))

    composable_nodes = []
    if enable_camera:
        # Unused Depth Z16 stream stays disabled (realsense_qcom_bolt >= a9593a6 publishes
        # the full realsense-ros static TF tree regardless of enable_depth).
        bolt_params = {
            "enable_color": use_color_detector,
            "enable_depth": False,
            "enable_infra1": True,
            "enable_infra2": True,
            "align_depth.enable": False,
            "pointcloud.enable": False,
            "rgb_camera.color_profile": color_profile,
            "depth_module.infra_profile": infra_profile,
            "use_qirp_transport": input_transport == "qirp",
            "depth_module.emitter_enabled": ir_emitter_enabled,
            "depth_module.enable_auto_exposure": ir_auto_exposure,
        }
        if not ir_auto_exposure:
            if ir_exposure > 0:
                bolt_params["depth_module.exposure"] = ir_exposure
            if ir_gain > 0:
                bolt_params["depth_module.gain"] = ir_gain

        composable_nodes.append(
            ComposableNode(
                package="realsense_qcom_bolt",
                plugin="realsense_qcom_bolt::BoltNode",
                name="camera",
                namespace="camera",
                parameters=[bolt_params],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        )

    retargeting_overrides = {
        "pose_topic": "hand_pose_3d",
        "target_topic": "hand_joint_targets",
    }
    if retargeting_adapter:
        retargeting_overrides["retargeting_adapter"] = retargeting_adapter
    if hand_config:
        retargeting_overrides["hand_config"] = hand_config

    composable_nodes.extend([
        ComposableNode(
            package="teleop_detection",
            plugin="teleop_detection::HandPoseNode",
            name="hand_pose_node",
            parameters=[{
                "use_npu": use_npu,
                "preprocess_backend": preprocess_backend,
                "precision": precision,
                "model_dir": model_dir,
                "input_transport": input_transport,
                "use_color_detector": use_color_detector,
                "frame_stride": frame_stride,
                "enable_latency_stats": enable_latency_stats,
                "debug_overlay_cpu_affinity": overlay_cpu_affinity,
                "color_topic": "/camera/camera/color/image_raw",
                "color_info_topic": "/camera/camera/color/camera_info",
                "left_topic": "/camera/camera/infra1/image_rect_raw",
                "right_topic": "/camera/camera/infra2/image_rect_raw",
                "left_info_topic": "/camera/camera/infra1/camera_info",
                "right_info_topic": "/camera/camera/infra2/camera_info",
            }],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
        ComposableNode(
            package="teleop_action",
            plugin="teleop_action::HandRetargetingNode",
            name="hand_retargeting_node",
            parameters=[retargeting_params_file, retargeting_overrides],
            extra_arguments=[{"use_intra_process_comms": True}],
        ),
    ])
    composable_nodes.extend(_build_output_nodes(selected_adapters, ros_output_type, udp_target))

    container_kwargs = {
        "name": "teleop_container",
        "namespace": "",
        "package": "rclcpp_components",
        "executable": "component_container_mt",
        "output": "screen",
        "composable_node_descriptions": composable_nodes,
    }
    if container_cpu_affinity:
        if shutil.which("taskset"):
            container_kwargs["prefix"] = f"taskset -c {container_cpu_affinity}"
        else:
            print(
                f"[teleop_live.launch] WARNING: container_cpu_affinity='{container_cpu_affinity}' requested but 'taskset' not found",
                flush=True,
            )
    container = ComposableNodeContainer(**container_kwargs)
    actions.append(container)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_npu", default_value="true"),
        DeclareLaunchArgument("preprocess_backend", default_value="vulkan"),
        DeclareLaunchArgument("precision", default_value="w8a16"),
        DeclareLaunchArgument("enable_camera", default_value="false"),
        DeclareLaunchArgument("use_color_detector", default_value="true"),
        DeclareLaunchArgument("input_transport", default_value="auto"),
        DeclareLaunchArgument("color_profile", default_value="848x480x60"),
        DeclareLaunchArgument("infra_profile", default_value="848x480x60"),
        DeclareLaunchArgument("rs2_backend", default_value="auto"),
        DeclareLaunchArgument("ir_emitter_enabled", default_value="0"),
        DeclareLaunchArgument("ir_auto_exposure", default_value="false"),
        DeclareLaunchArgument("ir_exposure", default_value="8000"),
        DeclareLaunchArgument("ir_gain", default_value="32"),
        DeclareLaunchArgument("frame_stride", default_value="auto"),
        DeclareLaunchArgument("enable_latency_stats", default_value="true"),
        DeclareLaunchArgument("container_cpu_affinity", default_value="auto"),
        DeclareLaunchArgument("overlay_cpu_affinity", default_value="auto"),
        DeclareLaunchArgument(
            "workspace_dir", default_value="/home/arduino/workspace/ventunoq-fast-teleop"
        ),
        DeclareLaunchArgument("retargeting_params_file", default_value=""),
        DeclareLaunchArgument("retargeting_adapter", default_value=""),
        DeclareLaunchArgument("hand_config", default_value=""),
        DeclareLaunchArgument("output_adapters", default_value="ros_joint"),
        DeclareLaunchArgument("ros_output_type", default_value="joint_state"),
        DeclareLaunchArgument("udp_target", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
