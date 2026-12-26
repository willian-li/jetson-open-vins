import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    camera = Node(
        package="realsense2_camera", executable="realsense2_camera_node",
        name="camera", namespace="camera", output="screen", parameters=[{
            "serial_no": "_LOCAL_SDK_SERIAL",
            "enable_infra1": True, "enable_infra2": True,
            "enable_color": False, "enable_depth": False,
            "depth_module.emitter_enabled": 0, "depth_module.profile": "640x360x30",
            "enable_gyro": True, "enable_accel": True,
            "gyro_fps": 200, "accel_fps": 200, "unite_imu_method": 2,
            "infra1_qos": "DEFAULT", "infra2_qos": "DEFAULT",
        }])
    actions = [camera]
    if os.environ.get("OV_MODE") == "vio":
        actions.append(Node(
            package="ov_msckf", executable="run_subscribe_msckf", namespace="openvins",
            parameters=[{"config_path": "/ov/config/estimator_config.yaml",
                         "publish_global_to_imu_tf": False, "publish_calibration_tf": False}],
            output="screen"))
    return LaunchDescription(actions)
