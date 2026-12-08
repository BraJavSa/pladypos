import os
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node


def _select_active_camera():
    """Reads /config/cameras_select.yaml and returns (cam_id, guid, calib) for the enabled camera."""
    default = ('0354', '10.250.253.204', '/config/calibration_536890354.yaml')
    cfg_path = '/config/cameras_select.yaml'
    if not os.path.exists(cfg_path):
        return default
    try:
        with open(cfg_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        for cam in (data.get('cameras') or {}).values():
            if cam.get('enable', False):
                return (
                    str(cam['frame_id']),
                    str(cam['ip']),
                    str(cam['calib']),
                )
    except Exception:
        pass
    return default


def generate_launch_description():
    """
    Server launch file on rawfie (inside ros2_streaming_container):
      - Isolates server DDS to ROS_DOMAIN_ID=10 so the camera and DDS discovery NEVER
        collide with USV (ROS_DOMAIN_ID=5) on the 10.0.10.0/16 subnet.
      1. Strictly ONLY the single enabled camera from /config/cameras_select.yaml (default .204 / 0354)
      2. web_video_server (port 8082) + stream_guard.py (port 8083)
      3. visual_tag_estimator.py -> /usv5/visual_odom (publish_tf:=false)
      4. static_transform_publisher -> TF camera -> odom
      5. direct_usv_fusion.py -> fuses /usv5/visual_odom + /usv5/imu/data (or camera-only fallback
         when IMU is absent) -> /usv5/odometry/filtered + TF odom -> usv5_odom
      6. zenoh-bridge-ros2dds router on tcp/0.0.0.0:7447 (-d 10 --no-multicast-scouting)
    """
    active_cam_id, cam_guid, calib = _select_active_camera()

    nodes = [
        SetEnvironmentVariable('ROS_DOMAIN_ID', '10'),
    ]

    # 1. Strictly ONLY the selected camera
    driver_node = Node(
        package='camera_aravis2',
        executable='camera_driver_gv',
        name=f'camera_{active_cam_id}',
        namespace=f'camera_{active_cam_id}',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'guid': cam_guid,
            'frame_id': active_cam_id,
            'camera_info_urls': [f'file://{calib}'],
            'TransportLayerControl': {
                'GevSCPSPacketSize': 1440
            },
            'ImageFormatControl': {
                'PixelFormat': 'BayerGB8',
                'Width': 2048,
                'Height': 2048
            },
            'AcquisitionControl': {
                'AcquisitionMode': 'Continuous'
            },
            'AnalogControl': {
                'GainAuto': 'Off',
                'Gain': {
                    'All': 4.0
                }
            }
        }]
    )
    nodes.append(driver_node)

    # 2. Internal web_video_server (port 8082) + Stream Guard Proxy (port 8083)
    web_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        output='screen',
        parameters=[{'port': 8082}]
    )
    nodes.append(web_server_node)

    stream_guard = ExecuteProcess(
        cmd=['python3', '/config/stream_guard.py'],
        output='screen',
        emulate_tty=True
    )
    nodes.append(stream_guard)

    # 3. AprilTag Visual Estimator on rawfie (subscribes directly to /camera_0354/camera_0354/image_raw at 25.5 Hz!)
    visual_tag_estimator = ExecuteProcess(
        cmd=[
            'python3', '/config/visual_tag_estimator.py',
            '--ros-args',
            '-p', 'use_ros_topic:=true',
            '-p', f'image_topic:=/camera_{active_cam_id}/camera_{active_cam_id}/image_raw',
            '-p', f'calib_file:={calib}',
            '-p', 'use_filter:=false',
            '-p', 'tag_id:=285',
            '-p', 'tag_size:=0.395',          # side of the black square of the printed tag [m] (0.25 until 2026-12-08: positions x0.633)
            '-p', 'odom_topic:=/usv5/visual_odom',
            '-p', 'tag_detected_topic:=/usv5/tag_detected',
            '-p', 'publish_tf:=false',
            '-p', 'camera_frame_id:=camera',
            '-p', 'usv_frame_id:=usv5_visual'
        ],
        output='screen',
        emulate_tty=True
    )
    nodes.append(visual_tag_estimator)

    # 4. Static TF: camera -> odom (NED: the tag plane is +8.06 m along +Z_cam, same orientation = identity;
    #    5.1 m until 2026-12-08, the PnP distance with the wrong tag size 0.25 m: 5.1 x 0.395 / 0.25 = 8.06 m)
    static_tf_camera_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera_to_odom',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '8.06',
            '--qx', '0.0',
            '--qy', '0.0',
            '--qz', '0.0',
            '--qw', '1.0',
            '--frame-id', 'camera',
            '--child-frame-id', 'odom'
        ]
    )
    nodes.append(static_tf_camera_to_odom)

    # 5. Direct USV Fusion on rawfie (Camera+IMU fusion with automatic Camera-Only fallback)
    direct_usv_fusion = ExecuteProcess(
        cmd=[
            'python3', '/config/direct_usv_fusion.py',
            '--ros-args',
            '-p', 'visual_odom_topic:=/usv5/visual_odom',
            '-p', 'imu_topic:=/usv5/imu/data',
            '-p', 'odom_topic:=/usv5/odometry/filtered',
            '-p', 'frame_id:=odom',
            '-p', 'child_frame_id:=usv5_odom',
            '-p', 'water_depth:=8.06',
            '-p', 'alpha_pos:=0.45',
            '-p', 'yaw_corr_rate:=0.08',
            '-p', 'imu_timeout_sec:=0.5'
        ],
        output='screen',
        emulate_tty=True
    )
    nodes.append(direct_usv_fusion)

    # 6. Central Zenoh Router on rawfie (v1.10.2, ROS_DOMAIN_ID=10, --no-multicast-scouting)
    zenoh_router = ExecuteProcess(
        cmd=[
            '/config/zenoh-bridge-ros2dds',
            '-d', '10',
            '--no-multicast-scouting',
            '-c', '/config/zenoh_config.json5',
            '-l', 'tcp/0.0.0.0:7447'
        ],
        output='screen',
        emulate_tty=True
    )
    nodes.append(zenoh_router)

    return LaunchDescription(nodes)
