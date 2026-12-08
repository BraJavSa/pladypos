"""Model identification and validation experiments of PlaDyPos (open loop, in the pool).

  ros2 launch pladypos identification.launch.py program:=identification     # ~10 min
  ros2 launch pladypos identification.launch.py program:=validation         # ~4 min
  ros2 launch pladypos identification.launch.py program:=identification blocks:=surge,yaw   # only some blocks

Blocks of 'identification': surge, sway, yaw, multisine, surge_high, sway_high, yaw_high, diagonal, turn.
Blocks of 'validation': surge, random, chirp, diagonal, turn.
Output: <out_dir>/ with the bag (raw camera pose /usv5/camera_pose, IMU, commands, filtered odometry, segments), the
CSV log and the list of segments. Copy the folder to pladypos/model_identification/bags_v2/.
Requires the camera and the current direct_usv_fusion.py running on rawfie (it publishes /usv5/camera_pose) and the
vehicle in the water. Ctrl-C stops the thrusters.
"""
import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = ['/usv5/camera_pose', '/usv5/imu/data', '/usv5/pwm_out', '/usv5/motor_feedback', '/usv5/odometry/filtered',
          '/usv5/autonomous_active', '/usv5/ident/segment', '/tf', '/tf_static']


def setup(context):
    program = LaunchConfiguration('program').perform(context)
    out = LaunchConfiguration('out_dir').perform(context) or os.path.expanduser(
        f'~/experiments/{program}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(out, exist_ok=True)
    node = Node(package='pladypos', executable='identification_experiment.py', name='identification_experiment',
                output='screen', emulate_tty=True,
                parameters=[{'program': program, 'blocks': LaunchConfiguration('blocks').perform(context),
                             'out_dir': out}])
    bag = ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(out, 'bag'), '--storage', 'mcap'] + TOPICS,
                         output='screen', condition=IfCondition(LaunchConfiguration('record')))
    stop = RegisterEventHandler(OnProcessExit(target_action=node,
                                              on_exit=[EmitEvent(event=Shutdown(reason='experiment finished'))]))
    return [bag, node, stop]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '5'),
        DeclareLaunchArgument('program', default_value='identification', description='identification | validation'),
        DeclareLaunchArgument('blocks', default_value='', description='comma-separated subset of blocks (empty: all)'),
        DeclareLaunchArgument('out_dir', default_value='', description='default ~/experiments/<program>_<date>'),
        DeclareLaunchArgument('record', default_value='true', description='record a rosbag on this machine'),
        OpaqueFunction(function=setup),
    ])
