#!/usr/bin/env python3
import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


LOCAL_TAG_IDS_IN_SLOT_ORDER = [0, 3, 7, 2, 5, 1, 4, 6]


def generate_launch_description():
    auto_calibrate_arg = DeclareLaunchArgument(
        'auto_calibrate', default_value='false',
        description='none')
    tag_ids_in_slot_order_arg = DeclareLaunchArgument(
        'tag_ids_in_slot_order',
        default_value=json.dumps(LOCAL_TAG_IDS_IN_SLOT_ORDER),
        description='Optional tag ID list ordered by map slot ID; omitted uses local default')



    cam_offset_x = '0.08'  
    cam_offset_y = '0.00' 
    cam_offset_z = '0.10' 
    
    cam_roll = '0.0'
    cam_pitch = '0.0'
    cam_yaw = '0.0'

    return LaunchDescription([
        auto_calibrate_arg,
        tag_ids_in_slot_order_arg,
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            parameters=[{
                'image_width': 1280,
                'image_height': 720,
                'camera_info_url': 'package://controller/config/ost.yaml',
                'pixel_format': 'mjpeg2rgb',
                'gain': 100,
            }]
        ),
        Node(
            package='car_driver',
            executable='apriltag_detect',
            name='apriltag_detect',
            output='screen',
            parameters=[{
                'quad_decimate': 1.5,
                'quad_sigma': 0.0,
                'decode_sharpening': 0.25,
                'clahe_clip_limit': 2.0,
                'clahe_grid_size': 16,
                'fallback_on_miss': True,
                'motion_fallback_decimate': 2.0,
            }],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_base_tf',
            arguments=[cam_offset_x, cam_offset_y, cam_offset_z, 
                       cam_yaw, cam_pitch, cam_roll, 
                       'base_link', 'camera_link']
        ),
        Node(
            package='car_driver',
            executable='global_localizer',
            name='global_localizer',
            output='screen',
            parameters=[{
                'auto_calibrate': LaunchConfiguration('auto_calibrate'),
                'tag_ids_in_slot_order': ParameterValue(
                    LaunchConfiguration('tag_ids_in_slot_order'), value_type=str),
            }],
        ),
        Node(
            package='car_driver',
            executable='rviz_markers',
            name='rviz_markers',
            output='screen',
            parameters=[{
                'auto_calibrate': LaunchConfiguration('auto_calibrate'),
                'tag_ids_in_slot_order': ParameterValue(
                    LaunchConfiguration('tag_ids_in_slot_order'), value_type=str),
            }],
        ),
    ])
