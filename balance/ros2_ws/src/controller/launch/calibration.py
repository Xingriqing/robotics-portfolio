from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            parameters=[{
                'image_width':1280,
                'image_height':720,
                'pixel_format':'mjpeg2rgb',
                'gain':100
                }]
        ),
        ExecuteProcess(
            cmd=[
                'ros2', 'run', 'camera_calibration', 'cameracalibrator',
                '--size', '8x11',
                '--square', '0.02',
                'image:=/image_raw',
                'camera:=/camera'
            ],
            output='screen'
        )
    ])
