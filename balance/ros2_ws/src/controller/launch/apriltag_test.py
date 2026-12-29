from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            parameters=[{
                'image_width':1920,
                'image_height':1080,
                'camera_info_url':'package://controller/config/ost.yaml',
                'pixel_format':'mjpeg2rgb',
                'gain':100,
                }]
        ),
        Node(
            package='car_driver',
            executable='apriltag_detect',
        ),
        Node(
            package='car_driver',
            executable='driver',
        ),
        #Node(
         #   package='joy',
         #   executable='joy_node',
         #   parameters=[{
         #       'autorepeat_rate':0.0,
         #   }]
        #),
        Node(
            package='controller',
            executable='joy_ctrl',
        ),
         Node(
             package='controller',
             executable='auto',
         ),
    ])
