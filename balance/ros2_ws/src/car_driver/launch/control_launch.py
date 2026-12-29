#!/usr/bin/env python3
from launch import LaunchDescription
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    kp_angular = 1.0 
    kd_angular = 0.2

    seeking_kp_angular = 1.4
    seeking_kd_angular = 0.2

    seeking_max_linear_v = 0.3

    max_linear_v = 0.70
    min_linear_v = -0.4

    max_angular_v = 0.4

    blind_turn_speed = 0.4
    # Only used while rotating in place to find tag 0 at startup (rad/s).
    initial_zero_search_speed = 0.25
    
    target_z = 0.28
    decel_start_dist = 0.90
    approach_exp_alpha = 3.0
    safe_backup_angle_deg = 25.0
    backup_straight_time = 0.5
    visual_filter_alpha = 0.65
    visual_loss_decay_sec = 0.45
    visual_loss_reseek_sec = 1.5
    blind_docking_loss_delay_sec = 0.2
    wait_for_start_signal = True
    start_topic = '/vehicle_start'
    ready_topic = '/vehicle_ready'
    
    auto_calibrate = False

    return LaunchDescription([
        Node(
            package='car_driver',
            executable='tag_task_manager',
            name='tag_task_manager',
            output='screen',
            parameters=[{
                'kp_angular': kp_angular,
                'kd_angular': kd_angular,
                'seeking_kp_angular': seeking_kp_angular,
                'seeking_kd_angular': seeking_kd_angular,
                'seeking_max_linear_v': seeking_max_linear_v,
                'max_linear_v': max_linear_v,
                'min_linear_v': min_linear_v,
                'max_angular_v': max_angular_v,
                'blind_turn_speed': blind_turn_speed,
                'initial_zero_search_speed': initial_zero_search_speed,
                'target_z': target_z,
                'decel_start_dist': decel_start_dist,
                'approach_exp_alpha': approach_exp_alpha,
                'safe_backup_angle_deg': safe_backup_angle_deg,
                'backup_straight_time': backup_straight_time,
                'visual_filter_alpha': visual_filter_alpha,
                'visual_loss_decay_sec': visual_loss_decay_sec,
                'visual_loss_reseek_sec': visual_loss_reseek_sec,
                'blind_docking_loss_delay_sec': blind_docking_loss_delay_sec,
                'wait_for_start_signal': wait_for_start_signal,
                'start_topic': start_topic,
                'ready_topic': ready_topic,
                'auto_calibrate': auto_calibrate,
            }],
        ),
        Node(
            package='car_driver',
            executable='start_button_gui',
            name='start_button_gui',
            output='screen',
            additional_env={
                'DISPLAY': EnvironmentVariable('DISPLAY', default_value=''),
            },
            parameters=[{
                'start_topic': start_topic,
                'ready_topic': ready_topic,
            }],
        ),
    ])
