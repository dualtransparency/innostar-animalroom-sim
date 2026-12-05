#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    hand_type_arg = DeclareLaunchArgument(
        'hand_type', default_value='right',
        description='Hand side: left or right')
    hand_joint_arg = DeclareLaunchArgument(
        'hand_joint', default_value='O6',
        description='Hand model, e.g. O6 / L6 / L7 / L10 / G20')
    is_touch_arg = DeclareLaunchArgument(
        'is_touch', default_value='false',
        description='Enable touch sensor: true or false')
    can_arg = DeclareLaunchArgument(
        'can', default_value='can0',
        description='CAN interface name')
    modbus_arg = DeclareLaunchArgument(
        'modbus', default_value='None',
        description='Modbus port, or None')

    return LaunchDescription([
        hand_type_arg,
        hand_joint_arg,
        is_touch_arg,
        can_arg,
        modbus_arg,
        Node(
            package='linker_hand_ros2_sdk',
            executable='linker_hand_sdk',
            name='linker_hand_sdk',
            output='screen',
            parameters=[{
                'hand_type': LaunchConfiguration('hand_type'),
                'hand_joint': LaunchConfiguration('hand_joint'),
                'is_touch': ParameterValue(
                    LaunchConfiguration('is_touch'), value_type=bool),
                'can': LaunchConfiguration('can'),
                'modbus': LaunchConfiguration('modbus'),
            }],
        ),
    ])
