#!/usr/bin/env python3
#
# All rights reserved.
# 
# Software License Agreement (BSD License 2.0)
# 
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
# 
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
# 
# Author : Achala Athukorala (achala_chathuranga@sutd.edu.sg)


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.actions import TimerAction


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('lite3_launcher')

    # Map File Name
    # (All maps are stored in maps folder, within lite3_launcher package)
    map_name = 'parcel_d_full.yaml'

    # Create the launch configuration variables
    slam = LaunchConfiguration('slam')
    map_yaml_file = LaunchConfiguration('map')
    navigation = LaunchConfiguration('navigation')
    joystick = LaunchConfiguration('joystick')
    log_level = LaunchConfiguration('log_level')

    # Declare Arguments
    declare_arg_slam = DeclareLaunchArgument(
        'slam', default_value='False',
        description='Whether run a SLAM')

    declare_arg_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(bringup_dir, 'maps', map_name),
        description='Full path to map yaml file to load')
    
    declare_arg_navigation = DeclareLaunchArgument(
        'navigation', default_value='True',
        description='Whether to run the Navigation Stack')
    
    declare_arg_joystick = DeclareLaunchArgument(
        'joystick', default_value='True',
        description='Whether to launch Joystick Driver')

    declare_arg_log_level = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')

    # Node Actions
    start_lite3_base = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                bringup_dir, 'launch', 'include', 'lite3_bringup.launch.py')))

    start_joystick_driver = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                bringup_dir, 'launch', 'include', 'Base', 'teleop.launch.py')),
            condition=IfCondition(joystick))

    start_twist_mux = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                bringup_dir, 'launch', 'include', 'Base', 'twist_mux.launch.py')))

    start_nav_stack = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                bringup_dir, 'launch', 'include', 'lite3_navigation.launch.py')),
                condition=IfCondition(navigation),
                launch_arguments={
                    'slam': slam,
                    'map': map_yaml_file}.items(),)

    # Create Launch Description
    ld = LaunchDescription()

    ld.add_action(declare_arg_slam)
    ld.add_action(declare_arg_map)
    ld.add_action(declare_arg_navigation)
    ld.add_action(declare_arg_joystick)
    ld.add_action(declare_arg_log_level)

    ld.add_action(start_lite3_base)
    ld.add_action(start_joystick_driver)
    ld.add_action(start_twist_mux)
    ld.add_action(start_nav_stack)

    return ld
