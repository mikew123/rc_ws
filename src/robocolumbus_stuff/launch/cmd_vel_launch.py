# .bashrc has an alias "cv" which builds launches this project
# as well as the delphi_descriptins urdf launch file
# The extra delayed urdf launch fixes the oak frame issues when nav2 is launched
#
# alias cv=' \
#  cd ~/rc_ws ; colcon build ; source install/setup.bash ; \
#  ros2 launch robocolumbus_stuff cmd_vel_launch.py \
# '


import launch
import launch_ros.actions
import os
from ament_index_python.packages import get_package_share_directory

#added to launch other launch files
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

def generate_launch_description():

    return launch.LaunchDescription([


        #### MY ROBOT packages

        launch_ros.actions.Node(
            package='robocolumbus_stuff',
            executable='imu_gps_node',
            name='imu_gps_node',
            namespace="",
        ),

        launch_ros.actions.Node(
            package='robocolumbus_stuff',
            executable='wheel_controler_node',
            name='wheel_controler_node',
            namespace="",
        ),

        launch_ros.actions.Node(
            package='robocolumbus_stuff',
            executable='teleop_node',
            name='teleop_node',
            namespace="",
        ),

        launch_ros.actions.Node(
            package='joy_linux',
            executable='joy_linux_node',
            name='joy_linux'
        ),

    ])

