# .bashrc has an alias "cv" which builds launches this project
#
# alias cv=' \
#  cd ~/rc_ws ; colcon build ; source install/setup.bash ; \
#  ros2 launch robocolumbus_stuff cmd_vel_launch.py \
# '


import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory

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
            package='robocolumbus_stuff',
            executable='cmd_vel_test_node',
            name='cmd_vel_test_node',
            namespace="",
        ),

        launch_ros.actions.Node(
            package='joy_linux',
            executable='joy_linux_node',
            name='joy_linux'
        ),

    ])

