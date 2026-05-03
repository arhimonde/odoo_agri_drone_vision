from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launch file for the Autonomous Precision Agriculture Drone Vision system.
    """
    return LaunchDescription([
        Node(
            package='agri_drone_vision',
            executable='pest_detector_node',
            name='pest_detector_node',
            output='screen',
            emulate_tty=True, # Ensures standard output isn't buffered so logs appear instantly
            parameters=[
                {'use_sim_time': False}
            ]
        )
    ])
