from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    name_package = "drone_llm"
    pkg_share_dir = get_package_share_directory(name_package)
    
    # micro ros agent
    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent_node',
        output='screen',
        arguments=['udp4', '--port', '8888']
    )

    # PX4 odometry translator (NED -> ENU + publishes odom -> base_link TF)
    node_odom_translator = Node(
        package='drone_llm',
        executable='px4_odom_translator.py',
        name='px4_odom_translator',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # Static TF: world -> odom
    node_tf_world_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'world',
            '--child-frame-id', 'odom'
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Static TF: base_link -> camera_link (exact values from x500_depth SDF)
    node_tf_base_link_to_camera_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_camera_link',
        arguments=[
            '--x', '0.12', '--y', '0.03', '--z', '0.242',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'camera_link'
        ],
        parameters=[{'use_sim_time': True}]
    )

    
    # Gazebo Bridge Node
    bridge_params_path = os.path.join(pkg_share_dir, 'config', 'bridge_params.yaml')
    node_gazebo_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{
            'config_file': bridge_params_path
        }],
        output='screen',
    )
    
    # Rviz Node
    rviz_config_path = os.path.join(pkg_share_dir, 'config', 'drone_launch_rviz.rviz')
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen',
        parameters=[{'use_sim_time': True}]
    ) 
    
    
    launch_description_object = LaunchDescription()
    launch_description_object.add_action(micro_ros_agent_node)
    launch_description_object.add_action(node_odom_translator)
    launch_description_object.add_action(node_tf_world_to_odom)
    launch_description_object.add_action(node_tf_base_link_to_camera_link)
    launch_description_object.add_action(node_gazebo_bridge)
    # launch_description_object.add_action(node_rviz)
    
    return launch_description_object
