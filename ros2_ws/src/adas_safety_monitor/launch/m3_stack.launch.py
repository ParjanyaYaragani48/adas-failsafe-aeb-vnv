from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cruise_speed = LaunchConfiguration("cruise_speed_mps")
    fault_mode = LaunchConfiguration("fault_mode")

    return LaunchDescription([
        DeclareLaunchArgument("cruise_speed_mps", default_value="10.0"),
        DeclareLaunchArgument("fault_mode", default_value="none"),

        Node(
            package="adas_fault_injector",
            executable="adas_fault_injector_node",
            name="adas_fault_injector_node",
            output="screen",
            parameters=[{"use_sim_time": True, "fault_mode": fault_mode}],
        ),
        Node(
            package="adas_perception",
            executable="perception_node",
            name="adas_perception_node",
            output="screen",
            parameters=[{"use_sim_time": True}],
            remappings=[
                ("/carla/hero/rgb_front/image", "/adas/faulted/rgb_front/image"),
                ("/carla/hero/radar_front/point_cloud", "/adas/faulted/radar_front/point_cloud"),
                ("/adas/cipv_target", "/adas/cipv_raw"),
            ],
        ),
        Node(
            package="adas_safety_monitor",
            executable="adas_safety_monitor_node",
            name="adas_safety_monitor_node",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "nominal_speed_mps": cruise_speed,
                "camera_topic": "/adas/faulted/rgb_front/image",
                "radar_topic": "/adas/faulted/radar_front/point_cloud",
            }],
        ),
        Node(
            package="adas_control",
            executable="adas_control_node",
            name="adas_control_node",
            output="screen",
            parameters=[{"use_sim_time": True, "cruise_speed_mps": cruise_speed}],
        ),
    ])
