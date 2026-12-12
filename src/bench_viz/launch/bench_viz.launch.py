from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    detection_topic = LaunchConfiguration("detection_topic")
    map_topic = LaunchConfiguration("map_topic")
    path_topic = LaunchConfiguration("path_topic")
    clear_service = LaunchConfiguration("clear_service")
    annotated_topic = LaunchConfiguration("annotated_topic")
    raw_image_topic = LaunchConfiguration("raw_image_topic")
    fov_deg = LaunchConfiguration("fov_deg")
    cam_z = LaunchConfiguration("cam_z")
    cam_pitch = LaunchConfiguration("cam_pitch")
    surface_correction_m = LaunchConfiguration("surface_correction_m")

    return LaunchDescription([
        DeclareLaunchArgument("detection_topic", default_value="/slam/cone_detection"),
        DeclareLaunchArgument("map_topic", default_value="/mapping/cone_map"),
        DeclareLaunchArgument("path_topic", default_value="/AS/P/pathlimits/partial"),
        DeclareLaunchArgument("clear_service", default_value="/cone_mapper/clear_map"),
        DeclareLaunchArgument("annotated_topic", default_value="/yolo/annotated_image"),
        DeclareLaunchArgument(
            "raw_image_topic", default_value="/zed2i/zed_node/rgb/color/rect/image"),
        DeclareLaunchArgument("fov_deg", default_value="110.0"),
        DeclareLaunchArgument("cam_z", default_value="0.85"),
        DeclareLaunchArgument("cam_pitch", default_value="-0.174533"),
        DeclareLaunchArgument(
            "surface_correction_m", default_value="0.10",
            description="Front-surface to cone-centre correction; measure on site."),
        Node(
            package="bench_viz",
            executable="bench_viz_gui",
            name="bench_viz_gui",
            output="screen",
            parameters=[{
                "detection_topic": detection_topic,
                "map_topic": map_topic,
                "path_topic": path_topic,
                "clear_service": clear_service,
                "annotated_topic": annotated_topic,
                "raw_image_topic": raw_image_topic,
                # Display-only values; they are not written back to the main chain.
                "fov_deg": fov_deg,
                "cam_z": cam_z,
                "cam_pitch": cam_pitch,
                "surface_correction_m": surface_correction_m,
            }],
        ),
    ])
