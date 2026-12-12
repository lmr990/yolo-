"""One-shot bench launch: ZED Mini + perception/map + urinay + bench GUI.

Requires both workspaces to be sourced:

    source /opt/ros/humble/setup.bash
    source /home/lmr/lmr/qutms_ws/install/setup.bash
    source /home/lmr/lmr/bench_viz_ws/install/setup.bash

Then:

    ros2 launch bench_viz bench_all.launch.py

The GUI only visualises; it never publishes.  This launch deliberately does
not start vehicle_bringup controllers / path tracker / safety watchdog.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    zed_launch = os.path.join(
        get_package_share_directory("yolo_cone_detection"),
        "launch", "zed_real_pipeline.launch.py")
    urinay_config = os.path.join(
        get_package_share_directory("urinay"),
        "config", "urinay.yaml")
    bench_launch = os.path.join(
        get_package_share_directory("bench_viz"),
        "launch", "bench_viz.launch.py")
    planners_config = os.path.join(
        get_package_share_directory("planners"),
        "config", "urinay.yaml")

    camera_model = LaunchConfiguration("camera_model")
    camera_name = LaunchConfiguration("camera_name")
    perception = LaunchConfiguration("perception")
    cam_z = LaunchConfiguration("cam_z")
    cam_pitch = LaunchConfiguration("cam_pitch")
    fov_deg = LaunchConfiguration("fov_deg")
    surface_correction_m = LaunchConfiguration("surface_correction_m")
    # Bench-scale overrides.  The main-repo defaults (1.0 m dedupe / 2.8 m
    # min track width) assume a full-size car; the tabletop cones in the
    # bench screenshots are ~0.6-0.8 m apart, so those defaults collapse the
    # two boundaries into one cone and reject every cross-track edge.
    cone_dedupe_radius = LaunchConfiguration("cone_dedupe_radius")
    cone_assoc_dist = LaunchConfiguration("cone_assoc_dist")
    urinay_min_track_width = LaunchConfiguration("urinay_min_track_width")
    urinay_max_track_width = LaunchConfiguration("urinay_max_track_width")
    urinay_verbose = LaunchConfiguration("urinay_verbose")
    annotated_topic = LaunchConfiguration("annotated_topic")
    raw_image_topic = LaunchConfiguration("raw_image_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "camera_model", default_value="zedm",
            description="ZED model. zedm = ZED Mini."),
        DeclareLaunchArgument(
            "camera_name", default_value="zed2i",
            description="Keep zed2i namespace so main-chain topic defaults match."),
        DeclareLaunchArgument(
            "perception", default_value="true",
            description="Start YOLO detector and cone mapper together with ZED."),
        # 实测：相机高 0.85 m，俯角 10°（向下为负）。
        DeclareLaunchArgument("cam_z", default_value="0.85"),
        DeclareLaunchArgument("cam_pitch", default_value="-0.174533"),
        DeclareLaunchArgument("fov_deg", default_value="110.0"),
        DeclareLaunchArgument(
            "surface_correction_m", default_value="0.10",
            description="Front-surface to cone-centre correction; measure on site."),
        DeclareLaunchArgument(
            "cone_dedupe_radius", default_value="0.25",
            description="cone_id_mapper dedupe radius; must be smaller than bench cone spacing."),
        DeclareLaunchArgument(
            "cone_assoc_dist", default_value="0.50",
            description="cone_id_mapper frame-to-frame association distance."),
        DeclareLaunchArgument(
            "urinay_min_track_width", default_value="0.40",
            description="Minimum accepted cross-cone width for bench-scale cones."),
        DeclareLaunchArgument(
            "urinay_max_track_width", default_value="2.00",
            description="Maximum accepted cross-cone width for bench-scale cones."),
        DeclareLaunchArgument(
            "urinay_verbose", default_value="false",
            description="Enable urinay internal report logging for path debugging."),
        DeclareLaunchArgument("annotated_topic", default_value="/yolo/annotated_image"),
        DeclareLaunchArgument(
            "raw_image_topic", default_value="/zed2i/zed_node/rgb/color/rect/image"),

        # ZED camera + static TF + yolo_detector_node + cone_mapper_node.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zed_launch),
            launch_arguments={
                "camera_model": camera_model,
                "camera_name": camera_name,
                "perception": perception,
                "cam_z": cam_z,
                "cam_pitch": cam_pitch,
                "publish_annotated": "true",
                "annotated_topic": annotated_topic,
            }.items(),
        ),

        # Bridge /mapping/cone_map (anonymous cones) -> /urinay/cone_map (IDs).
        Node(
            package="planners",
            executable="cone_id_mapper_node",
            name="cone_id_mapper_node",
            output="screen",
            parameters=[planners_config, {
                "dedupe_radius": ParameterValue(cone_dedupe_radius, value_type=float),
                "assoc_dist": ParameterValue(cone_assoc_dist, value_type=float),
            }],
        ),

        # /urinay/cone_map -> /AS/P/pathlimits/partial (PathLimits).
        # Started directly (instead of including urinay.launch.py) so the
        # bench-scale width gates can be overridden without touching the
        # main repository config file.
        Node(
            package="urinay",
            executable="urinay_exec",
            # UrinayNode's constructor name is "urinay".  Overriding it to
            # "urinay_exec" silently disables the YAML parameter block (which
            # is keyed by "urinay:"), so input/output topics fall back to
            # defaults and pathlimits/partial never gets a publisher.
            name="urinay",
            output="screen",
            parameters=[urinay_config, {
                "min_track_width": ParameterValue(urinay_min_track_width, value_type=float),
                "max_track_width": ParameterValue(urinay_max_track_width, value_type=float),
                "verbose": ParameterValue(urinay_verbose, value_type=bool),
            }],
        ),

        # Local PySide6 GUI: subscribes only; calls clear_map service on demand.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bench_launch),
            launch_arguments={
                "fov_deg": fov_deg,
                "cam_z": cam_z,
                "cam_pitch": cam_pitch,
                "surface_correction_m": surface_correction_m,
                "annotated_topic": annotated_topic,
                "raw_image_topic": raw_image_topic,
            }.items(),
        ),

        LogInfo(msg=[
            "bench_all: ZED + perception/mapping + urinay + bench_viz GUI started. "
            "Bench overrides: cone_dedupe_radius=", cone_dedupe_radius,
            " cone_assoc_dist=", cone_assoc_dist,
            " urinay_min_track_width=", urinay_min_track_width,
            " urinay_max_track_width=", urinay_max_track_width,
            ". Ctrl+C stops them all."
        ]),
    ])
