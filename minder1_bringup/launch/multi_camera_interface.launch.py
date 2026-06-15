from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Include launch files
    orbbec_package_dir = get_package_share_directory("orbbec_camera")
    launch_file_dir = os.path.join(orbbec_package_dir, "launch")

    # Change serial_number according to actual device
    launch1_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_file_dir, "gemini_330_series.launch.py")),
        launch_arguments={
            "camera_name": "gemini_336l_1",
            "serial_number": "CP8Y54P0004B",
            "device_num": "2",
            "sync_mode": "standalone",
            "enable_depth": "false",
            "color_width": '640',
            "color_height": '480',
            "color_fps": '30'
        }.items(),
    )

    launch2_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_file_dir, "gemini_330_series.launch.py")),
        launch_arguments={
            "camera_name": "gemini_336l_2",
            "serial_number": "CP82841000CA",
            "device_num": "2",
            "sync_mode": "standalone",
            "enable_point_cloud": "true",
            "color_width": '640',
            "color_height": '480',
            "color_fps": '30',
            "enable_threshold_filter": "true",
            "threshold_filter_min": "0",
            "threshold_filter_max": "1160",  # mm, must be integer
            "noise_removal_filter_max_size": "300",  # default 80
        }.items(),
    )

    # If you need more cameras, just add more launch_include here, and change the usb_port and device_num

    # Launch description
    ld = LaunchDescription(
        [
            # GroupAction([launch1_include]),
            GroupAction([launch2_include]),
            # Node(
            #     package="camera_ros",
            #     executable="camera_node",
            #     namespace="left_arm/camera_1",
            #     respawn=True,
            #     parameters=[
            #         {
            #             "camera": "\_SB_.PCI3.GP17.XHC0-1:1.0-05a3:2b01",
            #             "format": "MJPEG",
            #             "width": 640,
            #             "height": 480,
            #         }
            #     ],
            # ),
            # Node(
            #     package="camera_ros",
            #     executable='camera_node',
            #     namespace='left_arm/camera_2',
            #     parameters=[{
            #         'camera': '\_SB_.PCI0.GPP1.UP00.DP60.XH00.RHUB.HS08-4.3.2.2.2:1.0-1e45:8022',
            #         'format': 'MJPEG',
            #         'width': 640,
            #         'height': 480
            #     }],
            # ),
            Node(
                package="camera_ros",
                executable="camera_node",
                namespace="right_arm/camera_1",
                respawn=True,
                parameters=[
                    {
                        "camera": "\_SB_.PC00.XHCI.RHUB.HS08-8.4:1.0-05a3:2b01", # MSI
                        # "camera": "\_SB_.PCI0.GPP1.UP00.DP60.XH00.RHUB.HS08-4.3.4:1.0-05a3:2b01", # sota workstation
                        "format": "MJPEG",
                        "width": 640,
                        "height": 480,
                    }
                ],
            ),
            # Node(
            #     package="camera_ros",
            #     executable='camera_node',
            #     namespace='right_arm/camera_2',
            #     parameters=[{
            #         'camera': '\_SB_.PCI0.GPP1.UP00.DP60.XH00.RHUB.HS08-4.1.3:1.0-1e45:8022',
            #         'format': 'MJPEG',
            #         'width': 640,
            #         'height': 480
            #     }],
            # ),
        ]
    )

    return ld
