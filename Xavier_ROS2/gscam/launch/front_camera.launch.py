"""Launch gscam node for front camera RTSP stream."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Front camera RTSP → decoded via GStreamer + nvvidconv (HW accel) → RGB frames
    # gscam appends its own appsink, so do NOT include appsink here.
    gscam_config = (
        'rtspsrc location=rtsp://192.169.2.123:5005/routecam latency=0 ! '
        'rtpjitterbuffer ! decodebin ! '
        'nvvidconv ! capsfilter caps=video/x-raw,format=BGRx ! '
        'videoconvert ! capsfilter caps=video/x-raw,format=RGB'
    )

    return LaunchDescription([
        Node(
            package='gscam',
            executable='gscam_node',
            name='gscam_front',
            namespace='camera_front',
            parameters=[{
                'gscam_config': gscam_config,
                'frame_id': 'camera_front',
                'sync_sink': False,
                'preroll': False,
                'use_gst_timestamps': False,
                'image_encoding': 'rgb8',
                'use_sensor_data_qos': False,
            }],
            # LD_PRELOAD needed for nvvidconv after PyTorch/CUDA consume TLS
            additional_env={
                'LD_PRELOAD': '/usr/lib/aarch64-linux-gnu/libGLdispatch.so.0',
            },
            output='screen',
        ),
    ])
