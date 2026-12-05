"""Fonte RGB-D a partir dos tópicos ROS com pareamento por timestamp."""
from threading import Condition

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from trekking_transport.images import ImageSample
from trekking_transport.node_runtime import NS_PER_S, stamp_ns
from trekking_transport.ros2 import ImageBuffer

from .camera.gazebo import GazeboCamera


class ImageTopics:
    def __init__(self, node, color_topic, depth_topic):
        self._cond = Condition()
        self._images = ImageBuffer()
        node.create_subscription(Image, color_topic,
                                 lambda msg: self._add(msg, self._images.add_color), qos_profile_sensor_data)
        if depth_topic:
            node.create_subscription(Image, depth_topic,
                                     lambda msg: self._add(msg, self._images.add_depth), qos_profile_sensor_data)

    def _add(self, msg, store):
        if msg.is_bigendian and msg.encoding in ("32FC1", "16UC1"):
            return
        sample = ImageSample(stamp_ns(msg.header.stamp) / NS_PER_S, msg.width, msg.height,
                             msg.encoding, msg.step, bytes(msg.data))
        with self._cond:
            store(sample)
            self._cond.notify_all()

    def wait_for_images(self, after_stamp_s, real_timeout_s, require_depth):
        with self._cond:
            return self._cond.wait_for(
                lambda: self._images.ready(after_stamp_s, require_depth), real_timeout_s)

    def latest_images(self, require_depth):
        with self._cond:
            return self._images.latest(require_depth)


def ros_camera(node, config):
    color = node.declare_parameter("color_topic", "/camera/color/image_raw").value
    depth = node.declare_parameter("depth_topic", "/camera/depth/image_raw").value
    return GazeboCamera(ImageTopics(node, color, depth if config.enable_depth else ""), config)
