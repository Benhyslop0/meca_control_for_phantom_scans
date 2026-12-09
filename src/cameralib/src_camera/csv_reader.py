import csv

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from ament_index_python.packages import get_package_share_directory
import tf2_ros
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud
#class to run tests with realsense camera data in rviz
#pulled most ofline and some parts are from what i'd already written in the meca_controller.c++

class CsvPointCloudPublisher(Node):
    def __init__(self):
        super().__init__('csv_pointcloud_publisher')
        self.declare_parameter('frame_id', 'phantom_camera')

        csv_path = (
            get_package_share_directory('meca_camera')
            + '/data/3d_point_datav1.csv'
        )

        self.points = []
        with open(csv_path, newline='', encoding='utf-8') as csv_file:
            for row in csv.reader(csv_file):
                try:
                    self.points.append(tuple(float(value) for value in row))
                except ValueError:
                    continue

        self.publisher = self.create_publisher(
            PointCloud2,
            '/phantom/pointcloud',
            10,
        )
        self.timer = self.create_timer(1.0, self.publish_pointcloud)

        self.get_logger().info(
            f'Loaded {len(self.points)} points; publishing on /phantom/pointcloud'
        )

    def publish_pointcloud(self):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.get_parameter('frame_id').value

        pointcloud = create_cloud_xyz32(header, self.points)
        self.publisher.publish(pointcloud)


def main():
    rclpy.init()
    node = CsvPointCloudPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


