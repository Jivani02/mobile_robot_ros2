import sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class Dump(Node):
    def __init__(self, name):
        super().__init__('dump_cloud')
        self.name = name
        self.sub = self.create_subscription(PointCloud2, '/points2', self.cb, 1)

    def cb(self, msg):
        pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack((pts['x'], pts['y'], pts['z']))
        np.savetxt(self.name, xyz, fmt='%.4f', delimiter=',')
        self.get_logger().info(f'saved {len(xyz)} points to {self.name}')
        raise SystemExit


def main():
    rclpy.init()
    try:
        rclpy.spin(Dump(sys.argv[1]))
    except SystemExit:
        pass


main()