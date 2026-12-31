import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np

CAM_H = 0.08
HALF_WIDTH = 0.5
H_MIN = 0.015
H_MAX = 0.20
class StereoRelay(Node):
    def __init__(self):
        super().__init__('stereo_relay')
        self.sub = self.create_subscription(PointCloud2, '/points2', self.on_cloud, 1)
        self.pub = self.create_publisher(PointCloud2, '/points2_small', 1)
        

    def on_cloud(self, msg):
        pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.column_stack((pts['x'], pts['y'], pts['z']))
        h = CAM_H - xyz[:, 1]
        keep = (np.abs(xyz[:, 0]) < HALF_WIDTH) & (h > H_MIN) & (h < H_MAX)
        small = xyz[keep]
        out = point_cloud2.create_cloud_xyz32(msg.header, small.tolist())
        self.pub.publish(out)
        below = int(np.sum(h < -0.01))
        self.get_logger().info(f'in {len(xyz)} out {len(small)} below {below}')
        

def main():
    rclpy.init()
    rclpy.spin(StereoRelay())
    rclpy.shutdown()

if __name__ == "__main__":
    main()