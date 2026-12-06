import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np

class StereoRelay(Node):
    def __init__(self):
        super().__init__('stereo_relay')
        self.sub = self.create_subscription(PointCloud2, '/points2', self.on_cloud, 1)
        self.pub = self.create_publisher(PointCloud2, '/points2_small', 1)

    def on_cloud(self,msg):
        pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'),skip_nans=True)
        xyz = np.column_stack((pts['x'], pts['y'], pts['z']))
        #fl = xyz[(xyz[:, 1] > 0.10) & (xyz[:, 2] > 0.5) & (xyz[:, 2] < 3.0)]
        #if len(fl) < 200:
          # self.get_logger().info('no floor')
          #  return
        

       # A = np.column_stack((fl[:, 0], fl[:, 2], np.ones(len(fl))))
        #coef = np.linalg.lstsq(A, fl[:, 1], rcond=None)[0]
        #self.get_logger().info(f'plane p,q,r = {coef}, floor points = {len(fl)},{np.percentile(fl[:, 2], [5, 50, 95])}')

        keep = (xyz[:, 1] > -0.042) & (xyz[:, 1] < 0.098) & (xyz[:,2] > 0.6) & (xyz[:,2] < 1.5)
        small = xyz[keep]
        h = 0.158 - small[:, 1]
        low = small[h < 0.04]
        out = point_cloud2.create_cloud_xyz32(msg.header, small.tolist())
        self.pub.publish(out)
        if len(small) > 0:
            self.get_logger().info(f'{len(pts)} valid points, {len(small)} small points, {np.percentile(small[:, 2], [5, 50, 95])},{np.percentile(h, [5, 50, 95])}, low {len(low)}')
        else:
            self.get_logger().info(f'{len(pts)} valid points, {len(small)} small points, low {len(low)}')

def main():
    rclpy.init()
    rclpy.spin(StereoRelay())
    rclpy.shutdown()

if __name__ == "__main__":
    main()