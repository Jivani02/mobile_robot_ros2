import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np

CELL = 0.05  
MIN_CELL_POINTS = 8
CELL_T = 0.10

class StereoRelay(Node):
    def __init__(self):
        super().__init__('stereo_relay')
        self.sub = self.create_subscription(PointCloud2, '/points2', self.on_cloud, 1)
        self.pub = self.create_publisher(PointCloud2, '/points2_small', 1)
        self.prev = set()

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

        keep = (xyz[:, 1] > -0.042) & (xyz[:, 1] < 0.108) & (xyz[:, 2] > 0.6) & (xyz[:, 2] < 1.5)
        small = xyz[keep]
        n_band = len(small)
        n_dens = 0
        n_final = 0
        h = np.zeros(0)
            

        if len(small) > 0:
            h = 0.158 - small[:, 1]
            
            # density filter
            cells = np.floor(small[:, [0, 2]] / CELL).astype(int)
            _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
            inverse = inverse.reshape(-1)
            small = small[counts[inverse] >= MIN_CELL_POINTS]
            n_dens = len(small)

            # persistence filter
            cells = np.floor(small[:, [0, 2]] / CELL_T).astype(int).tolist()
            now = set(map(tuple, cells))
            keep_t = np.array([tuple(c) in self.prev for c in cells], dtype=bool)
            self.prev = now
            small = small[keep_t]
            n_final = len(small)
            h = 0.158 - small[:, 1]
        else:
            self.prev = set()
        
        low = small[h < 0.04]
        out = point_cloud2.create_cloud_xyz32(msg.header, small.tolist())
        self.pub.publish(out)
        self.get_logger().info(f'band {n_band} -> density {n_dens} -> final {n_final}')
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