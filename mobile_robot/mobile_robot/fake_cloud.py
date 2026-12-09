import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

class FakeCloud(Node):
    def __init__(self):
        super().__init__('fake_cloud')
        self.pub = self.create_publisher(PointCloud2,'/fake_cloud', 10)
        self.create_timer(0.2, self.tick)

    def tick(self):
        points = []
        for i in range(11):
            x = round(0.7 + 0.02 * i, 2)
            for j in range(11):                   
                y = round(-0.1 + 0.02 * j, 2)     
                for z in [0.05, 0.10, 0.15]:      
                    points.append((x, y, z))

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'dummy_root'
        self.pub.publish(point_cloud2.create_cloud_xyz32(header, points))

def main():
    rclpy.init()
    rclpy.spin(FakeCloud())
    rclpy.shutdown()

if __name__ =='__main__':
    main()
