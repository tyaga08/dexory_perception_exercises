import sys
import signal
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
import numpy as np
import matplotlib.pyplot as plt
import sensor_msgs_py.point_cloud2 as pc2
import pprint


class SensorAnalysisNode(Node):
    def __init__(self):
        super().__init__("point_cloud_analysis_node")
        self.back_bpearl_sub = self.create_subscription(PointCloud2, "/lidars/bpearl_back_left", self.back_bpearl_callback, 10)
        # self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.linear_twist = []
        self.angular_twist = []
        # self.back_bpearl_pc2 = []


    def back_bpearl_callback(self, msg: PointCloud2):
        pc2_gen = pc2.read_points(msg, field_names=['x', 'y', 'z', 'i'])
        # pc2_array = np.fromiter(pc2_gen, np.float32)
        pprint.pprint(msg)

    def odom_callback(self, msg):
        lin_twist = msg.twist.twist.linear
        ang_twist = msg.twist.twist.angular
        self.linear_twist += [[lin_twist.x, lin_twist.y, lin_twist.z]]
        self.angular_twist += [[ang_twist.x, ang_twist.y, ang_twist.z]]
        
    def _plot_speeds(self):
        if len(self.linear_twist) == 0:
            return
        self.linear_twist = np.array(self.linear_twist, dtype=np.float32)
        print(self.linear_twist.shape)
        self.angular_twist = np.array(self.angular_twist, dtype=np.float32)
        fig, ax = plt.subplots(3,2)
        ax[0,0].plot(self.linear_twist[:,0])
        ax[0,0].set_title("Linear Twist: x")
        ax[1,0].plot(self.linear_twist[:,1])
        ax[1,0].set_title("Linear Twist: y")
        ax[2,0].plot(self.linear_twist[:,2])
        ax[2,0].set_title("Linear Twist: z")

        ax[0,1].plot(self.angular_twist[:,0])
        ax[0,1].set_title("Angular Twist: x")
        ax[1,1].plot(self.angular_twist[:,1])
        ax[1,1].set_title("Angular Twist: y")
        ax[2,1].plot(self.angular_twist[:,2])
        ax[2,1].set_title("Angular Twist: z")

        print("##################################")
        print("Min linear speed:", np.min(np.abs(self.linear_twist[:,0])))
        print("Max linear speed:", np.max(np.abs(self.linear_twist[:,0])))
        print("Min angular speed:", np.min(np.abs(self.angular_twist[:,2])))
        print("Max angular speed:", np.max(np.abs(self.angular_twist[:,2])))
        print("##################################")


    def post_process(self):
        print("\nPost processing")
        self._plot_speeds()
        plt.show()


def signal_handler(sig, frame):
    rclpy.shutdown()
    sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = SensorAnalysisNode()

    # signal.signal(signal.SIGINT, signal_handler)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.post_process()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()