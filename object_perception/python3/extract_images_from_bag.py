import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv_bridge
import cv2
import numpy as np
import os

data_dir = 'data/object_perception'

class ExtractImagesFromBag(Node):
    def __init__(self):
        super().__init__("extract_images_from_bag")
        # self.back_img_sub = self.create_subscription(Image, "/cameras/oak_back/left/image_raw", self.back_img_callback, 10)
        self.front_img_sub = self.create_subscription(Image, "/cameras/oak_front/left/image_raw", self.front_img_callback, 10)
        self.back_video_writer = None
        self.front_video_writer = None
        self.bridge = cv_bridge.CvBridge()
    
    def init_video_writer(self, source, image):
        # try:
        height, width = image.shape
        format = 'mp4'
        video_file_name = os.path.join(data_dir, 'video' + source + '.' + format)
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        fps = 1
        video_writer = cv2.VideoWriter(video_file_name, fourcc, fps, (width, height))
        return video_writer
        # except Exception as e:
        #     self.get_logger().error('Error initializing video writer: %s' % str(e))
        
    def back_img_callback(self, msg):
        # try:
        # arr = np.frombuffer(msg.data, np.uint8)
        # print(arr)
        # arr = np.reshape(arr, (msg.height, msg.width))
        # cv_image = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
        cv_image = self.bridge.imgmsg_to_cv2(msg)
        file_name = os.path.join(data_dir, 'back', str(msg.header.stamp.sec) + '_' + str(msg.header.stamp.nanosec) + '.png')
        cv2.imwrite(file_name, cv_image)
        # if self.back_video_writer is None:
        #     self.back_video_writer = self.init_video_writer('back', cv_image)
        # self.back_video_writer.write(cv_image)
        # except Exception as e:
        #     self.get_logger().error('Error processing image: %s' % str(e))

    def front_img_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg)
        file_name = os.path.join(data_dir, 'front', str(msg.header.stamp.sec) + '_' + str(msg.header.stamp.nanosec) + '.png')
        cv2.imwrite(file_name, cv_image)
        # try:
        #     arr = np.frombuffer(msg.data, np.uint8)
        #     cv_image = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
        #     if self.front_video_writer is None:
        #         self.front_video_writer = self.init_video_writer('front', cv_image)
        #     self.front_video_writer.write(cv_image)
        # except Exception as e:
        #     self.get_logger().error('Error processing image: %s' % str(e))

    def destroy_node(self):
        if self.back_video_writer is not None:
            self.back_video_writer.release()
        if self.front_video_writer is not None:
            self.front_video_writer.release()
        super().destroy_node()

def main():
    rclpy.init()
    converter = ExtractImagesFromBag()
    rclpy.spin(converter)
    converter.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

