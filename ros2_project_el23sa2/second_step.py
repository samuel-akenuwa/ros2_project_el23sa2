# Exercise 2 - detecting two colours, and filtering out the third colour and background.



import threading
import sys, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from rclpy.exceptions import ROSInterruptException
import signal



class colourIdentifier(Node):
    def __init__(self):
        super().__init__('cI')

        
        self.sensitivity = 10
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image, 
            '/camera/image_raw',
            self.callback,
             10
            )
    def callback(self, data):
        try:
            image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Error: {e}')
            return
        hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        hsv_red_lower = np.array([0 -self.sensitivity, 100, 100])
        hsv_red_higher = np.array([0 +self.sensitivity, 255, 255])
        
        hsv_green_lower = np.array([60 -self.sensitivity, 100, 100])
        hsv_green_higher = np.array([60 +self.sensitivity, 255, 255])
        
        hsv_blue_lower = np.array([120 -self.sensitivity, 100, 100])
        hsv_blue_higher = np.array([120 +self.sensitivity, 255, 255])
        
        red_mask = cv2.inRange(hsv_image, hsv_red_lower, hsv_red_higher)
        green_mask = cv2.inRange(hsv_image, hsv_green_lower, hsv_green_higher)
        blue_mask = cv2.inRange(hsv_image, hsv_blue_lower, hsv_blue_higher)
        
        combined_mask = cv2.bitwise_or(red_mask, green_mask)
        combined_mask = cv2.bitwise_or(combined_mask, blue_mask)
        
        masked_image = cv2.bitwise_and(image, image, mask = combined_mask)
        
        image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        cv2.namedWindow('masked_Feed',cv2.WINDOW_NORMAL)
        cv2.imshow('masked_Feed', image)
        cv2.resizeWindow('masked_Feed',320,240)

        cv2.namedWindow('masked_Feed',cv2.WINDOW_NORMAL)
        cv2.imshow('masked_Feed', image)
        cv2.resizeWindow('masked_Feed',320,240)
        cv2.waitKey(3)


def main():
    def signal_handler(sig, frame):
        rclpy.shutdown()

    
  
    rclpy.init(args=None)
    cI = colourIdentifier()

    signal.signal(signal.SIGINT, signal_handler)
    thread = threading.Thread(target=rclpy.spin, args=(cI,), daemon=True)
    thread.start()

    try:
        while rclpy.ok():
            continue
    except ROSInterruptException:
        pass
    
    cv2.destroyAllWindows()
    
if __name__ == '__main__':
    main()
