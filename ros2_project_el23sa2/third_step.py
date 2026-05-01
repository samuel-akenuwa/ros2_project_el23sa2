# Exercise 3 - If green object is detected, and above a certain size, then send a message (print or use lab2)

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
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import signal



class colourIdentifier(Node):
    def __init__(self):
        super().__init__('cI')
        self.bridge = CvBridge()
        qos_profile = QoSProfile(
            reliability = ReliabilityPolicy.BEST_EFFORT,
            history = HistoryPolicy.KEEP_LAST,
            depth = 1
        )
        self.subscription = self.create_subscription(
            Image, 
            '/camera/image_raw', 
            self.callback, 
            qos_profile
            )
        
        
        self.blue_detected = False
        self.sensitivity = 10
        
        
        



    def callback(self, data):
        try:
            image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Error: {e}')
            return


        image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        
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
        
        for mask, colour in [
            (red_mask, (0, 0, 255)),
            (green_mask, (0, 255, 0)),
            (blue_mask, (255, 0, 0))    
        ]:
      
            contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
            
       

        if len(contours) > 0:
            
            c = max(contours, key=cv2.contourArea)

            M = cv2.moments(c)
            cx, cy = int(M['m10']/M['m00']), int(M['m01']/M['m00'])

            
            if cv2.contourArea(c) > 100: 

                
                (x, y), radius = cv2.minEnclosingCircle(c)

                cv2.circle(image,(cx,cy),int(radius),colour,2)

                
                if mask is blue_mask:
                    self.blue_detected = True
                    self.blue_cx = cx
                    self.blue_area = cv2.contourArea(c)
                    self.get_logger().info('BLUE DETECTED!')

        
        cv2.namedWindow('camera_Feed',cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed',320,240)
        cv2.waitKey(10)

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
