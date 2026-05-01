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
import signal



class colourIdentifier(Node):
    def __init__(self):
        super().__init__('cI')
        # Initialise any flags that signal a colour has been detected (default to false)

        # Initialise the value you wish to use for sensitivity in the colour detection (10 should be enough)

        # Remember to initialise a CvBridge() and set up a subscriber to the image topic you wish to use
        # We covered which topic to subscribe to should you wish to receive image data
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image, 
            '/camera/image_raw', 
            self.callback, 
            10
            )
        
        
        self.blue_detected = False
        self.sensitivity = 10
        
        
        



    def callback(self, data):
        try:
            image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CvBridge Error: {e}')
            return

        # Convert the received image into a opencv image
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
        # Filter out everything but a particular colour using the cv2.inRange() method
            contours, _ = cv2.findCountours(mask, cv2.RETR_LIST, cv2.CHAIN_APPRIX_SIMPLE)
            
        # Apply the mask to the original image using the cv2.bitwise_and() method


        # Find the contours that appear within the certain colour mask using the cv2.findContours() method
        # For <mode> use cv2.RETR_LIST for <method> use cv2.CHAIN_APPROX_SIMPLE

        if len(contours) > 0:
            # Loop over the contours
            # There are a few different methods for identifying which contour is the biggest:
            # Loop through the list and keep track of which contour is biggest or
            # Use the max() method to find the largest contour
            c = max(contours, key=cv2.contourArea)

            #Moments can calculate the center of the contour
            M = cv2.moments(c)
            cx, cy = int(M['m10']/M['m00']), int(M['m01']/M['m00'])

            #Check if the area of the shape you want is big enough to be considered
            # If it is then change the flag for that colour to be True(1)
            if cv2.contourArea(c) > 100: #<What do you think is a suitable area?>

                # draw a circle on the contour you're identifying
                #minEnclosingCircle can find the centre and radius of the largest contour(result from max())
                (x, y), radius = cv2.minEnclosingCircle(c)

                cv2.circle(image,(cx,cy),int(radius),colour,2)

                # Then alter the values of any flags
                if mask is blue_mask:
                    self.blue_detected = True
                    self.blue_cx = cx
                    self.blue_area = cv2.contourArea(c)
                    self.get_logger().info('BLUE DETECTED!')

        #if the flag is true (colour has been detected)
            #print the flag or colour to test that it has been detected
            #alternatively you could publish to the lab1 talker/listener

        #Show the resultant images you have created. You can show all of them or just the end result if you wish to.
        cv2.namedWindow('camera_Feed',cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed',320,240)
        cv2.waitKey(3)
# Create a node of your class in the main and ensure it stays up and running
# handling exceptions and such
def main():
    def signal_handler(sig, frame):
        rclpy.shutdown()

    
    # Instantiate your class
    # And rclpy.init the entire node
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

    # Remember to destroy all image windows before closing node
    cv2.destroyAllWindows()


# Check if the node is executing in the main path
if __name__ == '__main__':
    main()
