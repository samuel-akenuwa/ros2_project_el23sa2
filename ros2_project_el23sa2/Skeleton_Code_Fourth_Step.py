#Exercise 4 - following a colour (green) and stopping upon sight of another (blue).

#from __future__ import division
import threading
import sys, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped, Vector3
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from rclpy.exceptions import ROSInterruptException
from math import sin, cos
import signal

NAVIGATING = 0
SPINNING = 1
TRACKING_GREEN = 2
TRACKING_RED = 3
TRACKING_BLUE = 4
DONE = 5


class Robot(Node):
    def __init__(self):
        super().__init__('robot')
        
        # Initialise a publisher to publish messages to the robot base
        # We covered which topic receives messages that move the robot in the 3rd Lab Session
        self.publisher = self.create_publisher(
            Twist,
            'cmd_vel',
            10
            )
        self.subscriber = self.create_subscription(
            Image,
            'camera/image_raw',
            self.callback,
            10
        )
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.sensitivity = 10
        
        # Remember to initialise a CvBridge() and set up a subscriber to the image topic you wish to use
        self.bridge = CvBridge()
        self.blue_detected = False
        self.blue_area = 0
        self.blue_cx = 0
        self.red_detected = False
        self.red_area = 0
        self.red_cx = 0
        self.green_detected = False
        self.green_area = 0
        self.green_cx = 0
        
        
        self.seen_green = False
        self.seen_red = False
        
        self.state = NAVIGATING
        self.image_width = 320
        
        self.spin_start_time = None
        self.spin_duration = 5.0
        
        self.nav_complete = False
        
        self.send_goal(-1.91, -5.04, 0.0)
    def send_goal(self, x, y, yaw):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.z = sin(yaw / 2)
        goal_msg.pose.pose.orientation.w = cos(yaw / 2)

        self.nav_complete = False
        self.action_client.wait_for_server()
        self.send_goal_future = self.action_client.send_goal_async(goal_msg)
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return
        self.get_logger().info('Goal accepted')
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.get_logger().info('Navigation complete')
        self.nav_complete = True
        self.state = SPINNING
        self.spin_start_time = time.time()
        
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
        
        self.blue_detected = False
        self.green_detected = False
        self.red_detected = False
        
        for mask, colour, name in [
            (red_mask, (0, 0, 255)),
            (green_mask, (0, 255, 0)),
            (blue_mask, (255, 0, 0))    
        ]:
        # Filter out everything but a particular colour using the cv2.inRange() method
            contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
            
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
                if name == 'blue':
                    self.blue_detected = True
                    self.blue_cx = cx
                    self.blue_area = cv2.contourArea(c)
                elif name == 'green':
                    self.green_detected = True
                    self.green_cx = cx
                    self.green_area = cv2.contourArea(c)
                elif name == 'red':
                    self.red_detected = True
                    self.red_cx = cx
                    self.red_area = cv2.contourArea(c)


        #if the flag is true (colour has been detected)
            #print the flag or colour to test that it has been detected
            #alternatively you could publish to the lab1 talker/listener

        #Show the resultant images you have created. You can show all of them or just the end result if you wish to.
        cv2.namedWindow('camera_Feed',cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed',320,240)
        cv2.waitKey(10)
        

        # Show the resultant images you have created. You can show all of them or just the end result if you wish to.
    def stop(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.publisher.publish(twist)

    def spin_in_place(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.5
        self.publisher.publish(twist)

    def track_colour(self, cx, area):
        twist = Twist()
        error = cx - self.image_width // 2
        twist.angular.z = -float(error) / 500
        twist.linear.x = 0.2
        self.publisher.publish(twist)

    def move(self):
        if self.blue_detected and self.state != DONE:
            self.state = TRACKING_BLUE

        if self.state == NAVIGATING:
            pass

        elif self.state == SPINNING:
            if self.green_detected:
                self.seen_green = True
                self.get_logger().info('Green seen!')
            if self.red_detected:
                self.seen_red = True
                self.get_logger().info('Red seen!')

            if self.seen_red and self.seen_green:
                self.get_logger().info('Both red and green seen - navigating to blue!')
                self.stop()
                self.state = NAVIGATING
                self.send_goal(-3.69, -9.23, 0.0)
                return

            if time.time() - self.spin_start_time > self.spin_duration:
                self.stop()
                if self.green_detected:
                    self.state = TRACKING_GREEN
                elif self.red_detected:
                    self.state = TRACKING_RED
                else:
                    self.get_logger().info('Nothing seen, exploring...')
                    self.state = NAVIGATING
                    self.send_goal(-6.06, -1.71, 0.0)
            else:
                self.spin_in_place()

        elif self.state == TRACKING_GREEN:
            self.seen_green = True
            if self.seen_red and self.seen_green:
                self.get_logger().info('Both seen - going to blue!')
                self.stop()
                self.state = NAVIGATING
                self.send_goal(-3.69, -9.23, 0.0)
            elif self.green_area > 15000:
                self.get_logger().info('Close to green, exploring next waypoint...')
                self.stop()
                self.state = NAVIGATING
                self.send_goal(3.12, -6.88, 0.0)
            elif self.green_detected:
                self.track_colour(self.green_cx, self.green_area)
            else:
                self.spin_in_place()

        elif self.state == TRACKING_RED:
            self.seen_red = True
            if self.seen_red and self.seen_green:
                self.get_logger().info('Both seen - going to blue!')
                self.stop()
                self.state = NAVIGATING
                self.send_goal(-3.69, -9.23, 0.0)
            elif self.red_area > 15000:
                self.get_logger().info('Close to red, exploring next waypoint...')
                self.stop()
                self.state = NAVIGATING
                self.send_goal(-6.06, -1.71, 0.0)
            elif self.red_detected:
                self.track_colour(self.red_cx, self.red_area)
            else:
                self.spin_in_place()

        elif self.state == TRACKING_BLUE:
            if self.blue_area > 15000:
                self.get_logger().info('Reached blue! Stopping.')
                self.stop()
                self.state = DONE
            elif self.blue_detected:
                self.track_colour(self.blue_cx, self.blue_area)
            else:
                self.spin_in_place()

        elif self.state == DONE:
            self.stop()

# Create a node of your class in the main and ensure it stays up and running
# handling exceptions and such
def main():
    def signal_handler(sig, frame):
        robot.stop()
        rclpy.shutdown()

    rclpy.init(args=None)
    robot = Robot()

    signal.signal(signal.SIGINT, signal_handler)
    thread = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    thread.start()

    try:
        while rclpy.ok():
            robot.move()
    except ROSInterruptException:
        pass

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()