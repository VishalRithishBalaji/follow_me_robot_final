#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower_node')
        
        # ROS 2 Subscriptions and Publishers
        self.subscription = self.create_subscription(
            Image, '/camera', self.image_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.bridge = CvBridge()

        # --- PID Constants for Distance (Linear X) ---
        self.kp_d = 0.005    
        self.ki_d = 0.0001   
        self.kd_d = 0.001    
        
        # --- PID Constants for Steering (Angular Z) ---
        self.kp_s = 0.0025
        self.kd_s = 0.0005

        # PID State Variables
        self.target_w = 180       # Desired pixel width (distance)
        self.deadband_w = 10      # Stop moving if error is less than 10 pixels
        self.prev_error_d = 0.0
        self.integral_d = 0.0
        self.prev_error_s = 0.0
        
        self.get_logger().info('Enhanced PID Follower Node with Deadband started.')

    def image_callback(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f'Conversion failed: {e}')
            return

        # Image processing
        hsv = cv2.cvtColor(cv_img, cv2.COLOR_BGR2HSV)
        lower_blue = np.array([100, 150, 50])
        upper_blue = np.array([130, 255, 255])
        mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        drive = Twist()

        if contours:
            c = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(c)
            
            # --- Linear PID Calculation ---
            error_d = self.target_w - w
            
            # CHECK DEADBAND: If close enough, stop the motors
            if abs(error_d) < self.deadband_w:
                drive.linear.x = 0.0
                self.integral_d = 0.0  # Reset integral to prevent crawl
            else:
                self.integral_d += error_d
                # CLAMP INTEGRAL: Prevents "Windup" (robot pushing when it shouldn't)
                self.integral_d = np.clip(self.integral_d, -10.0, 10.0)
                
                derivative_d = error_d - self.prev_error_d
                drive.linear.x = (self.kp_d * error_d) + (self.ki_d * self.integral_d) + (self.kd_d * derivative_d)
            
            self.prev_error_d = error_d
            
            # --- Steering PID Calculation ---
            img_center = cv_img.shape[1] / 2
            obj_center = x + (w / 2)
            error_s = img_center - obj_center
            derivative_s = error_s - self.prev_error_s
            
            drive.angular.z = (self.kp_s * error_s) + (self.kd_s * derivative_s)
            self.prev_error_s = error_s

            # Visualization
            color = (0, 255, 0) if abs(error_d) < self.deadband_w else (255, 0, 0)
            cv2.rectangle(cv_img, (x, y), (x+w, y+h), color, 2)
            cv2.putText(cv_img, f"W: {w}px (Target: {self.target_w})", (x, y-10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        else:
            # Search behavior
            drive.linear.x = 0.0
            drive.angular.z = 0.3 
            self.integral_d = 0.0
            self.get_logger().info('Target lost - searching...')

        # Safety Clamping
        drive.linear.x = float(np.clip(drive.linear.x, -0.6, 0.6))
        drive.angular.z = float(np.clip(drive.angular.z, -1.2, 1.2))
        
        self.publisher.publish(drive)
        cv2.imshow("Robot View", cv_img)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = FollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

