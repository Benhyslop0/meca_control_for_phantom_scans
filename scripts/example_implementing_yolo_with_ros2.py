#this is something from google ai when i seacrhed up how to implement yolo with ros2.
#this is to be used as a learning tool not in actual practice

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from ultralytics import YOLO  # Or your chosen ML framework loader

class BodySegmentationNode(Node):
    def __init__(self):
        super().__init__('body_segmentation_node')
        
        # 1. Initialize ML Model (e.g., YOLO segmentation)
        self.model = YOLO('yolov8n-seg.pt') 
        self.bridge = CvBridge()
        
        # 2. Setup Subscriptions & Publishers
        self.image_sub = self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.image_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        
        self.mask_pub = self.create_publisher(Image, '/processor/body_segmentation_mask', 10)
        
        self.latest_depth_frame = None

    def depth_callback(self, msg):
        try:
            # RealSense depth is typically 16-bit unsigned integers (millimeters)
            self.latest_depth_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except CvBridgeError as e:
            self.get_logger().error(f"Depth Bridge Error: {e}")

    def image_callback(self, msg):
        try:
            # Convert ROS 2 Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f"RGB Bridge Error: {e}")
            return

        # 3. Perform Inference
        # In a real pipeline, filter results for class 0 (Person) 
        results = self.model(cv_image, verbose=False)
        
        # Generate an empty black canvas for the mask
        mask_canvas = np.zeros(cv_image.shape[:2], dtype=np.uint8)

        if results[0].masks is not None:
            # Extract individual pixel polygons
            for mask_data in results[0].masks.xy:
                polygon = np.array(mask_data, dtype=np.int32)
                # Fill the specific detected body region with white (255)
                cv2.fillPoly(mask_canvas, [polygon], 255)

        # 4. (Optional) Extract real 3D depth of the segmented body part
        if self.latest_depth_frame is not None:
            # Mask out the depth matrix to only keep the target body area
            segmented_depth = cv2.bitwise_and(self.latest_depth_frame, self.latest_depth_frame, mask=mask_canvas)
            mean_distance_mm = np.mean(segmented_depth[segmented_depth > 0])
            self.get_logger().info(f"Target body region is approx {mean_distance_mm:.2f} mm away.")

        # 5. Publish mask back to ROS 2 ecosystem
        try:
            mask_msg = self.bridge.cv2_to_imgmsg(mask_canvas, encoding='mono8')
            self.mask_pub.publish(mask_msg)
        except CvBridgeError as e:
            self.get_logger().error(f"Outbound Bridge Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = BodySegmentationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

