import cv2
import numpy as np
import rclpy
import os

from rclpy import qos
from rclpy.node import Node
from src_camera import listener_node as ln

#this order is important for starting a node
rclpy.init()
camera = ln.Camerainteraction()
#making folder for actually putting images in 
save_directory = os.path.expanduser(
    "~/meca_project/Testing/cameralib/model_training_images"
)

os.makedirs(save_directory, exist_ok=True)

print("Streaming started. Press 's' to save images, 'q' to quit.")

print("Registered all topics for image streaming.")


img_counter = 0

try:
    while True:
        # Wait for a coherent pair of frames: depth and color        #
        #spin will keep asking the node for updates basically
        rclpy.spin_once(camera, timeout_sec=0.5) 
        depth_frame = camera.get_latest_image("depthStream")
        color_frame = camera.get_latest_image("colorStream")

        if depth_frame is None or color_frame is None:
            continue

        # Apply colormap on depth image (image must be converted to 8-bit per pixel first)
        depth_colormap = cv2.applyColorMap(
            cv2.convertScaleAbs(depth_frame, alpha=0.03), cv2.COLORMAP_JET
        )
        # Stack both images horizontally for visualization
        images = np.hstack((color_frame, depth_colormap))

        # keeping the stacking for visualization reason only, doesnt need to be included to the saving file later on for training the yolo model
        cv2.imshow("RealSense (Color | Depth)", images)
        key = cv2.waitKey(1)

        # Press 's' to save the current frames
        if key & 0xFF == ord("s"):
            # Save regular RGB/BGR color image
            cv2.imwrite(f"{save_directory}/color_{img_counter}.jpg", color_frame)

            print(f"Saved snapshot set #{img_counter}")
            img_counter += 1

        # Press 'q' to break the loop
        elif key & 0xFF == ord("q"):
            break

finally:
    # Stop streaming and close windows
    #proper way of doing it
    camera.destroy_node()
    cv2.destroyAllWindows()

    if rclpy.ok():
        rclpy.shutdown()