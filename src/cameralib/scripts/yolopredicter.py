from pathlib import Path
from ultralytics import YOLO
import cv2
import numpy as np
import rclpy
import os
import csv

from rclpy import qos
from rclpy.node import Node
from meca_control_for_phantom_scans.src.cameralib.src_camera import listener_node as ln
from sensor_msgs.msg import CameraInfo
import image_geometry
from cv_bridge import CvBridge

#this order is important for starting a node
rclpy.init()
camera = ln.Camerainteraction()
#making folder for actually putting images in 
save_directory = os.path.expanduser(
    "~/meca_project/meca_control_for_phantom_scans/src/cameralib/yolo_stuff/model_training_images"
)

camera_info_received = False
#need to add this in to class as i didnt realise i needed the camera's infor for where the lense was to get proper 3d co ords
def camera_info_callback(msg):
    global camera_info_received

    camera_model.fromCameraInfo(msg)
    camera_info_received = True

camera_info_sub = camera.create_subscription(
                CameraInfo,
                '/camera/camera/color/camera_info',
                camera_info_callback,
                10
            )

bridge = CvBridge()
camera_model = image_geometry.PinholeCameraModel()
os.makedirs(save_directory, exist_ok=True)

print("Streaming started. Press 's' to save images, 'q' to quit.")

print("Registered all topics for image streaming.")


img_counter = 0
model = YOLO("/home/benhyslop/meca_project/meca_control_for_phantom_scans/src/cameralib/yolo_stuff/runs_seg/phantom_stomach-4/weights/best.pt")  # load a custom model

with open(os.path.join(save_directory, f"3d_point_datav1.csv"), mode='w', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(["description"])
    writer.writerow(["use this data for testing arm movements and path planning"])
    writer.writerow(["additionally try to set up 3d model animations with this combined with kinematic python script"])

file.close()
try:
    while True:
        # Wait for a coherent pair of frames: depth and color        #
        #spin will keep asking the node for updates basically
        rclpy.spin_once(camera, timeout_sec=0.5) 
        
        depth_frame = camera.get_latest_image("alignedDepthColor")
        color_frame = camera.get_latest_image("colorStream")
        if depth_frame is None or color_frame is None:
            continue

        results = model(color_frame)  # predict on an image

        for result in results:
            xy = result.masks.xy  # mask polygons in pixel coordinates
            xyn = result.masks.xyn  # normalized mask polygons
            masks = result.masks.data  # binary masks, shape (N,H,W), dtype torch.uint8
            #allows me to now grab names and correlate to the polygons it detects based on class
            for i, cls_id in enumerate(result.boxes.cls):
                class_name = result.names[int(cls_id)]

        # Apply colormap on depth image (image must be converted to 8-bit per pixel first)
        depth_colormap = cv2.applyColorMap(
            cv2.convertScaleAbs(depth_frame, alpha=0.03), cv2.COLORMAP_JET
        )
        # Stack both images horizontally for visualization
        images = np.hstack((results[0].plot(), depth_colormap))
        result = results[0]
        if result.masks is not None and len(result.masks) > 0:
            xy = result.masks.xy
            xyn = result.masks.xyn
            #masks[0] = body, masks[1] = stomach

            for cls_id in result.boxes.cls:
                class_name = result.names[int(cls_id)]

                for i, polygon in enumerate(xy):
                    print(f"Polygon {i}: {polygon}")
                    print(f'Segment {i} has {len(polygon)} points:')

                    for point in polygon:
                        x, y = point
                        z = depth_frame[int(y), int(x)] / 1000.0  # uint16 mm -> m
                        if z == 0:
                            continue
                        print(f'  X: {x}, Y: {y},Z: {z}')
                        
                        print(f'  Z (depth): {z}')
                        ray = camera_model.project_pixel_to_3d_ray((x, y))

                        x_3d = ray[0] * z
                        y_3d = ray[1] * z
                        z_3d = ray[2] * z # Equal to depth_z
                        print(f'  3D Coordinates: X: {x_3d}, Y: {y_3d}, Z: {z_3d}')
                        #remember to change v number also do above
                        with open(os.path.join(save_directory, f"3d_point_datav1.csv"), mode='a', newline='') as file:
                            writer = csv.writer(file)
                            writer.writerow([x_3d, y_3d, z_3d])
                        file.close()
                        print("Saved 3D coordinates to CSV file.")
                        cv2.imshow("RealSense (Color | Depth)", images)

                        key = cv2.waitKey(1) & 0xFF
                        if key == ord("q"):
                            break


        pointcloud = camera.func_data['pointscloud'].get('latest_pointcloud')
        print("results in xy:", xy)
        #bit of a mess the now, getting data of where phantom model is with respect to camera but not getting specific points of interest yet, just the whole point cloud
        #print(pointcloud)

        #print("Point cloud dimensions:",
        #camera.func_data['pointscloud'].get('width'),
        #camera.func_data['pointscloud'].get('height'))

        # keeping the stacking for visualization reason only, doesnt need to be included to the saving file later on for training the yolo model
       
        
finally:
    # Stop streaming and close windows
    #proper way of doing it
    camera.destroy_node()
    cv2.destroyAllWindows()

    if rclpy.ok():
        rclpy.shutdown()
# Access the results
