import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, NavSatFix
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import math
import numpy as np
from agri_drone_vision.map_generator import GeoMapLogger

class PestDetectorNode(Node):
    def __init__(self):
        super().__init__('pest_detector_node')
        
        # Initialize CvBridge for ROS to OpenCV conversions
        self.cv_bridge = CvBridge()
        
        # Load the custom YOLOv8-obb model
        self.model = YOLO('yolov8n-obb.pt')
        
        # Initialize GeoJSON map logger
        self.map_logger = GeoMapLogger(filename='agri_drone_map.geojson', save_interval=5)
        
        # Cache for the latest GPS coordinates from MAVROS
        self.latest_gps = None
        
        # 1. Subscriber for the live video feed
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        # 2. Subscriber for the real-time drone GPS coordinates
        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.gps_callback,
            10
        )
        
        self.get_logger().info('PestDetectorNode initialized. Awaiting camera and GPS feeds...')

    def gps_callback(self, msg):
        """
        Callback triggered whenever a new GPS message is received.
        Saves the latitude, longitude, and altitude of the drone.
        """
        self.latest_gps = {
            'latitude': msg.latitude,
            'longitude': msg.longitude,
            'altitude': msg.altitude
        }

    def calculate_target_gps(self, drone_lat, drone_lon, drone_alt, pixel_x, pixel_y, image_w, image_h):
        """
        Estimates the real-world GPS coordinates of a detected target using a basic pinhole model.
        Assumes the camera is looking straight down (pitch = -90).
        """
        # Assume a standard camera Field of View (60 deg horizontal, 45 deg vertical)
        fov_h_rad = math.radians(60.0)
        fov_v_rad = math.radians(45.0)
        
        # Prevent division by zero or errors when sitting on the ground
        if drone_alt <= 0.1:
            return drone_lat, drone_lon
            
        # Ground footprint dimensions in meters
        ground_w_meters = 2 * drone_alt * math.tan(fov_h_rad / 2)
        ground_h_meters = 2 * drone_alt * math.tan(fov_v_rad / 2)
        
        # Meters per pixel
        meters_per_pixel_x = ground_w_meters / image_w
        meters_per_pixel_y = ground_h_meters / image_h
        
        # Pixel offset from center (assuming drone heading is North for simplest math)
        # +x is East, +y is South in typical image coords
        offset_x_m = (pixel_x - (image_w / 2.0)) * meters_per_pixel_x
        offset_y_m = -(pixel_y - (image_h / 2.0)) * meters_per_pixel_y  # negative because +y is down in image
        
        # Earth radius in meters
        R = 6378137.0
        
        # Convert meter offset to degree offset
        d_lat = math.degrees(offset_y_m / R)
        d_lon = math.degrees(offset_x_m / (R * math.cos(math.radians(drone_lat))))
        
        return drone_lat + d_lat, drone_lon + d_lon

    def image_callback(self, msg):
        """
        Callback triggered whenever a new camera frame is received.
        Converts the image for YOLOv8-obb processing.
        """
        try:
            # Convert the ROS Image message to an OpenCV BGR array
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Run YOLOv8-obb inference
            results = self.model(cv_image, verbose=False)
            
            valid_detections = []
            
            for result in results:
                if result.obb is not None:
                    # Iterate over each oriented bounding box detected
                    for i in range(len(result.obb)):
                        conf = float(result.obb.conf[i])
                        
                        # Filter out detections below 0.65 confidence
                        if conf < 0.65:
                            continue
                            
                        # Extract class name (e.g., 'weed', 'disease')
                        cls_id = int(result.obb.cls[i])
                        cls_name = self.model.names[cls_id]
                        
                        # Extract the 4 corner points of the rotated bounding box
                        obb_coords = result.obb.xyxyxyxy[i].cpu().numpy()
                        
                        # Calculate the center pixel of the OBB
                        center_x = np.mean(obb_coords[:, 0])
                        center_y = np.mean(obb_coords[:, 1])
                        
                        target_lat, target_lon = None, None
                        
                        # Geotag 'weed' and 'disease' detections if we have a GPS lock
                        if self.latest_gps and cls_name in ['weed', 'disease']:
                            h, w = cv_image.shape[:2]
                            target_lat, target_lon = self.calculate_target_gps(
                                self.latest_gps['latitude'],
                                self.latest_gps['longitude'],
                                self.latest_gps['altitude'],
                                center_x, center_y, w, h
                            )
                            
                            # Log to GeoJSON file
                            if target_lat and target_lon:
                                self.map_logger.add_target(target_lat, target_lon, cls_name)
                        
                        valid_detections.append({
                            'class': cls_name,
                            'confidence': conf,
                            'coords': obb_coords,
                            'target_lat': target_lat,
                            'target_lon': target_lon
                        })
            
            # Print a debug log mapping the frame to the current GPS location
            if self.latest_gps:
                self.get_logger().info(f"Lat: {self.latest_gps['latitude']:.5f}, Lon: {self.latest_gps['longitude']:.5f} | Found {len(valid_detections)} high-confidence targets")
                for det in valid_detections:
                    if det['target_lat'] and det['target_lon']:
                        self.get_logger().info(f" -> [GEOTAGGED] {det['class']} (Conf: {det['confidence']:.2f}) mapped at Lat: {det['target_lat']:.6f}, Lon: {det['target_lon']:.6f}")
                    else:
                        self.get_logger().info(f" -> [TARGET] {det['class']} (Conf: {det['confidence']:.2f}) | OBB: {det['coords'].astype(int).tolist()}")
            else:
                self.get_logger().info(f"Processing frame (Awaiting GPS lock...) | Found {len(valid_detections)} targets")
                
        except Exception as e:
            self.get_logger().error(f"Failed to convert ROS image to OpenCV format: {e}")

def main(args=None):
    rclpy.init(args=args)
    
    # Instantiate and spin the node
    pest_detector = PestDetectorNode()
    
    try:
        rclpy.spin(pest_detector)
    except KeyboardInterrupt:
        pest_detector.get_logger().info("Shutting down PestDetectorNode...")
    finally:
        pest_detector.map_logger.save_to_disk()
        pest_detector.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
