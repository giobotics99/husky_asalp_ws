import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, CompressedImage
from salp_msgs.msg import SemanticGrid
from nav_msgs.msg import OccupancyGrid
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import os
import sys

# message_filters for synchronization
import message_filters
from sensor_msgs_py import point_cloud2

try:
    from ultralytics import YOLO
    IMPORT_SUCCESS = True
except ImportError as e:
    IMPORT_SUCCESS = False
    IMPORT_ERROR = str(e)

import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import Pose
from std_msgs.msg import Header
from sensor_msgs.msg import PointField

class YOLOSegmentationNode(Node):
    def __init__(self):
        super().__init__('yolo_segmentation_node')
        self.bridge = CvBridge()
        
        # Declare parameters
        self.declare_parameter('model_name', 'yolo11n-seg.pt')
        self.declare_parameter('confidence_threshold', 0.25)
        self.declare_parameter('grid_resolution', 0.05)
        self.declare_parameter('grid_width', 100)  # 100 × 0.05 = 5 metri
        self.declare_parameter('grid_height', 100)
        self.declare_parameter('image_topic', '/a300_00062/oak_d_pro_w_front/image_color/compressed')
        self.declare_parameter('pointcloud_topic', '/a300_00062/sensors/camera_0/pointcloud')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('sensor_frame', 'camera_0_link')
        
        model_name = self.get_parameter('model_name').get_parameter_value().string_value
        self.confidence_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.res = self.get_parameter('grid_resolution').get_parameter_value().double_value
        self.width = self.get_parameter('grid_width').get_parameter_value().integer_value
        self.height = self.get_parameter('grid_height').get_parameter_value().integer_value
        self.image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.pc_topic = self.get_parameter('pointcloud_topic').get_parameter_value().string_value
        self.robot_frame = self.get_parameter('robot_frame').get_parameter_value().string_value
        self.sensor_frame = self.get_parameter('sensor_frame').get_parameter_value().string_value

        if not IMPORT_SUCCESS:
            self.get_logger().error(f"Failed to import Ultralytics: {IMPORT_ERROR}")
            return

        # Setup model
        self.get_logger().info(f"Loading YOLO model: {model_name}")
        try:
            self.model = YOLO(model_name) # Load YOLO model
            self.get_logger().info("YOLO model loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to load model: {str(e)}")
            self.model = None

        # TF2 Setup 
        # Buffer TF to ask for transforms synchronized
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Synchronized Subscriptions
        self.get_logger().info(f"Subscribing to image topic: {self.image_topic}")
        self.get_logger().info(f"Subscribing to pointcloud topic: {self.pc_topic}")
        
        self.bgr_sub = message_filters.Subscriber(self, CompressedImage, self.image_topic)
        self.pc_sub = message_filters.Subscriber(self, PointCloud2, self.pc_topic)
        
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.bgr_sub, self.pc_sub],
            queue_size=10,
            slop=0.5
        )
        self.ts.registerCallback(self.sync_callback)
        
        # Publishers
        self.semantic_grid_pub = self.create_publisher(SemanticGrid, 'perception/semantic_grid', 10) #for planner
        self.segmented_image_pub = self.create_publisher(Image, 'perception/segmented_image', 10)
        self.cost_image_pub = self.create_publisher(Image, 'perception/cost_image', 10)
        self.cost_cloud_pub = self.create_publisher(PointCloud2, 'perception/cost_cloud', 10)
        self.occupancy_grid_pub = self.create_publisher(OccupancyGrid, 'perception/occupancy_grid', 10) #for NAV2 direct compatibility
        
        # Custom Cost Map Configuration
        # High value (100) -> Red in Heatmap / Lethal in Costmap
        # Low value (e.g. 30) -> Blue/Black in Heatmap / Traversable in Costmap
        self.class_costs = {}
        
        # Default low cost for any detected object
        for i in range(81):
            self.class_costs[i] = 30.0 
            
        # Specific overrides
        self.class_costs[0] = 100.0  # Person -> Red/High Danger
        self.class_costs[6] = 20.0   # Train -> Blue/Low Cost
        self.class_costs[56] = 20.0  # Chair -> Blue/Low Cost
        
        self.frame_count = 0
        self.get_logger().info("YOLO Segmentation Node initialized.")

    def sync_callback(self, bgr_msg, pc_msg): #qui succede tutto
        if self.model is None:
            return

        start_time = time.time()
        
        # Convert BGR image
        cv_image = self.bridge.compressed_imgmsg_to_cv2(bgr_msg, desired_encoding='bgr8') #da ros a cv2
        
        # Inference
        results = self.model(cv_image, conf=self.confidence_threshold, verbose=False)
        result = results[0]
        
        if result.masks is None:
            self.publish_empty_grid(bgr_msg.header.stamp)
            return

        # Get instances info
        masks = result.masks.data.cpu().numpy() # (N, H, W) una maschera binaria per istanza
        classes = result.boxes.cls.cpu().numpy().astype(int) #class ID per ogni mask
        
        # Determine actual pointcloud dimensions
        pc_h = pc_msg.height
        pc_w = pc_msg.width
        img_h, img_w = cv_image.shape[:2]
        
        if pc_h == 1:
            # Unorganized pointcloud: try to map to image dimensions if possible
            if pc_w == img_h * img_w:
                pc_h, pc_w = img_h, img_w
            else:
                self.get_logger().error(f"Cannot map unorganized pointcloud (size {pc_w}) to image ({img_w}x{img_h})")
                return

        # Resize masks to match the pointcloud resolution
        if masks.shape[1] != pc_h or masks.shape[2] != pc_w:
            resized_masks = []
            for m in masks:
                resized_masks.append(cv2.resize(m, (pc_w, pc_h), interpolation=cv2.INTER_NEAREST))
            masks = np.array(resized_masks) if len(masks) > 0 else np.zeros((0, pc_h, pc_w))

        # Get TF from sensor to robot frame
        try:
            trans = self.tf_buffer.lookup_transform(self.robot_frame, self.sensor_frame, rclpy.time.Time()) #tutto viene portato nel frame del robot
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warning(f"TF lookup failed from {self.sensor_frame} to {self.robot_frame}: {str(e)}")
            return

        # Create Semantic Grid
        grid = SemanticGrid()
        grid.header.stamp = pc_msg.header.stamp
        grid.header.frame_id = self.robot_frame
        grid.resolution = float(self.res)
        grid.width = self.width
        grid.height = self.height
        
        # Origin centered on robot in base_footprint
        grid.origin = Pose()
        grid.origin.position.x = -self.width * self.res / 2.0
        grid.origin.position.y = -self.height * self.res / 2.0
        
        costs = np.zeros((self.width, self.height), dtype=np.float32)

        # Pointcloud conversion
        # Robust parsing to handle different point steps (e.g., from Oak-D vs TOF)
        x_offset = next((f.offset for f in pc_msg.fields if f.name == 'x'), -1)
        y_offset = next((f.offset for f in pc_msg.fields if f.name == 'y'), -1)
        z_offset = next((f.offset for f in pc_msg.fields if f.name == 'z'), -1)

        if x_offset == -1 or y_offset == -1 or z_offset == -1:
            self.get_logger().error("Pointcloud missing x, y, or z fields")
            return

        point_step = pc_msg.point_step
        num_points = len(pc_msg.data) // point_step
        
        pc_data_uint8 = np.frombuffer(pc_msg.data, dtype=np.uint8)
        x_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=x_offset, strides=(point_step,))
        y_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=y_offset, strides=(point_step,))
        z_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=z_offset, strides=(point_step,))
        
        pc_array_raw = np.column_stack((x_data, y_data, z_data))
        
        # Reshape to 2D organized structure matching mask dimensions
        try:
            pc_array = pc_array_raw.reshape((pc_h, pc_w, 3))
        except ValueError as e:
            self.get_logger().error(f"Shape mismatch when reshaping point cloud to {pc_w}x{pc_h}")
            return

        # Rotation and translation from TF (ruoti, trasli e passi da camera tf a robot tf)
        rot = trans.transform.rotation
        q = [rot.x, rot.y, rot.z, rot.w]
        t = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z])
        R = self.quat_to_rot(q)

        # For each mask, project points to map
        for i in range(len(masks)):
            mask = masks[i]
            cls = classes[i]
            cost = self.class_costs.get(cls, 10.0)
            
            # Find points in mask
            mask_indices = np.where(mask > 0.5)
            points_camera = pc_array[mask_indices] # (M, 3)
            
            # Filter NaNs
            valid_mask = ~np.isnan(points_camera).any(axis=1)
            points_camera = points_camera[valid_mask]
            
            if len(points_camera) == 0:
                continue

            # Transform points to local frame
            points_local = (R @ points_camera.T).T + t
            
            # Project to grid (x,y,z) -> (colonna, riga) [cella(i,j)]
            grid_x = ((points_local[:, 0] - grid.origin.position.x) / self.res).astype(int)
            grid_y = ((points_local[:, 1] - grid.origin.position.y) / self.res).astype(int)
            
            # Filter points outside grid
            valid_grid = (grid_x >= 0) & (grid_x < self.width) & (grid_y >= 0) & (grid_y < self.height)
            gx = grid_x[valid_grid]
            gy = grid_y[valid_grid]
            
            costs[gx, gy] = np.maximum(costs[gx, gy], cost) # fusione dei costi. Se più oggetti colpiscono stessa cella vince il più pericoloso

        grid.costs = costs.flatten().tolist()
        self.semantic_grid_pub.publish(grid)
        
        # --- 1. Publish Segmented Image ---
        # Plot masks and labels on cv_image
        annotated_image = result.plot()
        segmented_msg = self.bridge.cv2_to_imgmsg(annotated_image, encoding='bgr8')
        segmented_msg.header = bgr_msg.header
        self.segmented_image_pub.publish(segmented_msg)
        
        # --- 2. Publish Cost Image ---
        # Create a visual representation of costs (map [0, 100] to [0, 255])
        # We'll use a heatmap for better visibility
        cost_img_normalized = (costs / 100.0 * 255).astype(np.uint8)
        cost_heatmap = cv2.applyColorMap(cost_img_normalized, cv2.COLORMAP_JET)
        cost_img_msg = self.bridge.cv2_to_imgmsg(cost_heatmap, encoding='bgr8')
        cost_img_msg.header = bgr_msg.header
        self.cost_image_pub.publish(cost_img_msg)
        
        # --- 3. Publish Cost-Enriched Point Cloud ---
        self.publish_cost_cloud(pc_msg, masks, classes)

        # --- 4. Publish Occupancy Grid ---
        self.publish_occupancy_grid(costs, pc_msg.header.stamp)
        
        self.frame_count += 1
        if self.frame_count % 30 == 0:
            fps = 1.0 / (time.time() - start_time)
            self.get_logger().info(f"Processed frame in {time.time() - start_time:.3f}s (FPS: {fps:.2f})")
            # Calcolo FPS grezzo basato sul tempo di un singolo frame.
            # Non è media mobile, ma sufficiente per monitoring.

    def publish_cost_cloud(self, pc_msg, masks, classes):
        # We will create a point cloud where 'intensity' is the cost.
        x_offset = next((f.offset for f in pc_msg.fields if f.name == 'x'), -1)
        y_offset = next((f.offset for f in pc_msg.fields if f.name == 'y'), -1)
        z_offset = next((f.offset for f in pc_msg.fields if f.name == 'z'), -1)

        if x_offset == -1 or y_offset == -1 or z_offset == -1:
            return

        point_step = pc_msg.point_step
        num_points = len(pc_msg.data) // point_step
        
        pc_data_uint8 = np.frombuffer(pc_msg.data, dtype=np.uint8)
        x_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=x_offset, strides=(point_step,))
        y_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=y_offset, strides=(point_step,))
        z_data = np.ndarray(shape=(num_points,), dtype=np.float32, buffer=pc_data_uint8, offset=z_offset, strides=(point_step,))
        
        pc_array_raw = np.column_stack((x_data, y_data, z_data))

        pc_h, pc_w = pc_msg.height, pc_msg.width
        if pc_h == 1:
            if pc_w == masks.shape[1] * masks.shape[2]:
                pc_h, pc_w = masks.shape[1], masks.shape[2]
                
        try:
            pc_array = pc_array_raw.reshape((pc_h, pc_w, 3))
        except ValueError:
            return
        
        # Create cost array matching the image resolution
        point_costs = np.zeros((masks.shape[1], masks.shape[2]), dtype=np.float32) #matrice 2D dei costi per punto
        
        for i in range(len(masks)): #iterazione su ogni istanza semantica YOLO
            mask = masks[i]
            cls = classes[i]
            cost = self.class_costs.get(cls, 10.0)
            point_costs[mask > 0.5] = np.maximum(point_costs[mask > 0.5], cost) #fusione dei costi. Se più oggetti colpiscono stessa cella vince il più pericoloso (stessa logica di safety della griglia 2D)
            
        # Optimization: Use numpy to filter NaNs and stack costs
        valid_mask = ~np.isnan(pc_array).any(axis=2)
        valid_points = pc_array[valid_mask]
        valid_costs = point_costs[valid_mask]
        #Ottieni due array 1D coerenti:
        # - punti 3D validi
        # - costo associato a ciascun punto
        
        points = np.hstack((valid_points, valid_costs.reshape(-1, 1))) #concatenazione orizzontale (x,y,z,intensity) formato standard per PointCloud semantiche
        
        header = pc_msg.header
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        
        cost_cloud_msg = point_cloud2.create_cloud(header, fields, points) #creazione msg PointCloud2
        self.cost_cloud_pub.publish(cost_cloud_msg)

    def publish_empty_grid(self, stamp): #evita buchi temporali nel planner
        grid = SemanticGrid()
        grid.header.stamp = stamp.to_msg() if hasattr(stamp, 'to_msg') else stamp
        grid.header.frame_id = self.robot_frame
        grid.resolution = float(self.res)
        grid.width = self.width
        grid.height = self.height
        grid.origin = Pose()
        grid.origin.position.x = -self.width * self.res / 2.0
        grid.origin.position.y = -self.height * self.res / 2.0
        grid.costs = [0.0] * (self.width * self.height) #inizializza costi a 0 (tutto libero, nessun rischio)
        self.semantic_grid_pub.publish(grid)

    def publish_occupancy_grid(self, costs, stamp): #traduce la SemanticGrid float in una OccupancyGrid int8 NAV2-compatible
        occ = OccupancyGrid()
        occ.header.stamp = stamp
        occ.header.frame_id = self.robot_frame
        
        occ.info.resolution = float(self.res)
        occ.info.width = self.width
        occ.info.height = self.height
        
        # Origin is top-left of the grid, but OccupancyGrid origin is bottom-left.
        # However, our grid construction logic seems to be:
        # grid_x = (x - origin_x) / res
        # So origin matches the grid's origin.
        occ.info.origin = Pose()
        occ.info.origin.position.x = -self.width * self.res / 2.0 #posizione iniziale grid deve essere coerente con proiezione precedente
        occ.info.origin.position.y = -self.height * self.res / 2.0
        occ.info.origin.position.z = 0.0
        
        # Convert costs (0-100 float) to int8 [0, 100]. -1 is unknown.
        # Our costs are 0 for free, higher for obstacles.
        # We can map them directly.
        
        # Flatten and cast
        # Note: OccupancyGrid data is row-major (y then x? actually it's (y*width + x))
        # Our costs array is [width, height], so we need to be careful with layout.
        # In sync_callback: costs[gx, gy] = ...
        # gx is index in width (x-axis), gy is index in height (y-axis).
        # Flattening 'F' (Fortran style, column-major) might be needed if we stick to [w, h]
        # Or just transpose it before flattening C-style.
        # Let's check typical Map convention: index = y * width + x
        # Our array is costs[x, y].
        # So we want to iterate y then x.
        # costs.T is [height, width] -> [y, x]. Flattening this C-style gives y*width + x.
        
        occ_data = costs.T.flatten().astype(np.int8) #questa riga evita una mappa ruotata di 90°
        
        # Clip to ensure valid range [0, 100] (ignoring -1 usage for now as we initialize to 0)
        occ_data = np.clip(occ_data, 0, 100)
        
        occ.data = occ_data.tolist()
        self.occupancy_grid_pub.publish(occ)

    def quat_to_rot(self, q): #questa funzione converte una quaternione in una matrice di rotazione
        x, y, z, w = q
        return np.array([
            [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y]
        ])

def main(args=None):
    rclpy.init(args=args)
    node = YOLOSegmentationNode()
    if rclpy.ok():
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


# Questo blocco di codice fa tre cose distinte:
# 1. Debug semantico 3D (cost_cloud)
# 2. Fallback robusto (publish_empty_grid)
# 3. Interfaccia diretta con NAV2 (OccupancyGrid)
#
# Il planner non sa nulla di YOLO, vede solo:
# una mappa locale con costi coerenti nel frame del robot
