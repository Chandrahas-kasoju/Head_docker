#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
from sensor_msgs.msg import Image, CameraInfo
from sensor_msgs.msg import PointCloud2
from cv_bridge import CvBridge
import tf2_ros
import numpy as np
from image_geometry import PinholeCameraModel
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import Header
from vision_msgs.msg import BoundingBox2D, Pose2D, Point2D
from tf2_ros import TransformException




class PersonDetect(Node):

    def __init__(self):
        super().__init__("person_detect")
        # self.subscription = self.create_subscription(
        #     Image,
        #     '/hospibot/image_raw',  # The topic to subscribe to
        #     self.image_callback,
        #     10)
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/hospibot/camera_info',  # Adjust this to your camera info topic
            self.camera_info_callback,
            10)
        
        # self.det_pub = self.create_publisher(
        #     Image , "/person_detect/bb_image", 10)
        # self.camera_info_pub = self.create_publisher(
        #     CameraInfo, '/person_detect/camera_info', 10)
        
        self.bridge = CvBridge()
        
        self.mask_sub = self.create_subscription(
            Image, 
            '/hospibot/pose_mask',
            self.mask_callback,
            10)
        
        self.point_cloud_sub = self.create_subscription(
            PointCloud2,
            '/radar_vitals/points',
            self.point_cloud_callback,
            10)
        self.filtered_cloud_pub = self.create_publisher(
            PointCloud2,
            '/person_detect/filtered_points',  # The topic to publish filtered points
            10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.camera_model = None
        #self.model = YOLO('yolov8n.pt')  # Load the YOLO model
        #self.bridge = CvBridge()
        self.current_image = None
        self.camera_info = None
        self.point_cloud = None
        self.current_mask = None
        # radar_vitals keeps static objects in the cloud: walls, furniture and fixed
        # reflections all show up as points, and some of them fall inside the mask.
        # A person is therefore only picked up once the radar sees them move, and is
        # then followed at their distance, where points without velocity count too.
        self.declare_parameter('min_radar_range_m', 0.5)   # Closer points are the robot itself
        self.declare_parameter('moving_speed_mps', 0.05)   # Above this a point counts as moving
        self.declare_parameter('follow_gate_m', 0.5)       # Points this close to the person's depth belong to them
        self.declare_parameter('hold_time_s', 3.0)         # Repeat the last points this long without new ones
        self.declare_parameter('person_switch_frac', 0.25) # Mask jump (share of image width) that means a new person
        self.person_depth = None
        self.person_points = None
        self.person_time = None
        #self.timer= self.create_timer(0.04, self.detect_person)
        
    def mask_callback(self, msg):
        """
        Callback function to receive the pose mask image.
        """
        self.current_mask = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        # The mask belongs to the person the head follows. If it jumps across the
        # picture, that is someone else: forget the old person's distance so their
        # radar points are not carried over to the new person.
        ys, xs = np.nonzero(self.current_mask)
        if xs.size == 0:
            return
        center = (xs.mean(), ys.mean())
        last = getattr(self, 'mask_center', None)
        if last is not None and np.hypot(center[0] - last[0], center[1] - last[1]) > \
                self.get_parameter('person_switch_frac').value * self.current_mask.shape[1]:
            self.person_depth = self.person_points = self.person_time = None
        self.mask_center = center

    def quaternion_to_rotation_matrix(self, q):
        """
        Converts a quaternion into a 3x3 rotation matrix.
        """
        x, y, z, w = q
        x2, y2, z2 = x*x, y*y, z*z
        xy, xz, yz = x*y, x*z, y*z
        wx, wy, wz = w*x, w*y, w*z

        return np.array([
            [1 - 2*y2 - 2*z2,   2*xy - 2*wz,     2*xz + 2*wy],
            [2*xy + 2*wz,       1 - 2*x2 - 2*z2, 2*yz - 2*wx],
            [2*xz - 2*wy,       2*yz + 2*wx,     1 - 2*x2 - 2*y2]
        ])

    def camera_info_callback(self, msg):
        """
        Callback function to store camera info.
        """
        self.camera_info = msg
        if self.camera_model is None:
           self.camera_model = PinholeCameraModel()
           self.camera_model.fromCameraInfo(msg)
           self.get_logger().info('Camera model initialized.')

    def image_callback(self, msg):
        """
        Callback function to process incoming images.
        """
        self.current_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        

    def follow_person(self, points, speeds):
        """Pick the person's points out of the radar points inside the mask.

        points: (N, 3) in the camera frame, speeds: (N,) radial speed in m/s.
        Returns the points to publish, possibly the previous ones, or None.
        """
        now = self.get_clock().now().nanoseconds / 1e9
        gate = self.get_parameter('follow_gate_m').value
        moving = np.abs(speeds) > self.get_parameter('moving_speed_mps').value
        tracked = self.person_time is not None and \
            now - self.person_time <= self.get_parameter('hold_time_s').value
        if not tracked:
            self.person_depth = None

        chosen = None
        if moving.any():
            # Moving points are the person. Take the nearest group of them.
            nearest = points[moving][:, 2].min()
            chosen = points[np.abs(points[:, 2] - nearest) <= gate]
        elif self.person_depth is not None:
            # Nothing moves: keep the points at the distance where the person was
            near = np.abs(points[:, 2] - self.person_depth) <= gate
            if near.any():
                chosen = points[near]

        if chosen is not None:
            self.person_depth = float(np.median(chosen[:, 2]))
            self.person_points = chosen
            self.person_time = now
            return chosen
        return self.person_points if tracked else None

    def point_cloud_callback(self, msg):
        """
        Callback function to process incoming point clouds.
        """
        if self.camera_model is None:
            self.get_logger().warn("Camera model not yet initialized. Skipping point cloud.", throttle_duration_sec=5)
            return
        if self.current_mask is None:
            self.get_logger().warn("Pose mask not yet received. Skipping point cloud.", throttle_duration_sec=5)
            return
        self.point_cloud = msg
        points_inside_bbox = []
        try:
            transform_stamped = self.tf_buffer.lookup_transform(
                'thermal_camera_link',  # Target frame
                self.point_cloud.header.frame_id,  # Source frame (from the cloud's header)
                rclpy.time.Time()
            )

            # Read only the x, y, and z fields into a (N, 3) NumPy array
            # This directly fixes the IndexError
            xyz_points = pc2.read_points_numpy(
                self.point_cloud,
                field_names=("x", "y", "z", "velocity"),
                skip_nans=True
            )
            speeds = xyz_points[:, 3]
            xyz_points = xyz_points[:, :3]

            if xyz_points.size == 0:
                self.get_logger().info("Received empty point cloud.")
                return

            # Get rotation and translation from the transform
            q = transform_stamped.transform.rotation
            t = transform_stamped.transform.translation
            
            rotation_matrix = self.quaternion_to_rotation_matrix([q.x, q.y, q.z, q.w])
            translation_vector = np.array([t.x, t.y, t.z])

            # Apply the transformation: R * p + t
            transformed_points = np.dot(xyz_points, rotation_matrix.T) + translation_vector

            # Create a temporary PointCloud2 message for the transformed points
            # This is needed so we can iterate over it in the next step
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'thermal_camera_link'
            
            # Use a helper function that specifically creates an XYZ cloud
            transformed_cloud_msg = pc2.create_cloud_xyz32(header, transformed_points)
            #self.get_logger().info('Point cloud transformed to camera frame.')

        except (TransformException) as e:
            self.get_logger().error(f'Could not transform point cloud: {e}')
            return
        
        mask_h, mask_w = self.current_mask.shape
        
        # Drop reflections from the robot itself, using the range in the radar frame
        min_range = self.get_parameter('min_radar_range_m').value
        far_enough = np.linalg.norm(xyz_points, axis=1) > min_range

        # Now, project the transformed points to the image plane
        inside = []
        for i in np.flatnonzero(far_enough):
            point = transformed_points[i]
            if point[2] <= 0:
                continue  # Behind the camera
            u, v = self.camera_model.project3dToPixel(point)

            u_int = int(round(u))
            v_int = int(round(v))

            # Check if point falls inside the image dimensions
            if 0 <= u_int < mask_w and 0 <= v_int < mask_h:
                # Check if the pixel on the mask is white (>0)
                if self.current_mask[v_int, u_int] > 0:
                    inside.append(i)

        person = self.follow_person(transformed_points[inside], speeds[inside])
        points_inside_bbox = [] if person is None else person.tolist()

        # Publish the filtered points if any were found
        if points_inside_bbox:
            # The header is already in the correct camera frame
            filtered_cloud_msg = pc2.create_cloud_xyz32(header, points_inside_bbox)
            self.filtered_cloud_pub.publish(filtered_cloud_msg)
            self.get_logger().info(f"Published {len(points_inside_bbox)} points inside the person mask.")
            
            # Clear the mask so we don't reuse stale data if detection drops
            self.current_mask = None

        


    
        
def main(args=None):
    rclpy.init(args=args)

    person_detect = PersonDetect()

    try:
        rclpy.spin(person_detect)
    except KeyboardInterrupt:
        pass

    person_detect.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
