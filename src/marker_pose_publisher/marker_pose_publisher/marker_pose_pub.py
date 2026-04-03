import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from geometry_msgs.msg import Pose
from apriltag_msgs.msg import AprilTagDetectionArray

class MarkerPosePublisher(Node):
    def __init__(self):
        super().__init__('marker_pose_publisher')

        # Subscribe to the /apriltag/detections topic
        self.subscription = self.create_subscription(
            AprilTagDetectionArray,
            '/apriltag/detections',
            self.apriltag_callback,
            10
        )

        # Publishers for marker ID, pose, and total unique count
        self.id_publisher = self.create_publisher(Int32, '/detected_marker_id', 10)
        self.pose_publisher = self.create_publisher(Pose, '/detected_marker_pose', 10)
        self.count_publisher = self.create_publisher(Int32, '/total_unique_markers', 10)

        # Store unique marker IDs
        self.unique_ids = set()

        # Dictionary to track consecutive detections of each tag
        self.detected_counts = {}

        # Minimum consecutive frames for detection stability
        self.stability_threshold = 3

    def apriltag_callback(self, msg: AprilTagDetectionArray):
        # Iterate through the detected AprilTags
        current_detections = set()
        for detection in msg.detections:
            marker_id = detection.id

            # Log the marker ID
            self.get_logger().info(f'Detected marker ID: {marker_id}')

            # Track how many times this tag ID has been detected consecutively
            if marker_id in self.detected_counts:
                self.detected_counts[marker_id] += 1
            else:
                self.detected_counts[marker_id] = 1

            # Only add to unique IDs if the tag has been detected for enough consecutive frames
            if self.detected_counts[marker_id] >= self.stability_threshold:
                # Add the marker ID to the set of unique IDs
                self.unique_ids.add(marker_id)

                # Extract and publish pose
                pose_msg = Pose()
                pose_msg.position.x = detection.centre.x
                pose_msg.position.y = detection.centre.y
                pose_msg.position.z = 0.0  # Assuming we don't have depth information

                # Assuming no orientation data for now (fill as needed)
                pose_msg.orientation.x = 0.0
                pose_msg.orientation.y = 0.0
                pose_msg.orientation.z = 0.0
                pose_msg.orientation.w = 1.0

                # Publish the marker ID
                id_msg = Int32()
                id_msg.data = marker_id
                self.id_publisher.publish(id_msg)

                # Publish the marker pose
                self.pose_publisher.publish(pose_msg)

            # Keep track of all current detections
            current_detections.add(marker_id)

        # Reset detection counts for tags that were not seen in this frame
        for marker_id in list(self.detected_counts.keys()):
            if marker_id not in current_detections:
                self.detected_counts[marker_id] = 0

        # Publish the total number of unique markers detected
        total_unique_msg = Int32()
        total_unique_msg.data = len(self.unique_ids)
        self.count_publisher.publish(total_unique_msg)

        # Log the total unique count
        self.get_logger().info(f'Total unique markers detected: {len(self.unique_ids)}')


def main(args=None):
    rclpy.init(args=args)
    node = MarkerPosePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
