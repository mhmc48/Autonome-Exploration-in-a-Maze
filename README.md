# Task Overview:
- **AprilTag Detection and Publishing their Pose and ID** 
- **Autonomous Drive of Robot in a Maze**

### Participant
- **Muhammad Hassan Manzar**
  - ID: 3295974

### Demonstration video

![](https://git.fh-aachen.de/mm1682s/ro-iii/-/raw/main/Demonstration_video.mp4)
### Start of Task

```bash
ros2 launch robot_bringup robot.launch.yaml
ros2 launch my_robot_slam localization.launch.yaml
ros2 launch my_robot_navigation robot_nav.launch.py
```


## 1. AprilTag Detection

This task is handled by a launch file, named "track.launch.yaml" from "marker_pose_publisher" Package.

This ROS 2 launch file configures and launches two main nodes: "apriltag_node" from the "apriltag_ros package", which uses a YAML config file frim cfg directory and remaps topics, and "marker_pose_pub.py".

The family of Tags, that needs to be detected, must be configured before, in yaml file of the config(cfg) directory. e.g, 16h5 or Standard41h12

Detected Tag´s Pose and ID will be Published over these topics
_** '/detected_marker_id'
  , '/detected_marker_pose'**_

Run the following command to start AprilTag detection:
```bash
ros2 launch tag_detection tag_detection.launch.py
```
#### Launch file 
```yaml
launch:
- arg:
    name: device
    default: "0"

- node_container:
    pkg: rclcpp_components
    exec: component_container
    name: apriltag_container
    namespace: ""
    composable_node:
    - pkg: image_proc
      plugin: image_proc::RectifyNode
      name: rectify
      namespace: camera
      remap:
      - from: image
        to: image_raw
      extra_arg:
      - name: use_intra_process_comms
        value: "True"

    - pkg: apriltag_ros
      plugin: AprilTagNode
      name: apriltag
      namespace: apriltag
      remap:
      - from: /apriltag/image_rect
        to: /camera/image_rect
      - from: /apriltag/camera_info
        to: /camera/camera_info
      param:
      - from: $(find-pkg-share marker_pose_publisher)/cfg/tags_41h12.yaml #change the tag_family here
      extra_arg:
      - name: use_intra_process_comms
        value: "True"
- node:
    pkg: marker_pose_publisher
    exec: marker_pose_pub
    name: marker_pose_pub
    output: screen
```

#### marker_pose_pub.py Node
The marker_pose_pub.py node subscribes to AprilTag detection data, tracks and filters stable detections, and publishes each tag's ID and pose. It also keeps a count of unique detected markers, publishing this information on dedicated ROS 2 topics.

```python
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


```
## 2. Autonomous Drive

This task is accomplished by running "auto_explorer.py" node from "autonomous_exploration" Package.

The node operates in a loop, continuously checking for obstacles and detecting unique markers (tags). It employs a reactive navigation strategy where it moves forward until it detects an obstacle and then takes appropriate actions such as rotating or moving backward. The goal is to explore the environment while keeping track of detected unique tags, stopping when a predefined number is reached.

To run the node, use:
```bash
ros2 run autonomous_exploration auto_explorer.py
```
#### Node
```python
from random import random
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32

distance_from_wall = 0.65  # Reduced further for narrow spaces
max_unique_tags = 6  # Stop when 6 unique tags are detected
backward_speed = -0.15  # Slower backward movement to prevent getting stuck
rotation_time = 1.5  # Increase rotation time when stuck

class Subscriber(Node):
    def __init__(self):
        super().__init__('subscriber')
        self.subscription = self.create_subscription(LaserScan, 'scan', self.listener_callback, 10)
        self.subscription
        self.ranges = [0.0] * 180
        self.forward_distance = 1000.0
        self.left_forward_distance = 1000.0
        self.right_forward_distance = 1000.0
        self.left_distance = 1000.0
        self.back_distance = 1000.0
        self.right_distance = 1000.0

    def listener_callback(self, msg):
        # Update distances from the laser scan data
        self.forward_distance = msg.ranges[0]
        self.left_distance = msg.ranges[90]
        self.back_distance = msg.ranges[180]
        self.right_distance = msg.ranges[270]
        self.left_forward_distance = msg.ranges[45]
        self.right_forward_distance = msg.ranges[315]


class TagCountSubscriber(Node):
    def __init__(self):
        super().__init__('tag_count_subscriber')
        self.subscription = self.create_subscription(Int32, '/total_unique_markers', self.listener_callback, 10)
        self.total_unique_markers = 0

    def listener_callback(self, msg):
        self.total_unique_markers = msg.data
        self.get_logger().info(f'Total unique markers detected: {self.total_unique_markers}')


class Publisher(Node):
    def __init__(self):
        super().__init__('publisher')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)


def reset_commands(command):
    command.linear.x = 0.0
    command.linear.y = 0.0
    command.linear.z = 0.0
    command.angular.x = 0.0
    command.angular.y = 0.0
    command.angular.z = 0.0
    return command


def check_ranges(subscriber):
    rclpy.spin_once(subscriber)
    readings = [subscriber.forward_distance, subscriber.left_forward_distance, subscriber.right_forward_distance]
    min_value = min(readings)
    
    if subscriber.forward_distance < distance_from_wall:  # Close to a wall in front
        subscriber.get_logger().info("Obstacle detected in front.")
        return False, min_value
    else:
        # Allow movement forward if no close obstacles on sides or front
        if (subscriber.right_forward_distance > distance_from_wall and
                subscriber.left_forward_distance > distance_from_wall):
            return True, min_value  # Safe to go forward
        else:
            # Favor forward movement unless side distances are extremely narrow
            return True, min_value if min_value > distance_from_wall * 0.7 else False, min_value


def go_forward_until_obstacle(subscriber, publisher, command):
    command = reset_commands(command)

    while check_ranges(subscriber)[0]:  # While obstacles are not close, go forward
        rclpy.spin_once(subscriber)
        min_distance = check_ranges(subscriber)[1]

        # Decrease speed as the robot gets closer to an obstacle
        if min_distance > distance_from_wall:
            speed = min_distance / 15  # Adjust this factor to control the speed
        else:
            speed = min_distance / 15  # Minimum speed near obstacles

        # Set speed limits
        speed = max(0.1, min(speed, 0.8))  # Lower limit to prevent stopping, upper limit for maximum speed

        command.linear.x = speed
        publisher.get_logger().info('Going forward at %s m/s.' % round(speed, 2))
        publisher.publisher_.publish(command)

    # Stop the robot when an obstacle is detected
    command = reset_commands(command)
    publisher.publisher_.publish(command)

    # Handle the detected obstacle
    handle_collision(subscriber, publisher, command)


def handle_collision(subscriber, publisher, command):
    """
    Handles robot's behavior after collision: stop, rotate, or move backward based on available space.
    """
    publisher.get_logger().info("Obstacle detected. Evaluating escape options...")

    # Stop for 1.5 seconds
    publisher.get_logger().info("Stopping for 1.5 seconds...")
    time.sleep(1.5)

    # Evaluate spaces to decide best action
    if subscriber.back_distance < distance_from_wall:
        # If both front and back are blocked, rotate until a clear path is found
        publisher.get_logger().info("Front and back blocked. Rotating to find a clear path...")
        rotate_until_clear(subscriber, publisher, command)
    elif subscriber.forward_distance < distance_from_wall:
        # If front is blocked but back is clear, move backward slightly
        publisher.get_logger().info("Front blocked, moving backward...")
        command.linear.x = backward_speed
        publisher.publisher_.publish(command)
        time.sleep(1.0)  # Move backward for 1 second
        rotate_randomly(publisher, command, rotate_time=rotation_time)
    else:
        # Rotate randomly if no clear forward or backward path
        publisher.get_logger().info("Rotating to avoid obstacle...")
        rotate_randomly(publisher, command, rotate_time=rotation_time)


def rotate_randomly(publisher, command, rotate_time=2.0):
    """
    Rotates the robot randomly left or right.
    """
    command = reset_commands(command)
    # Random rotation direction
    rotation_direction = random() > 0.5  # Rotate left or right randomly
    command.angular.z = 1.0 if rotation_direction else -1.0  # Set angular speed

    # Rotate for a specified amount of time
    publisher.publisher_.publish(command)
    time.sleep(rotate_time)  # Rotate for the duration

    # Stop rotation
    command = reset_commands(command)
    publisher.publisher_.publish(command)


def rotate_until_clear(subscriber, publisher, command):
    command = reset_commands(command)
    rclpy.spin_once(subscriber)

    # Rotate to the side with more space
    if subscriber.left_forward_distance < subscriber.right_forward_distance:  # if the robot has the wall to its left
        while subscriber.left_forward_distance < distance_from_wall or subscriber.forward_distance < distance_from_wall:
            rclpy.spin_once(subscriber)
            command.angular.z = -1.0  # Rotate right
            publisher.publisher_.publish(command)
            publisher.get_logger().info("Rotating right...")
    else:
        while subscriber.right_forward_distance < distance_from_wall or subscriber.forward_distance < distance_from_wall:
            rclpy.spin_once(subscriber)
            command.angular.z = 1.0  # Rotate left
            publisher.publisher_.publish(command)
            publisher.get_logger().info("Rotating left...")

    subscriber.get_logger().info("Clear path found.")
    command = reset_commands(command)
    publisher.publisher_.publish(command)


def main(args=None):
    rclpy.init(args=args)

    subscriber = Subscriber()
    publisher = Publisher()
    tag_count_subscriber = TagCountSubscriber()  # Subscribe to the tag count
    command = Twist()

    while True:
        rclpy.spin_once(tag_count_subscriber)
        
        # Stop exploration when the required number of unique tags is detected
        if tag_count_subscriber.total_unique_markers >= max_unique_tags:
            publisher.get_logger().info("Maximum number of tags detected. Stopping exploration.")
            break

        go_forward_until_obstacle(subscriber, publisher, command)
        rotate_until_clear(subscriber, publisher, command)

    # Stop the robot and shut down nodes
    command = reset_commands(command)
    publisher.publisher_.publish(command)
    
    subscriber.destroy_node()
    publisher.destroy_node()
    tag_count_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


```
### auto_explorer.py Overview

- Dynamic Obstacle Detection: Uses laser scanner data to dynamically avoid obstacles based on distance thresholds.

- Reactive Behavior: Implements behavior to navigate by moving forward, stopping, and rotating based on real-time feedback from sensors.

- Tag Tracking: Keeps track of unique tags detected in the environment, facilitating exploratory behavior.

- Safety Measures: Includes mechanisms to reduce speed as it approaches obstacles, ensuring smooth and safe navigation.

