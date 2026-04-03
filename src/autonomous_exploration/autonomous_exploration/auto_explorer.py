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
