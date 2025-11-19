import rclpy

from rclpy.node import Node

from sensor_msgs.msg import LaserScan

from geometry_msgs.msg import Twist

from rclpy.qos import QoSProfile, qos_profile_sensor_data

import math

 

class Locomotion(Node):

    def __init__(self):

        super().__init__('turtlebot3_locomotion')

       

        # Subscribe to LaserScan data

        self.subscription = self.create_subscription(

            LaserScan,

            '/scan',

            self.scan_callback,

            qos_profile_sensor_data)

       

        qos = QoSProfile(depth=10)

        self.pub = self.create_publisher(Twist, '/cmd_vel', qos)

       

        # Wall following parameters

        self.desired_distance = 0.8  # Desired distance from right wall (meters)

        self.forward_speed = 0.15    # Base forward speed

        self.max_angular_speed = 1.0 # Maximum turning speed

       

        # Safety parameters

        self.obstacle_distance = 0.7  # Stop distance for front obstacles

       

        self.subscription  # prevent unused variable warning

   

    def create_twist_msg(self, x, z):

        t = Twist()

        t.linear.x = x

        t.angular.z = z

        return t

   

    def log_message(self, msg):

        self.get_logger().info(str(msg))

   

    def get_range_at_angle(self, ranges, angle_deg, angle_min, angle_increment):

        """Get range reading at a specific angle in degrees"""

        angle_rad = math.radians(angle_deg)

        index = int((angle_rad - angle_min) / angle_increment)

        if 0 <= index < len(ranges):

            r = ranges[index]

            # Filter out invalid readings

            if math.isinf(r) or math.isnan(r) or r < 0.12:

                return float('inf')

            return r

        return float('inf')

   

    def get_min_range_in_sector(self, ranges, start_deg, end_deg, angle_min, angle_increment):

        """Get minimum range in a sector defined by start and end angles"""

        min_range = float('inf')

        for angle in range(start_deg, end_deg + 1, 2):  # Sample every 2 degrees

            r = self.get_range_at_angle(ranges, angle, angle_min, angle_increment)

            if r < min_range:

                min_range = r

        return min_range

   

    def scan_callback(self, msg):

        ranges = msg.ranges

        angle_min = msg.angle_min

        angle_increment = msg.angle_increment

       

        # Get distances in key directions (0° = front, 90° = left, -90° = right)

        front_dist = self.get_min_range_in_sector(ranges, -30, 30, angle_min, angle_increment)

        right_front_dist = self.get_min_range_in_sector(ranges, -45, 45, angle_min, angle_increment)

        right_dist = self.get_min_range_in_sector(ranges, -90, 90, angle_min, angle_increment)

        right_back_dist = self.get_range_at_angle(ranges, -135, angle_min, angle_increment)

       

        # Calculate wall following behavior

        linear_vel = 0.0

        angular_vel = 0.0

        state = ""

       

        # Priority 1: Avoid front obstacles

        if front_dist < self.obstacle_distance:

            # Obstacle in front - turn left sharply

            linear_vel = 0.0

            angular_vel = 0.8

            state = "OBSTACLE AHEAD - Turning left"

       

        # Priority 2: No wall detected on right - turn right to find wall

        elif right_dist > 2.0 and right_front_dist > 2.0:

            linear_vel = self.forward_speed * 0.7

            # angular_vel = -0.3  # Turn right to find wall

            state = "NO WALL - Searching right"

       

        # Priority 3: Wall following with proportional control

        else:

            # Calculate error from desired distance

            error = right_dist - self.desired_distance

           

            # Proportional controller for smooth wall following

            Kp = 2.0  # Proportional gain

            angular_vel = Kp * error

           

            # Clamp angular velocity

            angular_vel = max(-self.max_angular_speed, min(self.max_angular_speed, angular_vel))

           

            # Adjust forward speed based on turning (slow down when turning sharp)

            turn_factor = 1.0 - abs(angular_vel) / self.max_angular_speed * 0.5

            linear_vel = self.forward_speed * turn_factor

           

            # Add extra steering if getting too close to wall

            if right_front_dist < 0.5:

                angular_vel += 0.3  # Turn left more

                state = f"TOO CLOSE - Steering away (R:{right_dist:.2f}m)"

            else:

                state = f"FOLLOWING - Right:{right_dist:.2f}m Error:{error:.2f}m"

       

        # Publish velocity command

        twist = self.create_twist_msg(linear_vel, angular_vel)

        self.pub.publish(twist)

        self.log_message(state)

 

def main(args=None):

    rclpy.init(args=args)

    tb3_locomotion = Locomotion()

    rclpy.spin(tb3_locomotion)

    tb3_locomotion.destroy_node()

    rclpy.shutdown()

 

if __name__ == '__main__':

    main()