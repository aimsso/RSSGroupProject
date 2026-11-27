import math
import numpy as np
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry


def wrap_angle(angle):
    return (angle + np.pi) % (2*np.pi) - np.pi


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w*q.z + q.x*q.y),
        1.0 - 2.0 * (q.y*q.y + q.z*q.z)
    )


class KalmanFilter(Node):

    def __init__(self):
        super().__init__('kalman_filter')

        self.declare_parameter('student_name', 'student')
        self.declare_parameter('level', 'beng')

        self.level = self.get_parameter('level').value

        # Robot state: [x, y, theta]
        self.x = np.zeros((3, 1))

        # State covariance
        self.P = np.eye(3)

        # TODO:
        # Tune process noise covariance Q.
        self.Q = np.diag([0.02, 0.02, 0.01])

        # TODO:
        # Tune GPS measurement covariance.
        self.R_gps = np.diag([0.25, 0.25])

        # TODO MSc:
        # Tune noisy odometry measurement covariance.
        self.R_odom = np.diag([1.0, 1.0, 0.4])

        self.v = 0.0
        self.omega = 0.0

        self.gps_measurement = None
        self.odom_measurement = None

        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        self.create_subscription(
            PoseStamped,
            '/gps',
            self.gps_callback,
            10
        )

        if self.level == 'msc':
            self.create_subscription(
                Odometry,
                '/odom1',
                self.odom_callback,
                10
            )

        self.publisher = self.create_publisher(
            Odometry,
            '/kalman/odom',
            10
        )

        self.previous_time = None

        self.create_timer(0.1, self.update_kalman)

        self.get_logger().info(
            f'Kalman template started: {self.level}'
        )

    def cmd_callback(self, msg):
        self.v = float(msg.linear.x)
        self.omega = float(msg.angular.z)

    def gps_callback(self, msg):
        self.gps_measurement = np.array([
            [msg.pose.position.x],
            [msg.pose.position.y]
        ])

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        self.odom_measurement = np.array([
            [p.x],
            [p.y],
            [yaw_from_quaternion(q)]
        ])

    def update_kalman(self):
        """
        Main Kalman filter loop.

        BEng:
            Prediction from cmd_vel.
            Correction using GPS.

        MSc:
            Prediction from cmd_vel.
            Correction using GPS and odom1.
        """

        now = self.get_clock().now()

        if self.previous_time is None:
            self.previous_time = now
            return

        dt = (
            now - self.previous_time
        ).nanoseconds * 1e-9

        self.previous_time = now

        if dt <= 0.0 or dt > 1.0:
            return

        # ====================================
        # 1. PREDICTION
        # ====================================

        # TODO:
        #
        # Use differential-drive kinematics.
        #
        # x_next = x + v*cos(theta)*dt
        # y_next = y + v*sin(theta)*dt
        # theta_next = theta + omega*dt
        #
        # Calculate predicted state x_pred.
        #
        # Calculate motion Jacobian F.
        #
        # Calculate predicted covariance P_pred.

        x_next = self.x[0] + self.v* math.cos(self.x[2]) * dt
        y_next = self.x[1] + self.v* math.sin(self.x[2])* dt
        theta_next =  self.x[2] + self.v * self.omega*dt

        jacobian_matrix = np.array([[1,0,-self.v* math.sin(theta_next)*dt], [0,1,self.v*math.cos(theta_next)*dt],[0,0,1]])

        x_pred = np.array([x_next, y_next, theta_next])
        P_pred = jacobian_matrix@self.P@np.transpose(jacobian_matrix) + self.Q

        if x_pred is None or P_pred is None:
            raise NotImplementedError(
                'Complete the Kalman prediction step'
            )

        self.x = x_pred
        self.P = P_pred

        # ====================================
        # 2. GPS CORRECTION
        # ====================================

        if self.gps_measurement is not None:

            z_gps = self.gps_measurement.copy()

            # Consume each GPS measurement once.
            self.gps_measurement = None

            # TODO:
            #
            # Define GPS measurement matrix H.
            #
            # Calculate innovation.
            # Calculate innovation covariance.
            # Calculate Kalman gain.
            #
            # Correct self.x and self.P.
            H = np.array([[1,0,0], [0,1,0]])
            K = self.P@np.transpose(H)@np.linalg.inv(H@self.P@np.transpose(H) + self.R_gps)
            self.x = self.x + K@(z_gps - (H@self.x))
            self.P = (np.identity(3) - K@H)@self.P

        # ====================================
        # 3. MSc: ODOMETRY CORRECTION
        # ====================================

        if (
            self.level == 'msc'
            and self.odom_measurement is not None
        ):

            z_odom = self.odom_measurement.copy()
            self.odom_measurement = None

            # TODO MSc:
            #
            # Correct using noisy odometry:
            # x, y, theta.
            #
            # Remember to normalise angular
            # innovations.

            # Correct self.x and self.P.
            H = np.array([[1,0,0], [0,1,0], [0,0,1]])
            K = self.P@np.transpose(H)@np.linalg.inv(H@self.P@np.transpose(H) + self.R_odom)
            norm_inovation = z_odom - (H@self.x)
            norm_inovation[2] =wrap_angle(norm_inovation[2])
            self.x = self.x + K@(norm_inovation)
            self.P = (np.identity(3) - K@H)@self.P
        self.publish_estimate()

    def publish_estimate(self):
        msg = Odometry()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link_kalman'

        msg.pose.pose.position.x = float(self.x[0, 0])
        msg.pose.pose.position.y = float(self.x[1, 0])

        theta = float(self.x[2, 0])

        msg.pose.pose.orientation.z = math.sin(theta / 2)
        msg.pose.pose.orientation.w = math.cos(theta / 2)

        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = KalmanFilter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
