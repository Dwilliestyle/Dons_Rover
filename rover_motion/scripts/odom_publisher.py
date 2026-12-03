#!/usr/bin/env python3
"""
odom_publisher.py — wheel + gyro odometry for UGV Rover (6-wheel skid steer)

Position distance comes from the wheel encoders.
Heading comes from one of two sources (param use_imu_heading):

  False -> wheel encoders (slips badly in turns on a skid steer)
  True  -> integrated raw gyro z from /imu/data_raw, bias-corrected

Gyro heading details:
  - On startup the robot must sit still for gyro_calibration_time seconds
    while the gyro bias is measured. Until then, wheel heading is used.
  - Whenever the wheels are not turning, the gyro is NOT integrated
    (robot can't be rotating), and the bias estimate is slowly refined.
    This stops heading drift while parked and tracks temperature drift.

Note: this reads /imu/data_raw directly, NOT Madgwick's /imu/data, so the
magnetometer never touches the heading.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdomPublisher(Node):
    def __init__(self):
        super().__init__('odom_publisher')

        # Declare parameters
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_footprint_frame', 'base_footprint')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('pub_odom_tf', True)
        self.declare_parameter('wheel_separation', 0.1778)  # meters - track width
        self.declare_parameter('publish_rate', 10.0)        # Hz
        self.declare_parameter('use_imu_heading', False)    # True = integrated gyro heading
        self.declare_parameter('imu_topic', 'imu/data_raw')
        self.declare_parameter('gyro_calibration_time', 2.0)  # s, robot must be still
        self.declare_parameter('gyro_bias_alpha', 0.005)      # bias refinement rate at rest
        self.declare_parameter('wheel_motion_hold', 0.3)      # s, treat as moving this long after last encoder change

        # Get parameters
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_footprint_frame = self.get_parameter('base_footprint_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.pub_odom_tf = self.get_parameter('pub_odom_tf').get_parameter_value().bool_value
        self.wheel_separation = self.get_parameter('wheel_separation').get_parameter_value().double_value
        publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.use_imu_heading = self.get_parameter('use_imu_heading').get_parameter_value().bool_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.gyro_calibration_time = self.get_parameter('gyro_calibration_time').get_parameter_value().double_value
        self.gyro_bias_alpha = self.get_parameter('gyro_bias_alpha').get_parameter_value().double_value
        self.wheel_motion_hold = self.get_parameter('wheel_motion_hold').get_parameter_value().double_value

        # Log loaded parameters
        self.get_logger().info('Odometry Publisher Parameters:')
        self.get_logger().info(f'  Odom frame: {self.odom_frame}')
        self.get_logger().info(f'  Base footprint frame: {self.base_footprint_frame}')
        self.get_logger().info(f'  Base frame: {self.base_frame}')
        self.get_logger().info(f'  Publish TF: {self.pub_odom_tf}')
        self.get_logger().info(f'  Wheel separation: {self.wheel_separation}m')
        self.get_logger().info(f'  Publish rate: {publish_rate}Hz')
        self.get_logger().info(f'  Use IMU (gyro) heading: {self.use_imu_heading}')
        if self.use_imu_heading:
            self.get_logger().info(f'  IMU topic: {imu_topic}')
            self.get_logger().info(
                f'  Gyro calibration: keep robot STILL for {self.gyro_calibration_time}s')

        # Pose / velocity state
        self.x_pos = 0.0
        self.y_pos = 0.0
        self.yaw = 0.0
        self.odom_yaw = 0.0

        self.vx = 0.0
        self.vw = 0.0

        # Encoder state
        self.pre_odl = 0.0
        self.pre_odr = 0.0
        self.init_odl = 0.0
        self.init_odr = 0.0
        self.is_initialized = False
        self.last_time = self.get_clock().now()
        self.last_wheel_motion_time = None

        # Gyro state
        self.gyro_bias = 0.0
        self.gyro_calibrated = False
        self.calib_sum = 0.0
        self.calib_count = 0
        self.calib_start_ns = None
        self.last_imu_ns = None
        self.gyro_yaw = 0.0
        self.gyro_rate = 0.0

        # Covariance matrices for odometry
        # Used when robot is moving
        self.ODOM_POSE_COVARIANCE = [
            1e-3, 0, 0, 0, 0, 0,
            0, 1e-3, 0, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e3
        ]

        self.ODOM_TWIST_COVARIANCE = [
            1e-3, 0, 0, 0, 0, 0,
            0, 1e-3, 0, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e3
        ]

        # Used when robot is stationary
        self.ODOM_POSE_COVARIANCE2 = [
            1e-9, 0, 0, 0, 0, 0,
            0, 1e-3, 1e-9, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e-9
        ]

        self.ODOM_TWIST_COVARIANCE2 = [
            1e-9, 0, 0, 0, 0, 0,
            0, 1e-3, 1e-9, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e-9
        ]

        # Create transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Create subscriptions
        if self.use_imu_heading:
            self.imu_sub = self.create_subscription(
                Imu,
                imu_topic,
                self.imu_callback,
                qos_profile_sensor_data
            )

        self.odom_raw_sub = self.create_subscription(
            Float32MultiArray,
            'odom/odom_raw',
            self.odom_raw_callback,
            50
        )

        # Create publisher
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)

        # Create timer to publish odometry
        timer_period = 1.0 / publish_rate
        self.timer = self.create_timer(timer_period, self.publish_odom)

        self.get_logger().info('Odometry publisher node started')

    # -------------------------------------------------------------------------
    def wheels_moving(self):
        """True if the encoders changed within the last wheel_motion_hold seconds."""
        if self.last_wheel_motion_time is None:
            return False
        elapsed = (self.get_clock().now() - self.last_wheel_motion_time).nanoseconds / 1e9
        return elapsed < self.wheel_motion_hold

    def imu_callback(self, msg):
        """Integrate bias-corrected gyro z into gyro_yaw."""
        gz = msg.angular_velocity.z
        t_ns = Time.from_msg(msg.header.stamp).nanoseconds

        # --- Startup bias calibration (robot must be still) ---
        if not self.gyro_calibrated:
            if self.wheels_moving():
                # Robot moved during calibration - start over
                if self.calib_count > 0:
                    self.get_logger().warn('Robot moved during gyro calibration - restarting')
                self.calib_sum = 0.0
                self.calib_count = 0
                self.calib_start_ns = None
                return

            if self.calib_start_ns is None:
                self.calib_start_ns = t_ns
            self.calib_sum += gz
            self.calib_count += 1

            if (t_ns - self.calib_start_ns) / 1e9 >= self.gyro_calibration_time \
                    and self.calib_count >= 10:
                self.gyro_bias = self.calib_sum / self.calib_count
                self.gyro_calibrated = True
                self.gyro_yaw = self.yaw  # start from current heading, no jump
                self.last_imu_ns = t_ns
                self.get_logger().info(
                    f'Gyro calibrated: bias = {self.gyro_bias:.5f} rad/s '
                    f'({math.degrees(self.gyro_bias):.2f} deg/s) '
                    f'from {self.calib_count} samples')
            return

        # --- Normal operation ---
        if self.last_imu_ns is None:
            self.last_imu_ns = t_ns
            return
        dt = (t_ns - self.last_imu_ns) / 1e9
        self.last_imu_ns = t_ns
        if dt <= 0.0 or dt > 0.5:
            return  # duplicate stamp or gap - skip

        if not self.wheels_moving():
            # Robot can't be rotating with wheels stopped: refine bias, don't integrate
            self.gyro_bias += self.gyro_bias_alpha * (gz - self.gyro_bias)
            self.gyro_rate = 0.0
            return

        self.gyro_rate = gz - self.gyro_bias
        self.gyro_yaw = wrap_angle(self.gyro_yaw + self.gyro_rate * dt)

    def odom_raw_callback(self, msg):
        """Handle raw odometry data from wheel encoders"""
        current_time = self.get_clock().now()

        # Get current encoder readings
        now_odl = msg.data[0]  # Left wheel encoder
        now_odr = msg.data[1]  # Right wheel encoder

        # Initialize on first reading
        if not self.is_initialized:
            self.init_odl = now_odl
            self.init_odr = now_odr
            self.is_initialized = True
            self.last_time = current_time
            return

        # Remove initial offset
        now_odl -= self.init_odl
        now_odr -= self.init_odr

        # Calculate time difference
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        if dt == 0:
            return

        # Distance traveled by each wheel since last update
        dleft = now_odl - self.pre_odl
        dright = now_odr - self.pre_odr
        self.pre_odl = now_odl
        self.pre_odr = now_odr

        if dleft != 0.0 or dright != 0.0:
            self.last_wheel_motion_time = current_time

        # Wheel-based motion
        dxy_ave = (dright + dleft) / 2.0
        dth_wheel = (dright - dleft) / self.wheel_separation
        self.odom_yaw = wrap_angle(self.odom_yaw + dth_wheel)

        # Choose heading source
        if self.use_imu_heading and self.gyro_calibrated:
            new_yaw = self.gyro_yaw
            self.vw = self.gyro_rate
        else:
            new_yaw = wrap_angle(self.yaw + dth_wheel)
            self.vw = dth_wheel / dt

        self.vx = dxy_ave / dt

        # Integrate position using the midpoint heading of this step
        dth = wrap_angle(new_yaw - self.yaw)
        mid_yaw = self.yaw + dth / 2.0
        if dxy_ave != 0.0:
            self.x_pos += math.cos(mid_yaw) * dxy_ave
            self.y_pos += math.sin(mid_yaw) * dxy_ave

        self.yaw = new_yaw

    def publish_odom(self):
        """Publish odometry message and optionally transform"""
        current_time = self.get_clock().now()

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_footprint_frame

        odom.pose.pose.position.x = self.x_pos
        odom.pose.pose.position.y = self.y_pos
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.vw

        if self.vx == 0 and self.vw == 0:
            odom.pose.covariance = self.ODOM_POSE_COVARIANCE2
            odom.twist.covariance = self.ODOM_TWIST_COVARIANCE2
        else:
            odom.pose.covariance = self.ODOM_POSE_COVARIANCE
            odom.twist.covariance = self.ODOM_TWIST_COVARIANCE

        self.odom_pub.publish(odom)

        if self.pub_odom_tf:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_footprint_frame
            t.transform.translation.x = self.x_pos
            t.transform.translation.y = self.y_pos
            t.transform.translation.z = 0.0
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = math.sin(self.yaw / 2.0)
            t.transform.rotation.w = math.cos(self.yaw / 2.0)
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    odom_publisher = OdomPublisher()
    try:
        rclpy.spin(odom_publisher)
    except KeyboardInterrupt:
        pass
    finally:
        odom_publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()