# Wheel bridge: the EP's motor controllers and wheel encoders (instructor
# infrastructure -- students do not edit this, and should not need to read it).
#
#   /cmd_wheels  (std_msgs/Float64MultiArray, data = [fl, fr, rl, rr],
#                 wheel angular speeds in rad/s)
#         |  clamp to the motor limit, first-order motor lag
#         v
#   wheel angular speeds  omega_i
#         |                                   |
#         |  encoders: + noise, integrated    |  ground contact: the TRUE
#         v                                   v  (hidden) wheel radii, mecanum
#   /joint_states (position [rad],         forward kinematics, lateral slip
#                  velocity [rad/s])          |
#                                             v
#                                /sim/body_cmd_vel (Twist) -> Gazebo planar_move
#
# The hidden imperfections (true radii that differ from the nominal 0.05 m,
# mecanum rollers losing some speed when strafing or rotating) are what makes
# wheel odometry drift, as it does on the real robot.
#
# If no /cmd_wheels arrives for `cmd_timeout` seconds, the wheels are stopped.

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ["front_left_wheel_joint", "front_right_wheel_joint",
          "rear_left_wheel_joint", "rear_right_wheel_joint"]


class WheelBridge(Node):
    def __init__(self):
        super().__init__("wheel_bridge",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])

        self.declare_parameter("wheel_radius", 0.05)          # nominal radius [m]
        self.declare_parameter("half_length_sum", 0.20)       # lx + ly [m]
        self.declare_parameter("max_wheel_speed", 20.0)        # motor limit [rad/s]
        self.declare_parameter("motor_time_constant", 0.08)   # [s]
        self.declare_parameter("cmd_timeout", 0.5)            # [s]
        self.declare_parameter("rate", 50.0)                  # [Hz]
        # --- hidden imperfections ------------------------------------------
        self.declare_parameter("radius_scale", [1.01, 0.99, 1.0, 1.02])  # true r / nominal r
        self.declare_parameter("lateral_efficiency", 0.92)    # vy actually achieved / ideal
        self.declare_parameter("rotation_efficiency", 0.97)   # w actually achieved / ideal
        self.declare_parameter("encoder_noise_std", 0.05)     # [rad/s]

        g = lambda n: self.get_parameter(n).value
        self.r = g("wheel_radius")
        self.L = g("half_length_sum")
        self.max_wheel_rate = g("max_wheel_speed")
        self.tau = g("motor_time_constant")
        self.timeout = g("cmd_timeout")
        self.r_true = self.r * np.array(g("radius_scale"), dtype=float)
        self.eff = np.array([1.0, g("lateral_efficiency"), g("rotation_efficiency")])
        self.noise = g("encoder_noise_std")

        self.cmd = np.zeros(4)            # commanded wheel angular speed [rad/s]
        self.omega = np.zeros(4)          # actual wheel angular speed [rad/s]
        self.enc_pos = np.zeros(4)        # encoder angle [rad]
        self.last_cmd_time = None
        self.last_t = None
        self.rng = np.random.default_rng()

        self.create_subscription(Float64MultiArray, "/cmd_wheels", self.cmd_cb, 10)
        self.twist_pub = self.create_publisher(Twist, "/sim/body_cmd_vel", 10)
        self.enc_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(1.0 / g("rate"), self.step)
        self.get_logger().info("wheel bridge ready: /cmd_wheels -> robot, encoders -> /joint_states")

    # ------------------------------------------------------------------ cmd
    def cmd_cb(self, msg: Float64MultiArray):
        if len(msg.data) != 4:
            self.get_logger().error(f"/cmd_wheels needs 4 values [fl, fr, rl, rr], got {len(msg.data)}",
                                    throttle_duration_sec=2.0)
            return
        wheel_rates = np.asarray(msg.data, dtype=float)
        if not np.all(np.isfinite(wheel_rates)):
            self.get_logger().error("/cmd_wheels contains NaN/inf", throttle_duration_sec=2.0)
            return
        self.cmd = np.clip(wheel_rates, -self.max_wheel_rate, self.max_wheel_rate)
        self.last_cmd_time = self.get_clock().now()

    def body_twist(self, v):
        """True mecanum forward kinematics (wheel ground speeds -> body twist)."""
        fl, fr, rl, rr = v
        vx = (fl + fr + rl + rr) / 4.0
        vy = (-fl + fr + rl - rr) / 4.0
        w = (-fl + fr - rl + rr) / (4.0 * self.L)
        return np.array([vx, vy, w]) * self.eff

    # ----------------------------------------------------------------- step
    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.last_t is None or t <= self.last_t:
            self.last_t = t
            return
        dt = min(t - self.last_t, 0.1)
        self.last_t = t

        if self.last_cmd_time is not None and \
                (now - self.last_cmd_time).nanoseconds * 1e-9 > self.timeout:
            if np.any(self.cmd != 0.0):
                self.get_logger().warn("no /cmd_wheels for a while -> stopping wheels")
            self.cmd[:] = 0.0
            self.last_cmd_time = None

        # motors
        self.omega += (self.cmd - self.omega) * min(1.0, dt / self.tau)

        # ground contact -> body motion
        vx, vy, w = self.body_twist(self.r_true * self.omega)
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = float(vx), float(vy), float(w)
        self.twist_pub.publish(tw)

        # encoders
        meas = self.omega + self.rng.normal(0.0, self.noise, 4)
        self.enc_pos += meas * dt
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = JOINTS
        js.position = self.enc_pos.tolist()
        js.velocity = meas.tolist()
        self.enc_pub.publish(js)

    def stop(self):
        self.twist_pub.publish(Twist())


def main():
    rclpy.init()
    node = WheelBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # a real error, not a publish racing the shutdown
            raise
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
