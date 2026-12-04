from math import sin, cos

import numpy as np

from rclpy import init, spin
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException

from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped, PolygonStamped, Point32
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

from utilities import normalize_angle, quaternion_from_yaw, Logger


encoders=0; commands=1

WHEEL_JOINTS=["front_left_wheel_joint", "front_right_wheel_joint",
              "rear_left_wheel_joint", "rear_right_wheel_joint"]



# Wheel odometry of the mecanum robot. It plays the part of the robot's own odometry (the
# TurtleBot published /odom itself): sim/sim.launch.py starts it next to the simulation.
#
#   source encoders: /joint_states, the wheel angular speeds [rad/s]
#   source commands: /cmd_wheels, the wheel speeds we ASKED for [rad/s] (no encoders)
#         |
#         |  v_i = r * omega_i, then the FORWARD KINEMATICS (integrate) -> [vx, vy, w]
#         v
#   body twist, integrated in the odom frame with the midpoint heading, from the spawn pose
#         v
#   /odom (nav_msgs/Odometry, frame odom -> base_link) + TF
#
# mapPublisher.py publishes map -> odom as the identity (as in the labs), so the odometry
# pose is directly a (drifting) pose in the map.
class wheel_odometry(Node):

    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, source=encoders, publish_tf=True,
                 filename_="wheel_odom.csv", init_pose=[0.0, 0.0, 0.0], footprint=[0.50, 0.25]):

        super().__init__("wheel_odometry", parameter_overrides=[Parameter("use_sim_time", value=True)])

        # the robot's own geometry (as in its firmware), independent of kinematics.py
        self.r=wheel_radius
        self.lx=lx
        self.ly=ly

        self.source=source
        self.publish_tf=publish_tf

        # the odometry starts at the spawn pose
        self.x, self.y, self.theta = [float(v) for v in init_pose]
        self.last_t=None
        self.last_twist=np.zeros(3)
        self.last_cmd=np.zeros(4)

        self.odom_pub=self.create_publisher(Odometry, "/odom", 10)

        # the chassis outline, for RViz (frame base_link)
        self.footprint=footprint
        self.footprint_pub=self.create_publisher(PolygonStamped, "/footprint", 1)
        self.create_timer(0.5, self.publishFootprint)
        self.tf_broadcaster=TransformBroadcaster(self)
        self.logger=Logger(filename_, ["x", "y", "theta", "vx", "vy", "w", "stamp"])

        if source==encoders:
            self.create_subscription(JointState, "/joint_states", self.joint_callback, 20)
        elif source==commands:
            self.create_subscription(Float64MultiArray, "/cmd_wheels", self.cmd_callback, 20)
            self.create_timer(0.02, self.timerCallback)
        else:
            print("We don't have this source for the odometry")
            return

        print(f"wheel odometry from {'encoders' if source==encoders else 'commands'}")


    def joint_callback(self, msg: JointState):
        vel=dict(zip(msg.name, msg.velocity))
        if not all(j in vel for j in WHEEL_JOINTS):
            return

        omegas=np.array([vel[j] for j in WHEEL_JOINTS])            # rad/s
        self.integrate(omegas, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.header.stamp)


    def cmd_callback(self, msg: Float64MultiArray):
        if len(msg.data) == 4:
            self.last_cmd=np.array(msg.data, dtype=float)          # [fl, fr, rl, rr] rad/s


    # source commands: integrate the last command at 50 Hz
    def timerCallback(self):
        now=self.get_clock().now()
        self.integrate(self.last_cmd, now.nanoseconds * 1e-9, now.to_msg())


    # wheel speeds [fl, fr, rl, rr] in rad/s -> body twist -> pose, integrated over dt
    def integrate(self, wheel_rates, t, stamp):
        if self.last_t is None:
            self.last_t=t
            return

        dt=t - self.last_t
        self.last_t=t
        if dt <= 0.0 or dt > 1.0:           # clock jump / first message after a pause
            return

        # forward kinematics: wheel speeds -> body twist (vx, vy, w) in base_link
        v_fl, v_fr, v_rl, v_rr = self.r * np.asarray(wheel_rates, dtype=float)     # rim speeds [m/s]
        L=self.lx + self.ly

        vx=( v_fl + v_fr + v_rl + v_rr) / 4.0
        vy=(-v_fl + v_fr + v_rl - v_rr) / 4.0
        w =(-v_fl + v_fr - v_rl + v_rr) / (4.0 * L)

        # body twist -> odometry frame, using the heading in the middle of the step
        th_mid=self.theta + 0.5 * w * dt
        self.x+=(vx * cos(th_mid) - vy * sin(th_mid)) * dt
        self.y+=(vx * sin(th_mid) + vy * cos(th_mid)) * dt
        self.theta=normalize_angle(self.theta + w * dt)
        self.last_twist=np.array([vx, vy, w])

        self.publishOdometry(stamp)
        self.logger.log_values([self.x, self.y, self.theta, vx, vy, w, t])


    def publishOdometry(self, stamp):
        odom_msg=Odometry()
        odom_msg.header.stamp=stamp
        odom_msg.header.frame_id="odom"
        odom_msg.child_frame_id="base_link"
        odom_msg.pose.pose.position.x=self.x
        odom_msg.pose.pose.position.y=self.y
        odom_msg.pose.pose.orientation=quaternion_from_yaw(self.theta)
        odom_msg.twist.twist.linear.x=float(self.last_twist[0])
        odom_msg.twist.twist.linear.y=float(self.last_twist[1])
        odom_msg.twist.twist.angular.z=float(self.last_twist[2])
        self.odom_pub.publish(odom_msg)

        if self.publish_tf:
            tf=TransformStamped()
            tf.header=odom_msg.header
            tf.child_frame_id="base_link"
            tf.transform.translation.x=self.x
            tf.transform.translation.y=self.y
            tf.transform.rotation=odom_msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)



    def publishFootprint(self):
        a, b = self.footprint[0] / 2, self.footprint[1] / 2
        footprint=PolygonStamped()
        footprint.header.frame_id="base_link"
        footprint.header.stamp=self.get_clock().now().to_msg()
        footprint.polygon.points=[Point32(x=float(x), y=float(y), z=0.0)
                                  for x, y in ((a, b), (-a, b), (-a, -b), (a, -b))]
        self.footprint_pub.publish(footprint)



if __name__=="__main__":
    import argparse
    argParser=argparse.ArgumentParser(description="wheel odometry")
    argParser.add_argument("--init", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="start pose x y yaw")
    args, _ = argParser.parse_known_args()

    init()

    ODOMETRY=wheel_odometry(source=encoders, init_pose=args.init)

    try:
        spin(ODOMETRY)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
