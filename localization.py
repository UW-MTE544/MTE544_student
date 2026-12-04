import sys
import time
from utilities import Logger

from rclpy.time import Time

from utilities import *
from rclpy.node import Node
from geometry_msgs.msg import Twist


from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry as odom

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, PoseArray, Pose, PoseWithCovarianceStamped
from particle_filter import particle_filter, scan_to_beams
from mapUtilities import mapManipulator

from rclpy import init, spin, spin_once

import numpy as np



rawSensors=0; particleFilter=1

odom_qos=QoSProfile(reliability=2, durability=2, history=1, depth=10)


class localization(Node):
    
    def __init__(self, type, loggerName="robotPose.csv", loggerHeaders=["pf_x", "pf_y", "pf_th", "n_eff", "stamp"],
                 init_pose=[-3.5, -3.0, 1.5708], num_particles=500):

        super().__init__("localizer")
        
        self.loc_logger=Logger( loggerName , loggerHeaders)
        self.pose=None
        
        if type==rawSensors:
            self.initRawSensors();
        elif type==particleFilter:
            self.initParticleFilter(init_pose, num_particles)
        else:
            print("We don't have this type for localization", sys.stderr)
            return            
    
        self.timelast=time.time()
    
    def initRawSensors(self):
        self.create_subscription(odom, "/odom", self.odom_callback, qos_profile=odom_qos)

    def initParticleFilter(self, init_pose, num_particles):

        # the particle filter (particle_filter.py) on the likelihood field of the map
        m_utilites=mapManipulator("arena.yaml", laser_sig=0.1)
        self.pf=particle_filter(m_utilites, num_particles=num_particles, init_pose=init_pose)

        # it runs after the robot moved 3 cm or turned 0.05 rad
        self.update_min_d=0.03
        self.update_min_a=0.05

        self.odom_at_update=None
        self.last_scan=None

        self.create_subscription(odom, "/odom", self.pf_odom_callback, qos_profile=odom_qos)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, 5)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.initialpose_callback, 1)
        self.pose_pub=self.create_publisher(PoseStamped, "/robot_pose", 10)
        self.particles_pub=self.create_publisher(PoseArray, "/particles", 1)


    def pf_odom_callback(self, odom_msg: odom):

        odom_pose=np.array([odom_msg.pose.pose.position.x,
                            odom_msg.pose.pose.position.y,
                            euler_from_quaternion(odom_msg.pose.pose.orientation)])
        stamp=odom_msg.header.stamp

        if self.odom_at_update is None:
            self.odom_at_update=odom_pose

        # the odometry motion since the last filter cycle, in the robot frame
        delta=relative_pose(self.odom_at_update, odom_pose)

        if (np.hypot(delta[0], delta[1]) > self.update_min_d or abs(delta[2]) > self.update_min_a) \
                and self.last_scan is not None:

            beams=scan_to_beams(self.last_scan.ranges, self.last_scan.angle_min, self.last_scan.angle_increment,
                                self.last_scan.range_min, self.last_scan.range_max)
            self.pf.predict(delta)
            if beams is not None:
                self.pf.update(beams)
            self.pf.resample()
            self.pf.get_states()

            self.odom_at_update=odom_pose
            delta=np.zeros(3)

            self.loc_logger.log_values([*self.pf.estimate, self.pf.n_eff(), Time.from_msg(stamp).nanoseconds])
            self.publishParticles(stamp)

        # the pose: the estimate of the last cycle + the odometry motion since then
        x, y, th = compose_pose(self.pf.estimate, delta)
        self.pose=[x, y, th, stamp]
        self.publishPose(stamp)


    def scan_callback(self, scan_msg: LaserScan):
        self.last_scan=scan_msg

        # init_pose None (unknown start): place the particles with the first scan
        if self.pf.global_pending:
            beams=scan_to_beams(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment,
                                scan_msg.range_min, scan_msg.range_max)
            if beams is not None:
                print(f"global localization: best candidate at {self.pf.init_global_from_scan(beams)}")


    # RViz "2D Pose Estimate": restart the particles around the clicked pose
    def initialpose_callback(self, msg: PoseWithCovarianceStamped):
        mean=np.array([msg.pose.pose.position.x, msg.pose.pose.position.y,
                       euler_from_quaternion(msg.pose.pose.orientation)])
        self.pf.init_gaussian(mean, self.pf.init_std)
        self.odom_at_update=None
        print(f"particles re-initialized at {mean}")


    def publishPose(self, stamp):
        pose_msg=PoseStamped()
        pose_msg.header.stamp=stamp
        pose_msg.header.frame_id="map"
        pose_msg.pose.position.x, pose_msg.pose.position.y = float(self.pose[0]), float(self.pose[1])
        pose_msg.pose.orientation=quaternion_from_yaw(float(self.pose[2]))
        self.pose_pub.publish(pose_msg)


    def publishParticles(self, stamp):
        msg=PoseArray()
        msg.header.stamp=stamp
        msg.header.frame_id="map"
        for x, y, th in self.pf.particles:
            p=Pose()
            p.position.x, p.position.y = float(x), float(y)
            p.orientation=quaternion_from_yaw(float(th))
            msg.poses.append(p)
        self.particles_pub.publish(msg)


    def odom_callback(self, pose_msg):
        
        self.pose=[ pose_msg.pose.pose.position.x,
                    pose_msg.pose.pose.position.y,
                    euler_from_quaternion(pose_msg.pose.pose.orientation),
                    pose_msg.header.stamp]
                
    def getPose(self):
        return self.pose


if __name__=="__main__":
    
    init()
    
    LOCALIZER=localization()
    
    
    spin(LOCALIZER)