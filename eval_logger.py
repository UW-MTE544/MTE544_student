from rclpy import init, spin
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

from utilities import Logger, euler_from_quaternion



def xyth(pose):
    return [pose.position.x, pose.position.y, euler_from_quaternion(pose.orientation)]



# Evaluation logger (NOT part of the robot's program).
#
# Records at a fixed rate the ground truth pose from Gazebo next to the wheel odometry and
# the localization pose used by decisions.py, so that you can see how well they work:
#     eval.csv:  gt_x, gt_y, gt_th, odom_x, odom_y, odom_th, loc_x, loc_y, loc_th, stamp
#
# /ground_truth only exists in simulation: the robot's code must never use it.
#     python3 eval_logger.py      then      python3 plot_errors.py
class eval_logger(Node):

    def __init__(self, filename="eval.csv", rate=10.0):

        super().__init__("eval_logger", parameter_overrides=[Parameter("use_sim_time", value=True)])

        self.gt=self.odom=self.loc=None

        self.create_subscription(Odometry, "/ground_truth", lambda m: setattr(self, "gt", xyth(m.pose.pose)), 10)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", xyth(m.pose.pose)), 10)
        self.create_subscription(PoseStamped, "/robot_pose", lambda m: setattr(self, "loc", xyth(m.pose)), 10)

        self.logger=Logger(filename, ["gt_x", "gt_y", "gt_th", "odom_x", "odom_y", "odom_th",
                                      "loc_x", "loc_y", "loc_th", "stamp"])

        self.create_timer(1.0 / rate, self.timerCallback)
        print(f"logging ground truth / odometry / localization to {filename}")


    def timerCallback(self):
        if None in (self.gt, self.odom):
            return
        # with rawSensors there is no /robot_pose: the localization pose is the odometry
        loc=self.loc if self.loc is not None else self.odom
        t=self.get_clock().now().nanoseconds * 1e-9
        self.logger.log_values(self.gt + self.odom + loc + [t])



if __name__=="__main__":

    init()

    LOGGER=eval_logger()

    try:
        spin(LOGGER)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
