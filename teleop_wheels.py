import sys
import tty
import select
import termios
import threading

from rclpy import init, spin, ok, try_shutdown
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray

from kinematics import mecanum_kinematics
from utilities import wheels_msg


# Keyboard teleop for the mecanum robot -- through YOUR kinematics.
# There is no /cmd_vel on this robot: a key gives a body twist (vx, vy, w), and
# inverse_kinematics() turns it into the 4 wheel angular speeds [rad/s] published on /cmd_wheels.
# If the robot moves the wrong way for a key, the kinematics are wrong.
# Do not run it together with decisions.py: both publish /cmd_wheels.
HELP="""
    w / s : forward / backward          (vx)
    a / d : strafe left / right         (vy)
    q / e : turn left / right           (w)
    space : stop
    + / - : faster / slower
    Ctrl-C: quit
The keys are sticky: the last motion repeats until another key or space.
"""

KEYS={               # key: (vx, vy, w) direction
    "w": (1, 0, 0), "s": (-1, 0, 0),
    "a": (0, 1, 0), "d": (0, -1, 0),
    "q": (0, 0, 1), "e": (0, 0, -1),
    " ": (0, 0, 0),
}



class teleop(Node):

    def __init__(self, kinematics=None, linearSpeed=0.25, angularSpeed=0.8):

        super().__init__("teleop_wheels", parameter_overrides=[Parameter("use_sim_time", value=True)])

        self.kinematics=kinematics if kinematics is not None else mecanum_kinematics()
        self.publisher=self.create_publisher(Float64MultiArray, "/cmd_wheels", 10)

        self.linearSpeed=linearSpeed            # [m/s]
        self.angularSpeed=angularSpeed          # [rad/s]
        self.direction=(0, 0, 0)
        self.lock=threading.Lock()

        self.create_timer(0.1, self.timerCallback)


    def keyPressed(self, key):
        with self.lock:
            if key in KEYS:
                self.direction=KEYS[key]
            elif key in "+=":
                self.linearSpeed*=1.2
                self.angularSpeed*=1.2
            elif key in "-_":
                self.linearSpeed/=1.2
                self.angularSpeed/=1.2
            else:
                return
            dx, dy, dw = self.direction
            print(f"\r vx={dx * self.linearSpeed:+.2f}  vy={dy * self.linearSpeed:+.2f}  w={dw * self.angularSpeed:+.2f}   "
                  f"(speed {self.linearSpeed:.2f} m/s, {self.angularSpeed:.2f} rad/s)   ", end="", flush=True)


    def timerCallback(self):
        with self.lock:
            dx, dy, dw = self.direction
            twist=(dx * self.linearSpeed, dy * self.linearSpeed, dw * self.angularSpeed)
        self.send(self.kinematics.saturate(self.kinematics.inverse_kinematics(*twist)))


    def send(self, wheel_speeds):
        self.publisher.publish(wheels_msg(wheel_speeds))



def readKeys(node):
    tty.setcbreak(sys.stdin.fileno())
    while ok():
        if select.select([sys.stdin], [], [], 0.1)[0]:
            node.keyPressed(sys.stdin.read(1).lower())



if __name__=="__main__":

    if not sys.stdin.isatty():
        sys.exit("teleop_wheels.py needs an interactive terminal")
    if not mecanum_kinematics().is_implemented():
        sys.exit("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")

    print(HELP)
    settings=termios.tcgetattr(sys.stdin)

    init()
    TELEOP=teleop()
    threading.Thread(target=readKeys, args=(TELEOP,), daemon=True).start()

    try:
        spin(TELEOP)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        try:
            TELEOP.send([0.0, 0.0, 0.0, 0.0])
        except Exception:
            pass
        try_shutdown()
        print()
