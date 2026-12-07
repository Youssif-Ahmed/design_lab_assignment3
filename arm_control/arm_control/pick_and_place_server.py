"""PickAndPlace action server on /pick_and_place (Lab 3).

status 0 moving to object -> IK(pick), publish /arm_controller/joint_trajectory, wait (FK)
status 1 gripping         -> close gripper
status 2 moving object    -> IK(drop), publish trajectory, wait (FK)
status 3 dropping         -> open gripper -> result success = True
Feedback = status + distance (mm) from the FK tip to the target, at 10 Hz.
Unreachable pick or drop pose -> abort with success = False before moving.
"""
import math
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace
from arm_control import kinematics as kin
from std_msgs.msg import String


JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER = 'gripper_joint'
PHASES = ['moving to object', 'gripping', 'moving object', 'dropping']


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.declare_parameter('arrival_tolerance_mm', 10.0)
        self.declare_parameter('move_timeout', 20.0)      # s per arm move
        self.declare_parameter('joint_speed', 0.8)        # rad/s, sets the move duration
        self.declare_parameter('min_move_time', 1.5)      # s
        self.declare_parameter('gripper_open', 0.6)       # rad
        self.declare_parameter('gripper_closed', 0.0)     # rad
        self.declare_parameter('gripper_move_time', 1.0)  # s
        self.declare_parameter('gripper_tolerance', 0.05) # rad
        self.declare_parameter('gripper_timeout', 4.0)    # s
        self.declare_parameter('feedback_rate', 10.0)     # Hz

        cb = ReentrantCallbackGroup()   # lets callbacks run while a goal is executing
        self.lock = threading.Lock()
        self.joints = {}
        self.goal = None
        self.status = 0
        self.target = None              # (x, y, z) while the arm moves, None while gripping

        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub2 = self.create_publisher(String, 'arduinodegrees', 10)
        self.pub_gripper = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self.joint_cb, 10,
                                            callback_group=cb)
        self.create_timer(1.0 / self.param('feedback_rate'), self.send_feedback, callback_group=cb)
        self.server = ActionServer(self, PickAndPlace, '/pick_and_place',
                                   execute_callback=self.execute, goal_callback=self.goal_cb,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=cb)
        self.get_logger().info('PickAndPlace action server ready on /pick_and_place')

    def param(self, name):
        return self.get_parameter(name).value

    def joint_cb(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def arm_angles(self):
        msg2 = String()
        with self.lock:
            if all(j in self.joints for j in JOINTS):
                msg2.data = ','.join(f'{math.degrees(v) + 90:.0f}' for v in (self.joints[j] for j in JOINTS))
                self.pub2.publish(msg2)
                return [self.joints[j] for j in JOINTS]
        return None

    def distance(self):
        q = self.arm_angles()
        if q is None or self.target is None:
            return 0
        return int(round(kin.distance_mm(kin.fk(q), self.target)))

    def send_feedback(self):
        gh = self.goal
        if gh is None or not gh.is_active:
            return
        fb = PickAndPlace.Feedback()
        fb.status = self.status
        fb.distance = self.distance()
        gh.publish_feedback(fb)

    def publish(self, pub, names, positions, seconds):
        msg = JointTrajectory()
        msg.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(seconds=float(seconds)).to_msg()
        msg.points.append(pt)
        pub.publish(msg)

    def move_arm(self, q):
        now = self.arm_angles() or [0.0] * 4
        t = max(self.param('min_move_time'),
                max(abs(a - b) for a, b in zip(q, now)) / self.param('joint_speed'))
        self.publish(self.pub, JOINTS, q, t)

    def move_gripper(self, angle):
        self.publish(self.pub_gripper, [GRIPPER], [angle], self.param('gripper_move_time'))

    def wait(self, gh, done, timeout):
        """Returns 'ok', 'timeout' or 'canceled'."""
        start = time.monotonic()
        while rclpy.ok():
            if gh.is_cancel_requested:
                return 'canceled'
            if done():
                return 'ok'
            if time.monotonic() - start > timeout:
                return 'timeout'
            time.sleep(0.05)
        return 'canceled'

    def finish(self, gh, how, text):
        self.target = None
        self.goal = None
        q = self.arm_angles()
        if q is not None:
            self.move_arm(q)            # hold the arm where it is
        if how == 'canceled':
            gh.canceled()
            self.get_logger().warn(f'Goal canceled: {text}')
        else:
            gh.abort()
            self.get_logger().error(f'Goal aborted: {text}')
        return PickAndPlace.Result(success=False)

    def goal_cb(self, _):
        if self.goal is not None and self.goal.is_active:
            self.get_logger().warn('Rejecting goal: another pick-and-place is running')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def arm_step(self, gh, status, target, q):
        self.status, self.target = status, target
        self.get_logger().info(f'[{status}] {PHASES[status]}: target {target}, joints (deg) '
                               f'{[round(math.degrees(a), 1) for a in q]}')
        self.move_arm(q)
        return self.wait(gh, lambda: self.distance() <= self.param('arrival_tolerance_mm'),
                         self.param('move_timeout'))

    def gripper_step(self, gh, status, angle):
        self.status, self.target = status, None
        self.get_logger().info(f'[{status}] {PHASES[status]}')
        self.move_gripper(angle)

        def reached():
            g = self.joints.get(GRIPPER)
            return g is not None and abs(g - angle) <= self.param('gripper_tolerance')

        res = self.wait(gh, reached, self.param('gripper_timeout'))
        if res == 'timeout':            # an object can stop the jaw before it closes fully
            self.get_logger().warn('Gripper did not reach its target - continuing')
            res = 'ok'
        return res

    def execute(self, gh):
        self.goal = gh
        p, d = gh.request.pick_pose.position, gh.request.drop_pose.position
        pick, drop = (p.x, p.y, p.z), (d.x, d.y, d.z)
        self.get_logger().info(f'New goal: pick {pick} -> drop {drop}')

        if self.wait(gh, lambda: self.arm_angles() is not None, 5.0) != 'ok':
            return self.finish(gh, 'aborted', 'no /joint_states received')
        try:                            # solve both before moving
            q_pick = kin.ik(*pick, current=self.arm_angles())
            q_drop = kin.ik(*drop, current=q_pick)
        except kin.UnreachableError as e:
            return self.finish(gh, 'aborted', f'unreachable target: {e}')

        self.move_gripper(self.param('gripper_open'))
        steps = [lambda: self.arm_step(gh, 0, pick, q_pick),
                 lambda: self.gripper_step(gh, 1, self.param('gripper_closed')),
                 lambda: self.arm_step(gh, 2, drop, q_drop),
                 lambda: self.gripper_step(gh, 3, self.param('gripper_open'))]
        for step in steps:
            res = step()
            if res == 'canceled':
                return self.finish(gh, 'canceled', f'during {PHASES[self.status]}')
            if res == 'timeout':
                return self.finish(gh, 'aborted', f'timed out while {PHASES[self.status]} '
                                                  f'({self.distance()} mm from target)')
            self.send_feedback()        # every phase is reported at least once

        self.target = None
        gh.succeed()
        self.goal = None
        self.get_logger().info('Pick-and-place finished: success')
        return PickAndPlace.Result(success=True)


def main():
    rclpy.init()
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
