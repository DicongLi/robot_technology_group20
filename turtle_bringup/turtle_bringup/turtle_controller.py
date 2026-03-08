import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
from turtlesim.srv import SetPen
import math
from collections import deque

# ── Tunable Parameters ────────────────────────────────────────────────────
FOLLOW_DIST        = 1.5
CATCH_DIST         = 0.5

# Master turtle: two-phase approach
# Phase 1 (far):  turn to face target, allow gentle forward motion
# Phase 2 (near): lock onto target and drive straight
MASTER_ANGULAR_K   = 0.8    # Low gain = wide arc turns, no circling
MASTER_LINEAR_K    = 1.8
MASTER_MAX_LINEAR  = 2.5

FOLLOWER_ANGULAR_K = 4.0
FOLLOWER_LINEAR_K  = 3.0
FOLLOWER_MAX_SPEED = 3.0
FOLLOWER_STOP_DIST = 0.08
JOINING_DONE_DIST  = 0.2

TRAIL_MAX_LEN      = 10000
TRAIL_RECORD_STEP  = 0.1

# Patrol waypoints: serpentine covering the FULL 11×11 canvas.
# Runs at all times -- interleaved with chasing so the canvas is always used.
# x range 1.0 → 10.5,  y range 1.0 → 10.5
PATROL_WAYPOINTS = [
    (1.0,  1.0),
    (10.5, 1.0),
    (10.5, 3.2),
    (1.0,  3.2),
    (1.0,  5.5),
    (10.5, 5.5),
    (10.5, 7.8),
    (1.0,  7.8),
    (1.0,  10.5),
    (10.5, 10.5),
]
PATROL_ARRIVE_DIST  = 0.6

STATE_JOINING   = 'JOINING'
STATE_FOLLOWING = 'FOLLOWING'
# ─────────────────────────────────────────────────────────────────────────


class TurtleController(Node):
    def __init__(self):
        super().__init__('turtle_controller')

        self.master_pose = None
        self.other_turtles = {}
        self.subscribed_turtles = set()

        self.chain = [{'name': 'turtle1', 'pose': None, 'state': STATE_FOLLOWING}]
        self.cmd_publishers = {
            'turtle1': self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        }

        self.trail = deque(maxlen=TRAIL_MAX_LEN)
        self.last_recorded_pos = None

        # Patrol state
        self.patrol_index = 0

        # Non-blocking pen queue
        self._pending_pen_off = []
        # Cache SetPen clients to avoid re-creating them every frame
        self._pen_clients = {}

        self.create_subscription(Pose, '/turtle1/pose', self.master_pose_callback, 10)
        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self.scan_for_new_turtles)

        self.get_logger().info(
            "TurtleController initialized. "
            "Full-canvas patrol with direct-approach chase active."
        )

    # ------------------------------------------------------------------ #
    #  Subscriptions and Discovery
    # ------------------------------------------------------------------ #
    def master_pose_callback(self, msg):
        self.master_pose = msg
        self.chain[0]['pose'] = msg
        self._record_trail(msg)

    def _record_trail(self, pose):
        if self.last_recorded_pos is None:
            self.trail.append((pose.x, pose.y, pose.theta))
            self.last_recorded_pos = (pose.x, pose.y)
            return
        dx = pose.x - self.last_recorded_pos[0]
        dy = pose.y - self.last_recorded_pos[1]
        if math.hypot(dx, dy) >= TRAIL_RECORD_STEP:
            self.trail.append((pose.x, pose.y, pose.theta))
            self.last_recorded_pos = (pose.x, pose.y)

    def scan_for_new_turtles(self):
        for topic_name, _ in self.get_topic_names_and_types():
            if topic_name.endswith('/pose') and topic_name.startswith('/turtle'):
                name = topic_name.split('/')[1]
                if name == 'turtle1' or name in self.subscribed_turtles:
                    continue
                self.subscribed_turtles.add(name)
                self.create_subscription(
                    Pose, topic_name,
                    lambda msg, n=name: self.other_turtle_pose_callback(msg, n),
                    10
                )
                self.get_logger().info(
                    f"New turtle detected: '{name}'. Pose subscription created."
                )
                self._pending_pen_off.append(name)

    def _process_pending_pens(self):
        """Non-blocking: attempt pen-off for each queued turtle."""
        still_pending = []
        for name in self._pending_pen_off:
            if name not in self._pen_clients:
                self._pen_clients[name] = self.create_client(
                    SetPen, f'/{name}/set_pen'
                )
            client = self._pen_clients[name]
            if client.service_is_ready():
                req = SetPen.Request()
                req.off = 1
                client.call_async(req)
                self.get_logger().info(f"Pen disabled for turtle '{name}'.")
            else:
                still_pending.append(name)
        self._pending_pen_off = still_pending

    def other_turtle_pose_callback(self, msg, name):
        for entry in self.chain:
            if entry['name'] == name:
                entry['pose'] = msg
                return
        self.other_turtles[name] = msg

    # ------------------------------------------------------------------ #
    #  Utility
    # ------------------------------------------------------------------ #
    def normalize_angle(self, a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    def get_nearest_turtle(self):
        if not self.master_pose or not self.other_turtles:
            return None, None
        nearest, min_d = None, float('inf')
        for name, pose in self.other_turtles.items():
            if pose is None:
                continue
            d = math.hypot(pose.x - self.master_pose.x,
                           pose.y - self.master_pose.y)
            if d < min_d:
                min_d, nearest = d, name
        return nearest, min_d

    def master_cmd(self, tx, ty):
        """
        Direct-approach command for the master turtle.

        Key design: angular gain is intentionally low (0.8) so the turtle
        sweeps wide arcs instead of tight circles.  Linear velocity is
        scaled by a cosine-like factor so the turtle slows into the target
        rather than overshooting and looping around it.
        """
        dx = tx - self.master_pose.x
        dy = ty - self.master_pose.y
        dist = math.hypot(dx, dy)

        angle_error = self.normalize_angle(
            math.atan2(dy, dx) - self.master_pose.theta
        )

        cmd = Twist()
        # Angular: proportional, capped to prevent spinning
        cmd.angular.z = max(min(MASTER_ANGULAR_K * angle_error, 1.8), -1.8)

        # Linear: reduce speed when misaligned; never stop completely
        # cos² factor gives a smooth speed profile without hard cutoffs
        alignment = math.cos(angle_error) ** 2          # 1.0 when aligned, 0 when 90°
        speed_factor = max(0.25, alignment)
        cmd.linear.x = min(MASTER_LINEAR_K * dist * speed_factor, MASTER_MAX_LINEAR)

        return cmd, dist

    def follower_cmd(self, current_pose, tx, ty):
        dx = tx - current_pose.x
        dy = ty - current_pose.y
        dist = math.hypot(dx, dy)
        angle_error = self.normalize_angle(
            math.atan2(dy, dx) - current_pose.theta
        )
        cmd = Twist()
        cmd.angular.z = max(min(FOLLOWER_ANGULAR_K * angle_error, 2.5), -2.5)
        speed_factor = max(0.15, 1.0 - abs(angle_error) * 0.9)
        cmd.linear.x = min(FOLLOWER_LINEAR_K * dist * speed_factor, FOLLOWER_MAX_SPEED)
        return cmd, dist

    def get_trail_target(self, follower_index):
        """
        Returns interpolated (x, y) at arc-distance
        (follower_index * FOLLOW_DIST) behind the trail head.
        Returns None if the trail is not yet long enough.
        """
        if len(self.trail) < 2:
            return None
        trail_list = list(self.trail)
        target_dist = follower_index * FOLLOW_DIST
        accumulated = 0.0
        for i in range(len(trail_list) - 1, 0, -1):
            p1, p0 = trail_list[i], trail_list[i - 1]
            seg = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if accumulated + seg >= target_dist:
                remaining = target_dist - accumulated
                ratio = remaining / seg if seg > 0 else 0.0
                return (p1[0] - ratio * (p1[0] - p0[0]),
                        p1[1] - ratio * (p1[1] - p0[1]))
            accumulated += seg
        return None

    def patrol_cmd(self):
        """
        Serpentine patrol across the full canvas.
        Called whenever there is no active capture target, ensuring the master
        turtle keeps moving and covers the right and bottom portions of the canvas.
        """
        wx, wy = PATROL_WAYPOINTS[self.patrol_index]
        cmd, dist = self.master_cmd(wx, wy)

        if dist < PATROL_ARRIVE_DIST:
            prev = self.patrol_index
            self.patrol_index = (self.patrol_index + 1) % len(PATROL_WAYPOINTS)
            self.get_logger().info(
                f"Patrol: waypoint {prev} reached. "
                f"Next waypoint {self.patrol_index}: "
                f"{PATROL_WAYPOINTS[self.patrol_index]}."
            )
        return cmd

    # ------------------------------------------------------------------ #
    #  Main Control Loop
    # ------------------------------------------------------------------ #
    def control_loop(self):
        if self._pending_pen_off:
            self._process_pending_pens()

        # -- 1. Master turtle --
        if self.master_pose:
            target_name, dist = self.get_nearest_turtle()
            if target_name is not None:
                pose = self.other_turtles.get(target_name)
                if pose is not None:
                    cmd, dist = self.master_cmd(pose.x, pose.y)
                    self.cmd_publishers['turtle1'].publish(cmd)
                    if dist < CATCH_DIST:
                        self.catch_turtle(target_name)
            else:
                cmd = self.patrol_cmd()
                self.cmd_publishers['turtle1'].publish(cmd)

        # -- 2. Follower chain --
        for i in range(1, len(self.chain)):
            follower = self.chain[i]
            if follower['pose'] is None:
                continue
            target = self.get_trail_target(i)
            if target is None:
                self.cmd_publishers[follower['name']].publish(Twist())
                continue
            tx, ty = target
            cmd, dist = self.follower_cmd(follower['pose'], tx, ty)

            if follower['state'] == STATE_JOINING:
                if dist < JOINING_DONE_DIST:
                    follower['state'] = STATE_FOLLOWING
                    self.get_logger().info(
                        f"Turtle '{follower['name']}' joined chain "
                        f"at position {i}. Switching to FOLLOWING state."
                    )
                    cmd = Twist()
            else:
                if dist < FOLLOWER_STOP_DIST:
                    cmd = Twist()

            self.cmd_publishers[follower['name']].publish(cmd)

    # ------------------------------------------------------------------ #
    #  Capture Handler
    # ------------------------------------------------------------------ #
    def catch_turtle(self, name):
        chain_index = len(self.chain)
        self.get_logger().info(
            f"Turtle '{name}' captured. Assigned chain position: {chain_index}. "
            f"Current chain length: {chain_index + 1}. "
            f"Initiating join sequence (JOINING state)."
        )
        caught_pose = self.other_turtles.pop(name, None)
        self.chain.append({
            'name': name,
            'pose': caught_pose,
            'state': STATE_JOINING
        })
        if name not in self.cmd_publishers:
            self.cmd_publishers[name] = self.create_publisher(
                Twist, f'/{name}/cmd_vel', 10
            )


def main(args=None):
    rclpy.init(args=args)
    node = TurtleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()