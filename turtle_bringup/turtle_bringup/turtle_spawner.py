import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn
import random


# ── Spawn Area Configuration ──────────────────────────────────────────────
# Turtlesim canvas is fixed at 11.088 x 11.088 units.
# A margin of 1.5 units on each side keeps turtles well away from the walls,
# reducing how often the master turtle's pursuit path approaches the boundary.
SPAWN_X_MIN = 2.5
SPAWN_X_MAX = 8.5
SPAWN_Y_MIN = 2.5
SPAWN_Y_MAX = 8.5
# ─────────────────────────────────────────────────────────────────────────


class TurtleSpawner(Node):
    def __init__(self):
        super().__init__('turtle_spawner')

        self.client = self.create_client(Spawn, 'spawn')

        while not self.client.wait_for_service(1.0):
            self.get_logger().info(
                "Waiting for turtlesim spawn service to become available..."
            )

        self.turtle_count = 2
        self.timer = self.create_timer(3.0, self.spawn_new_turtle)
        self.get_logger().info(
            f"TurtleSpawner initialized. "
            f"Spawn area: x=[{SPAWN_X_MIN}, {SPAWN_X_MAX}], "
            f"y=[{SPAWN_Y_MIN}, {SPAWN_Y_MAX}]. "
            f"A new turtle will be spawned every 3.0 seconds."
        )

    def spawn_new_turtle(self):
        request = Spawn.Request()
        request.x     = random.uniform(SPAWN_X_MIN, SPAWN_X_MAX)
        request.y     = random.uniform(SPAWN_Y_MIN, SPAWN_Y_MAX)
        request.theta = random.uniform(0.0, 6.28)
        request.name  = f"turtle{self.turtle_count}"

        self.get_logger().info(
            f"Sending spawn request -- name: '{request.name}', "
            f"position: ({request.x:.2f}, {request.y:.2f}), "
            f"heading: {request.theta:.2f} rad."
        )

        future = self.client.call_async(request)
        future.add_done_callback(self.callback_spawn)

    def callback_spawn(self, future):
        try:
            response = future.result()
            if response and response.name:
                self.turtle_count += 1
                self.get_logger().info(
                    f"Spawn confirmed. Turtle '{response.name}' "
                    f"successfully registered by turtlesim."
                )
            else:
                self.get_logger().warn(
                    "Spawn request returned an empty response. "
                    "The turtle may not have been created."
                )
        except Exception as e:
            self.get_logger().error(
                f"Spawn request failed with exception: {str(e)}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = TurtleSpawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()