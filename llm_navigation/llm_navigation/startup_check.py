"""One-shot readiness gates. Timeouts use wall time, not simulation time."""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from quadropted_msgs.srv import RobotBehaviorCommand


class StartupCheck(Node):
    def __init__(self):
        super().__init__('startup_check')
        self.declare_parameter('stage', 'slam')
        self.declare_parameter('timeout_sec', 180.0)
        self.stage = self.get_parameter('stage').value
        timeout = self.get_parameter('timeout_sec').value
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout_sec must be positive and finite')
        self.deadline = time.monotonic() + timeout
        self.map_ready = False
        if self.stage == 'slam':
            # Subscribe before SLAM starts; accept periodic maps from either QoS profile.
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
            self.tf_buffer = Buffer(node=self)
            self.tf_listener = TransformListener(self.tf_buffer, self)
        elif self.stage == 'navigation':
            self.lifecycle = self.create_client(Trigger, '/robot1/lifecycle_manager_navigation/is_active')
            self.walk = self.create_client(RobotBehaviorCommand, '/robot1/robot_behavior_command')
            self.nav = ActionClient(self, NavigateToPose, '/robot1/navigate_to_pose')
        else:
            raise ValueError(f'Unknown stage: {self.stage}')

    def on_map(self, msg):
        self.map_ready = (msg.header.frame_id == 'map' and msg.info.width > 0
                          and msg.info.height > 0 and len(msg.data) > 0)

    def wait_until(self, condition, description):
        self.get_logger().info(f'Waiting for {description}...')
        while rclpy.ok() and time.monotonic() < self.deadline:
            if condition():
                return
            rclpy.spin_once(self, timeout_sec=0.2)
        raise RuntimeError(f'Timed out or interrupted waiting for {description}')

    def call(self, client, request, description):
        self.wait_until(client.service_is_ready, description)
        future = client.call_async(request)
        self.wait_until(future.done, f'{description} response')
        return future.result()

    def run(self):
        if self.stage == 'slam':
            self.wait_until(lambda: self.get_clock().now().nanoseconds > 0, '/clock')
            self.wait_until(lambda: self.map_ready, 'nonempty /map')
            self.wait_until(lambda: self.tf_buffer.can_transform('map', 'base_link', Time()),
                            'map -> base_link TF')
            self.get_logger().info('SLAM ready.')
            return

        # Action discovery alone does not mean lifecycle nodes are active.
        while rclpy.ok() and time.monotonic() < self.deadline:
            response = self.call(self.lifecycle, Trigger.Request(), 'Nav2 lifecycle manager')
            if response.success:
                break
            # Keep servicing the executor while allowing time for activation.
            end = min(time.monotonic() + 1.0, self.deadline)
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.2)
        else:
            raise RuntimeError('Nav2 lifecycle manager did not become active')

        self.wait_until(self.nav.server_is_ready, 'NavigateToPose action server')
        request = RobotBehaviorCommand.Request()
        request.command = 'walk'
        response = self.call(self.walk, request, 'walking service')
        if not response.success:
            raise RuntimeError(f'Walking command rejected: {response.message}')
        self.get_logger().info(f'Walking command accepted: {response.message}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StartupCheck()
        node.run()
        return 0
    except KeyboardInterrupt:
        return 1
    except Exception as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f'Startup check failed: {exc}')
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
