import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from pengro_interfaces.srv import ManageExploration


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('pengro_explorer')
        self.state = 'stopped'
        self.map = None
        self.failed_targets = set()
        self.goal = None
        self.action_client = None
        self.create_subscription(OccupancyGrid, '/map', self._map_callback, 10)
        self.create_service(ManageExploration, '/pengro/exploration', self._manage)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0, self._tick)

        try:
            from nav2_msgs.action import NavigateToPose
        except ImportError:
            from rclpy.action import ActionClient
            self.get_logger().warning(
                'Nav2 NavigateToPose action is unavailable; exploration cannot move.'
            )
            self.navigation_available = False
        else:
            from rclpy.action import ActionClient
            self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.navigation_available = True

    def _map_callback(self, grid):
        self.map = grid

    def _manage(self, request, response):
        operation = request.operation.strip().lower()
        if operation == 'check':
            if not self.navigation_available:
                response.success = False
                response.message = (
                    'Nav2 is not installed: nav2_msgs.action.NavigateToPose '
                    'cannot be imported by the explorer.'
                )
            elif not self.action_client.wait_for_server(timeout_sec=15.0):
                response.success = False
                response.message = (
                    'Nav2 did not register the /navigate_to_pose action within '
                    '15 seconds. Check Nav2 lifecycle activation and startup logs.'
                )
            else:
                response.success = True
                response.message = (
                    'Nav2 NavigateToPose is available and ready for exploration.'
                )
            response.state = self.state
            return response
        if operation == 'start':
            if (
                not self.navigation_available
                or not self.action_client.server_is_ready()
            ):
                self.state = 'error'
                response.success = False
                response.message = (
                    'Nav2 NavigateToPose is unavailable. Install and start Nav2 '
                    'with its navigate_to_pose action server before exploring.'
                )
            else:
                self.failed_targets.clear()
                self.state = 'exploring'
                response.success = True
                response.message = 'Autonomous exploration started.'
        elif operation in {'stop', 'finish'}:
            self.state = 'stopped'
            if self.goal is not None and hasattr(self.goal, 'cancel_goal_async'):
                self.goal.cancel_goal_async()
            self.goal = None
            response.success = True
            if operation == 'finish':
                self.state = 'completed'
                response.message = 'Exploration finished; SLAM remains available.'
            else:
                response.message = 'Autonomous exploration stopped safely.'
        elif operation == 'pause':
            if self.state != 'exploring':
                response.success = False
                response.message = (
                    f'Cannot pause exploration while it is {self.state}.'
                )
                response.state = self.state
                return response
            self.state = 'paused'
            if self.goal is not None and hasattr(self.goal, 'cancel_goal_async'):
                self.goal.cancel_goal_async()
            self.goal = None
            response.success = True
            response.message = 'Autonomous exploration paused.'
        elif operation == 'resume':
            if self.state != 'paused':
                response.success = False
                response.message = (
                    f'Cannot resume exploration while it is {self.state}; '
                    'only a paused exploration can be resumed.'
                )
                response.state = self.state
                return response
            if (
                not self.navigation_available
                or not self.action_client.server_is_ready()
            ):
                response.success = False
                response.message = (
                    'Cannot resume exploration because Nav2 NavigateToPose '
                    'is unavailable.'
                )
                response.state = self.state
                return response
            self.state = 'exploring'
            response.success = True
            response.message = 'Autonomous exploration resumed.'
        elif operation == 'status':
            response.success = True
            response.message = f'Exploration state: {self.state}.'
        else:
            response.success = False
            response.message = f'Unsupported exploration operation: {operation}'
        response.state = self.state
        return response

    def _robot_xy(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map.header.frame_id, 'base_link', rclpy.time.Time()
            )
            return (
                transform.transform.translation.x,
                transform.transform.translation.y,
            )
        except TransformException:
            return None

    def _frontier_target(self):
        grid = self.map
        if grid is None:
            return None
        width = grid.info.width
        height = grid.info.height
        data = grid.data
        frontiers = set()
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                index = y * width + x
                if data[index] >= 0:
                    continue
                neighbors = (
                    data[index - 1], data[index + 1],
                    data[index - width], data[index + width],
                )
                if any(value == 0 for value in neighbors):
                    frontiers.add((x, y))
        if not frontiers:
            return None

        robot = self._robot_xy()
        if robot is None:
            return None
        rx, ry = robot
        origin = grid.info.origin
        resolution = grid.info.resolution

        unvisited = set(frontiers)
        clusters = []
        while unvisited:
            seed = unvisited.pop()
            cluster = {seed}
            pending = [seed]
            while pending:
                x, y = pending.pop()
                for neighbor in ((x-1,y), (x+1,y), (x,y-1), (x,y+1)):
                    if neighbor in unvisited:
                        unvisited.remove(neighbor)
                        cluster.add(neighbor)
                        pending.append(neighbor)
            clusters.append(cluster)

        candidates = []
        for cluster in clusters:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            safe_cells = []
            for fx, fy in cluster:
                for nx, ny in (
                    (fx - 1, fy), (fx + 1, fy),
                    (fx, fy - 1), (fx, fy + 1),
                ):
                    if 0 <= nx < width and 0 <= ny < height:
                        if data[ny * width + nx] == 0:
                            safe_cells.append((nx, ny))
            if not safe_cells:
                continue
            tx = sum(p[0] for p in safe_cells) / len(safe_cells)
            ty = sum(p[1] for p in safe_cells) / len(safe_cells)
            mx = origin.position.x + tx * resolution
            my = origin.position.y + ty * resolution
            key = (round(mx, 2), round(my, 2))
            if key in self.failed_targets:
                continue
            distance = math.hypot(mx - rx, my - ry)
            candidates.append((distance - len(cluster) * resolution * 0.05, mx, my, key))
        if not candidates:
            return None
        candidates.sort()
        return candidates[0][1], candidates[0][2], candidates[0][3]

    def _tick(self):
        if self.state != 'exploring' or self.map is None or self.action_client is None:
            return
        if self.goal is not None:
            return
        target = self._frontier_target()
        if target is None:
            self.state = 'completed'
            self.get_logger().info('No reachable exploration frontiers remain.')
            return
        x, y, key = target
        if not self.action_client.server_is_ready():
            self.state = 'error'
            self.get_logger().error('navigate_to_pose action server is not available.')
            return
        from nav2_msgs.action import NavigateToPose
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map.header.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        self.goal_key = key
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)

    def _goal_response(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.failed_targets.add(getattr(self, 'goal_key', (None, None)))
            self.goal = None
            self.state = 'exploring'
            self.get_logger().warning(f'Navigation goal rejected: {error}')
            return
        if not handle.accepted:
            self.failed_targets.add(getattr(self, 'goal_key', (None, None)))
            self.goal = None
            self.state = 'exploring'
            self.get_logger().warning('Navigation goal was rejected.')
            return
        self.goal = handle
        handle.get_result_async().add_done_callback(self._goal_result)

    def _goal_result(self, future):
        try:
            status = future.result().status
        except Exception as error:
            status = -1
            self.get_logger().warning(f'Could not read navigation result: {error}')
        if status != 4:
            self.failed_targets.add(getattr(self, 'goal_key', (None, None)))
        self.goal = None
        if self.state == 'exploring':
            self.get_logger().info('Exploration goal completed; re-evaluating frontiers.')


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
