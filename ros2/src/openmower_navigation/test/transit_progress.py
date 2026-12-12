"""Verify Nav2 transit progress during measured rotation and a true stall."""

import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath, NavigateToPose
from rclpy.action import ActionClient


def verify_transit_progress(plant):
    """Distinguish slow measured rotation from a stalled navigation goal."""
    client = ActionClient(plant, NavigateToPose, 'navigate_to_pose')
    start_x, start_y, start_yaw = plant.x, plant.y, plant.yaw

    def navigate(x, yaw):
        """Return the goal result, elapsed time and measured trajectory."""
        pose = plant.pose(x, start_y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        before = time.monotonic()
        measured = []

        def record(_):
            """Sample the plant pose when navigation feedback arrives."""
            measured.append((time.monotonic() - before, plant.x, plant.y, plant.yaw))

        goal = plant.wait(client.send_goal_async(NavigateToPose.Goal(pose=pose), feedback_callback=record))
        assert goal.accepted
        try:
            outcome = plant.wait(goal.get_result_async(), timeout=30)
        except TimeoutError as error:
            raise AssertionError(f'No transit result from pose ({plant.x}, {plant.y}, {plant.yaw})') from error
        return outcome, time.monotonic() - before, measured

    try:
        assert client.wait_for_server(timeout_sec=10)
        # Use the commanded yaw rate with slow measured response so a
        # translation-only checker would expire before reaching the nearby goal behind it.
        plant.angular_response = 0.40
        target_yaw = start_yaw + math.pi
        outcome, elapsed, measured = navigate(start_x - 0.16, target_yaw)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED, outcome.result
        assert elapsed > 8.0, elapsed
        assert abs(math.remainder(plant.yaw - target_yaw, 2 * math.pi)) <= 0.20
        initial_pivot = [(x, y, yaw) for stamp, x, y, yaw in measured if 7.5 <= stamp <= 8.5]
        assert initial_pivot, measured
        translation = max(math.hypot(x - start_x, y - start_y) for x, y, _ in initial_pivot)
        rotation = abs(initial_pivot[-1][2] - start_yaw)
        assert translation < 0.08 and rotation > 0.40, (translation, rotation)
        print(f'Nav2 transit accepted a measured {plant.yaw - start_yaw:.2f} rad pivot and reached its goal '
              f'in {elapsed:.1f}s', flush=True)

        plant.linear_response = plant.angular_response = 0.0
        stopped_x, stopped_y, stopped_yaw = plant.x, plant.y, plant.yaw
        outcome, elapsed, _ = navigate(stopped_x + 0.16, start_yaw)
        assert outcome.status == GoalStatus.STATUS_ABORTED, outcome.result
        assert outcome.result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS, outcome.result
        assert elapsed >= 8.0 and plant.yaw == stopped_yaw
        assert (plant.x, plant.y) == (stopped_x, stopped_y)
        print(f'Nav2 transit rejected a motionless chassis in {elapsed:.1f}s', flush=True)
    finally:
        plant.linear_response = plant.angular_response = 1.0
        client.destroy()
