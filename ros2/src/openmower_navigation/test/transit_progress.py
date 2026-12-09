"""Verify Nav2 transit progress during measured rotation and a true stall."""

import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath, NavigateToPose
from rclpy.action import ActionClient


def verify_transit_progress(plant):
    client = ActionClient(plant, NavigateToPose, 'navigate_to_pose')
    start_x, start_y, start_yaw = plant.x, plant.y, plant.yaw

    def navigate(yaw):
        # A nearby goal can be within XY tolerance while requiring a pivot.
        pose = plant.pose(start_x + 0.06, start_y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        before = time.monotonic()
        goal = plant.wait(client.send_goal_async(NavigateToPose.Goal(pose=pose)))
        assert goal.accepted
        outcome = plant.wait(goal.get_result_async(), timeout=25)
        return outcome, time.monotonic() - before

    try:
        assert client.wait_for_server(timeout_sec=10)
        plant.linear_response = 0.0
        # Use the commanded yaw rate with slow measured response so a
        # translation-only checker would expire before completing the pivot.
        plant.angular_response = 0.40
        target_yaw = start_yaw + 3.0
        outcome, elapsed = navigate(target_yaw)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED, outcome.result
        assert elapsed > 8.0, elapsed
        assert abs(math.remainder(plant.yaw - target_yaw, 2 * math.pi)) <= 0.20
        assert math.hypot(plant.x - start_x, plant.y - start_y) < 0.01
        print(f'Nav2 transit accepted a measured {plant.yaw - start_yaw:.2f} rad pivot in {elapsed:.1f}s',
              flush=True)

        plant.angular_response = 0.0
        stopped_yaw = plant.yaw
        outcome, elapsed = navigate(start_yaw)
        assert outcome.status == GoalStatus.STATUS_ABORTED, outcome.result
        assert outcome.result.error_code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS, outcome.result
        assert elapsed >= 8.0 and plant.yaw == stopped_yaw
        assert math.hypot(plant.x - start_x, plant.y - start_y) < 0.01
        print(f'Nav2 transit rejected a motionless chassis in {elapsed:.1f}s', flush=True)
    finally:
        plant.linear_response = plant.angular_response = 1.0
        client.destroy()
