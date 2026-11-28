"""Opt-in preflight of real Nav2/Gazebo, independent of learner BT code."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter


def main():
    os.environ.update(ROS_DOMAIN_ID='227', ROS_LOCALHOST_ONLY='1',
                      ROS_LOG_DIR='/tmp/bt-nav2-preflight-ros', RCUTILS_COLORIZED_OUTPUT='0')
    log_path = Path('/tmp/bt-nav2-preflight.log')
    log = log_path.open('w')
    process = subprocess.Popen(
        ['ros2', 'launch', 'behavior_tree_ros', 'nav2_lesson.launch.py',
         'use_rviz:=false', 'gazebo_port:=11366'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = None
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('nav2_environment_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        lifecycle = node.create_client(GetState, '/bt_navigator/get_state')
        poses = []
        odometry = []
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda msg: poses.append(msg.pose.pose), 10)
        node.create_subscription(Odometry, '/odom', lambda msg: odometry.append(msg.pose.pose), 10)

        def wait_for(predicate, seconds):
            end = time.monotonic() + seconds
            while not predicate():
                if process.poll() is not None:
                    raise RuntimeError('Nav2 launch exited')
                if time.monotonic() >= end:
                    raise TimeoutError('Nav2 preflight timed out; inspect ' + str(log_path))
                rclpy.spin_once(node, timeout_sec=0.1)

        wait_for(lambda: lifecycle.service_is_ready() and client.server_is_ready() and poses and odometry, 90)
        activation_deadline = time.monotonic() + 60
        while True:
            state = lifecycle.call_async(GetState.Request())
            wait_for(state.done, 5)
            if state.result().current_state.id == 3:
                break
            if time.monotonic() >= activation_deadline:
                raise TimeoutError('BT Navigator did not activate')
            rclpy.spin_once(node, timeout_sec=0.2)
        start = odometry[-1].position
        print('READY: localization, odometry and active /navigate_to_pose', flush=True)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = -1.5
        goal.pose.pose.position.y = -0.5
        goal.pose.pose.orientation.w = 1.0
        feedback = []
        accepted = client.send_goal_async(goal, feedback_callback=lambda msg: feedback.append(msg.feedback.distance_remaining))
        wait_for(accepted.done, 10)
        assert accepted.result().accepted, 'Nav2 rejected preflight goal'
        result = accepted.result().get_result_async()
        wait_for(result.done, 60)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, 'Nav2 did not succeed'
        end = odometry[-1].position
        moved = math.hypot(end.x - start.x, end.y - start.y)
        assert moved > 0.1 and feedback, 'Expected actual simulated movement and feedback'
        print(f'PASS: Nav2 SUCCEEDED; odometry displacement={moved:.3f} m; feedback={len(feedback)}', flush=True)
    except Exception:
        log.flush()
        print('\n'.join(log_path.read_text(errors='replace').splitlines()[-60:]), flush=True)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        # Only stop processes launched in this probe's own session.
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        log.close()


if __name__ == '__main__':
    main()
