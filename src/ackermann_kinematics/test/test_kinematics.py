"""Send /cmd_vel to the compiled node and check the wheel commands it publishes."""

import math
import os
import subprocess
import time
import uuid

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

WHEELBASE = 0.3187
PIVOT_TRACK = 0.3118 - 2 * 0.0369
REAR_TRACK = 0.3118
WHEEL_RADIUS = 0.063
MAX_STEERING = 0.261799


def test_kinematics():
    prefix = '/kinematics_check_' + uuid.uuid4().hex
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('kinematics_check', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    steering = []
    wheels = []
    cmd_pub = node.create_publisher(Twist, prefix + '/cmd_vel', 10)
    node.create_subscription(
        Float64MultiArray, prefix + '/steering', lambda m: steering.append(list(m.data)), 10)
    node.create_subscription(
        Float64MultiArray, prefix + '/wheels', lambda m: wheels.append(list(m.data)), 10)
    process = subprocess.Popen([
        os.environ['KINEMATICS_EXECUTABLE'], '--ros-args',
        # Fast steering so one command reaches the target; short timeout for the stop test.
        '-p', 'max_steering_rate:=100.0',
        '-p', 'command_timeout:=0.3',
        '-r', '/cmd_vel:=' + prefix + '/cmd_vel',
        '-r', '/steering_controller/commands:=' + prefix + '/steering',
        '-r', '/wheel_velocity_controller/commands:=' + prefix + '/wheels',
    ])

    def spin(duration=0.1):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)

    def send(speed, turn_rate):
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = turn_rate
        cmd_pub.publish(msg)
        spin()

    try:
        deadline = time.monotonic() + 10
        while cmd_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            assert process.poll() is None
            spin()
        spin(0.3)

        # Straight ahead: no steering, both wheels at speed / radius.
        send(0.5, 0.0)
        assert steering[-1] == pytest.approx([0.0, 0.0])
        assert wheels[-1] == pytest.approx([0.5 / WHEEL_RADIUS] * 2)

        # Left turn while already driving forward: the wheels keep driving.
        send(0.5, 0.3)
        middle = math.atan(WHEELBASE * 0.3 / 0.5)
        tan_middle = math.tan(middle)
        left, right = steering[-1]
        assert left == pytest.approx(math.atan2(
            WHEELBASE * tan_middle, WHEELBASE - PIVOT_TRACK / 2 * tan_middle))
        assert right == pytest.approx(math.atan2(
            WHEELBASE * tan_middle, WHEELBASE + PIVOT_TRACK / 2 * tan_middle))
        assert left > right > 0.0  # The inside (left) wheel turns more.
        factor = REAR_TRACK / (2 * WHEELBASE) * tan_middle
        assert wheels[-1] == pytest.approx([
            0.5 / WHEEL_RADIUS * (1 - factor), 0.5 / WHEEL_RADIUS * (1 + factor)])

        # Very tight turn: the inside wheel stops at max_steering_angle.
        send(0.1, 5.0)
        assert steering[-1][0] == pytest.approx(MAX_STEERING)

        # No commands for longer than command_timeout: wheels stop, steering stays.
        held_steering = steering[-1]
        spin(0.6)
        assert wheels[-1] == pytest.approx([0.0, 0.0])
        assert steering[-1] == pytest.approx(held_steering)

        # Start again turning right. The steering points left, so the first
        # command only starts turning it and the wheels wait at zero.
        send(0.5, -0.3)
        assert wheels[-1] == pytest.approx([0.0, 0.0])
        # Once the steering has reached the target, the wheels drive.
        send(0.5, -0.3)
        assert steering[-1][0] < 0.0 and steering[-1][1] < 0.0
        assert wheels[-1][0] > 0.0 and wheels[-1][1] > 0.0

        # NaN command: stop at once.
        send(0.5, 0.0)
        send(float('nan'), 0.0)
        assert wheels[-1] == pytest.approx([0.0, 0.0])
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
