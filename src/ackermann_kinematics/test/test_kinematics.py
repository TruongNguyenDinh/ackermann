"""Send /cmd_vel to the compiled node and check the wheel commands it publishes."""

import contextlib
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
MAX_STEERING = 0.436332


@contextlib.contextmanager
def kinematics_node(*params):
    """Start the node with extra parameters; yield send(), spin() and the received messages."""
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
    args = [os.environ['KINEMATICS_EXECUTABLE'], '--ros-args']
    for param in params:
        args += ['-p', param]
    process = subprocess.Popen(args + [
        '-r', '/cmd_vel:=' + prefix + '/cmd_vel',
        '-r', '/steering_controller/commands:=' + prefix + '/steering',
        '-r', '/wheel_velocity_controller/commands:=' + prefix + '/wheels',
    ])

    def spin(duration=0.1):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)

    def send(speed, turn_rate, duration=0.1):
        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = turn_rate
        cmd_pub.publish(msg)
        spin(duration)

    try:
        deadline = time.monotonic() + 10
        while cmd_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            assert process.poll() is None
            spin()
        spin(0.3)
        yield send, spin, steering, wheels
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


def car_speed(wheel_msg):
    """Car speed in m/s from the two rear wheel speeds."""
    return (wheel_msg[0] + wheel_msg[1]) / 2 * WHEEL_RADIUS


def test_kinematics():
    # Fast steering so one update reaches the target; short timeout for the stop test.
    params = ('max_steering_rate:=100.0', 'command_timeout:=0.3')
    with kinematics_node(*params) as (send, spin, steering, wheels):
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
        # update only turns it and the wheels wait at zero; then they drive.
        first = len(wheels)
        send(0.5, -0.3)
        assert wheels[first] == pytest.approx([0.0, 0.0])
        assert steering[-1][0] < 0.0 and steering[-1][1] < 0.0
        assert wheels[-1][0] > 0.0 and wheels[-1][1] > 0.0

        # NaN command: stop at once.
        send(0.5, 0.0)
        send(float('nan'), 0.0)
        assert wheels[-1] == pytest.approx([0.0, 0.0])


def test_gradual_speed_and_steering():
    params = ('max_acceleration:=1.0', 'max_deceleration:=2.0',
              'max_steering_rate:=0.5', 'command_timeout:=0.3')
    with kinematics_node(*params) as (send, spin, steering, wheels):
        # Gas pedal: one command, and the speed climbs at about 1 m/s^2.
        first = len(wheels)
        send(0.5, 0.0, duration=0.25)
        assert car_speed(wheels[first]) < 0.05
        assert 0.1 < car_speed(wheels[-1]) < 0.4
        speeds = [car_speed(w) for w in wheels[first:]]
        assert speeds == sorted(speeds)

        # Steering turns at about 0.5 rad/s instead of jumping to the target.
        send(0.5, 0.3, duration=0.1)
        target_left = steering_for(math.atan(WHEELBASE * 0.3 / 0.5))[0]
        assert 0.0 < steering[-1][0] < target_left

        # Commands stop: after command_timeout the car slows down, not at once.
        last_speed = car_speed(wheels[-1])
        before_stop = len(wheels)
        spin(1.0)
        stopping = [car_speed(w) for w in wheels[before_stop:]]
        assert stopping[-1] == pytest.approx(0.0)
        assert any(0.0 < v < last_speed for v in stopping)


def steering_for(middle):
    """Front wheel angles [left, right] for a middle steering angle."""
    tan_middle = math.tan(middle)
    return [
        math.atan2(WHEELBASE * tan_middle, WHEELBASE - PIVOT_TRACK / 2 * tan_middle),
        math.atan2(WHEELBASE * tan_middle, WHEELBASE + PIVOT_TRACK / 2 * tan_middle)]
