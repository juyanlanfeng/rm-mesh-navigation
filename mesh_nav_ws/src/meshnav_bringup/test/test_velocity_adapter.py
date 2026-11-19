"""Exercise the chassis velocity interface using isolated ROS topics."""

from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped
import rclpy


def test_velocity_forwarding_and_stop():
    namespace = '/velocity_test_' + uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node('driver', namespace=namespace)
    publisher = node.create_publisher(TwistStamped, 'input', 1)
    received = []
    node.create_subscription(Twist, 'output', received.append, 10)
    path = Path(get_package_prefix('meshnav_bringup')) / 'lib/meshnav_bringup/cmd_vel_adapter'
    process = subprocess.Popen([
        str(path), '--ros-args', '-r', '__ns:=' + namespace,
        '-p', 'input_topic:=input', '-p', 'output_topic:=output',
        '-p', 'timeout_s:=0.35', '-p', 'max_stamp_age_s:=1.0',
    ])

    def wait_until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert process.poll() is None
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=0.02)

    def command():
        msg = TwistStamped()
        msg.header.frame_id = '/base_footprint'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = 0.1, -0.2, 0.3
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = 0.4, -0.5, 0.6
        return msg

    def forward():
        msg = command()
        received.clear()
        publisher.publish(msg)
        wait_until(lambda: msg.twist in received)
        return msg

    try:
        wait_until(lambda: publisher.get_subscription_count() == 1 and Twist() in received)
        forward()
        wait_until(lambda: received[-1] == Twist())
        for invalid in ('frame', 'nonfinite', 'zero_stamp', 'stale', 'future', 'duplicate'):
            previous = forward()
            msg = command()
            if invalid == 'frame':
                msg.header.frame_id = 'map'
            elif invalid == 'nonfinite':
                msg.twist.angular.z = float('nan')
            elif invalid == 'zero_stamp':
                msg.header.stamp.sec = msg.header.stamp.nanosec = 0
            elif invalid == 'stale':
                msg.header.stamp.sec -= 2
            elif invalid == 'future':
                msg.header.stamp.sec += 2
            else:
                msg.header.stamp = previous.header.stamp
            received.clear()
            publisher.publish(msg)
            # Rejection stops motion before the ordinary reception timeout.
            wait_until(lambda: Twist() in received, timeout=0.25)
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()
    assert process.returncode == 0
