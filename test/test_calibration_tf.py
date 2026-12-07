import math
import os
import struct
import subprocess
import sys
import tempfile
import time
import unittest

from geometry_msgs.msg import TransformStamped
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage


EXECUTABLE = sys.argv.pop(1)


class CalibrationTfTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.namespace = f'/calibration_tf_test_{os.getpid()}/{self._testMethodName}'
        self.node = rclpy.create_node('observer', namespace=self.namespace)
        self.addCleanup(self.node.destroy_node)
        self.static_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.dynamic_messages = []
        self.static_messages = []
        self.clouds = []
        self.node.create_subscription(
            TFMessage, self.namespace + '/tf', self.dynamic_messages.append, 100)
        self.node.create_subscription(
            TFMessage, self.namespace + '/tf_static', self.static_messages.append,
            self.static_qos)
        self.node.create_subscription(
            PointCloud2, 'merged_cloud', self.clouds.append, qos_profile_sensor_data)
        self.scan_publishers = [
            self.node.create_publisher(LaserScan, f'laser_{i}', qos_profile_sensor_data)
            for i in (1, 2)]
        self.frames = ['laser_1', 'laser_2']
        self.mount_publisher = self.node.create_publisher(
            TFMessage, self.namespace + '/tf_static', self.static_qos)

    def start_merger(self, use_static=None, enable_calibration=True):
        args = [EXECUTABLE, '--ros-args', '-r', '__ns:=' + self.namespace,
                '-r', '/tf:=' + self.namespace + '/tf',
                '-r', '/tf_static:=' + self.namespace + '/tf_static']
        params = {'target_frame': 'base_link', 'queue_size': 5,
                  'min_height': -1.0, 'tolerance': 0.1,
                  'enable_calibration': enable_calibration}
        if use_static is not None:
            params['use_static_tf'] = use_static
        for name, value in params.items():
            args.extend(['-p', f'{name}:={str(value).lower()}'])
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT)
        self.addCleanup(self.stop_merger)
        self.wait_for(lambda: all(p.get_subscription_count() for p in self.scan_publishers))
        self.publish_mounts()

    def stop_merger(self):
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=5)

    def publish_mounts(self):
        transforms = []
        for frame in self.frames:
            transform = TransformStamped()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = frame
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        self.mount_publisher.publish(TFMessage(transforms=transforms))

    def publish_scans(self):
        stamp = self.node.get_clock().now().to_msg()
        for publisher, frame in zip(self.scan_publishers, self.frames):
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = frame
            scan.angle_min = -0.2
            scan.angle_max = 0.2
            scan.angle_increment = 0.1
            scan.range_min = 0.1
            scan.range_max = 10.0
            scan.ranges = [1.0] * 5
            publisher.publish(scan)

    def wait_for(self, condition, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                self.log.seek(0)
                self.fail('Merger exited:\n' + self.log.read())
            self.publish_scans()
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if condition():
                return
        self.log.seek(0)
        self.fail('Timed out waiting for ROS data:\n' + self.log.read())

    def drive(self, seconds=0.5):
        deadline = time.monotonic() + seconds
        self.wait_for(lambda: time.monotonic() >= deadline, timeout=seconds + 5.0)

    @staticmethod
    def calibration_transforms(messages):
        return [t for msg in messages for t in msg.transforms
                if t.child_frame_id.endswith('_calibrated')]

    def cloud_x(self):
        cloud = self.clouds[-1]
        offset = next(field.offset for field in cloud.fields if field.name == 'x')
        return struct.unpack_from('>f' if cloud.is_bigendian else '<f', cloud.data, offset)[0]

    def set_parameter(self, name, value):
        client = self.node.create_client(
            SetParameters, self.namespace + '/dual_laser_merger/set_parameters')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=5.0))
            request = SetParameters.Request(
                parameters=[Parameter(name, value=value).to_parameter_msg()])
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            self.assertTrue(future.done())
            return future.result().results[0]
        finally:
            self.node.destroy_client(client)

    def test_default_dynamic(self):
        self.start_merger()
        self.wait_for(lambda: len(self.clouds) >= 5)
        before = len(self.calibration_transforms(self.dynamic_messages))
        self.drive()
        self.assertGreater(len(self.calibration_transforms(self.dynamic_messages)), before)
        self.assertFalse(self.calibration_transforms(self.static_messages))

    def test_static_updates_and_late_subscriber(self):
        self.start_merger(use_static=True)
        self.wait_for(lambda: len(self.clouds) >= 5 and
                      len(self.calibration_transforms(self.static_messages)) >= 2)
        self.assertAlmostEqual(self.cloud_x(), math.cos(-0.2), places=5)
        self.drive()
        before = len(self.static_messages)
        cloud_count = len(self.clouds)
        self.drive()
        self.assertGreater(len(self.clouds), cloud_count)
        self.assertEqual(len(self.static_messages), before)
        self.assertFalse(self.calibration_transforms(self.dynamic_messages))

        late_messages = []
        self.node.create_subscription(
            TFMessage, self.namespace + '/tf_static', late_messages.append, self.static_qos)
        self.wait_for(lambda: len(self.calibration_transforms(late_messages)) >= 2)
        self.assertEqual(
            {t.child_frame_id for t in self.calibration_transforms(late_messages)},
            {'laser_1_calibrated', 'laser_2_calibrated'})

        self.assertTrue(self.set_parameter('laser_1_x_offset', 0.25).successful)
        self.wait_for(lambda: abs(self.cloud_x() - math.cos(-0.2) - 0.25) < 1e-5 and
                      len(self.static_messages) > before)
        self.assertEqual(len(self.static_messages), before + 1)
        latest = self.calibration_transforms(self.static_messages)[-2:]
        self.assertEqual(next(t.transform.translation.x for t in latest
                              if t.child_frame_id == 'laser_1_calibrated'), 0.25)
        self.drive()
        self.assertEqual(len(self.static_messages), before + 1)
        self.assertFalse(self.set_parameter('use_static_tf', False).successful)

    def test_static_calibration_disabled(self):
        self.start_merger(use_static=True, enable_calibration=False)
        self.wait_for(lambda: len(self.clouds) >= 5)
        self.drive()
        before = len(self.static_messages)
        self.assertTrue(self.set_parameter('laser_1_x_offset', 0.25).successful)
        self.drive()
        self.assertEqual(len(self.static_messages), before)
        self.assertAlmostEqual(self.cloud_x(), math.cos(-0.2), places=5)
        self.assertTrue(self.set_parameter('enable_calibration', True).successful)
        self.wait_for(lambda: abs(self.cloud_x() - math.cos(-0.2) - 0.25) < 1e-5 and
                      len(self.static_messages) == before + 1)

    def test_static_input_frame_change(self):
        self.start_merger(use_static=True)
        self.wait_for(lambda: len(self.clouds) >= 5)
        self.frames[0] = 'laser_1_new'
        self.publish_mounts()
        before = len(self.clouds)
        self.wait_for(lambda: len(self.clouds) > before and any(
            t.child_frame_id == 'laser_1_new_calibrated'
            for t in self.calibration_transforms(self.static_messages)))
        self.drive()
        before = len(self.static_messages)
        self.drive()
        self.assertEqual(len(self.static_messages), before)


if __name__ == '__main__':
    unittest.main()
