# Unit test of nav2_tilt_costmap_plugin::TiltLayer (T2 in docs/NAV2_DESCRIPTION_PORT_PLAN.md):
# a standalone nav2_costmap_2d node with only the tilt layer, a synthetic PointCloud2 in the
# costmap frame with flat ground, a 0.3 m step and a 20 deg ramp. Checks the published
# OccupancyGrid: flat = free, step edge = lethal, ramp = intermediate cost.
import time
import unittest

import launch
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.markers
from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

RES = 0.1
STEP_X, STEP_H = 3.0, 0.3
RAMP_X0, RAMP_DEG = 5.0, 20.0


def synthetic_cloud(stamp):
    xs, ys = np.meshgrid(np.arange(0.0, 8.0, 0.05), np.arange(-2.0, 2.0, 0.05))
    x, y = xs.ravel(), ys.ravel()
    z = np.zeros_like(x)
    z[x >= STEP_X] = STEP_H
    ramp = x >= RAMP_X0
    z[ramp] = STEP_H + (x[ramp] - RAMP_X0) * np.tan(np.radians(RAMP_DEG))
    pts = np.stack([x, y, z], axis=1).astype(np.float32)
    header = Header(stamp=stamp, frame_id='odom_2d')
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate('xyz')]
    return point_cloud2.create_cloud(header, fields, pts.tolist())


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    tf = Node(package='tf2_ros', executable='static_transform_publisher',
              arguments=['--frame-id', 'odom_2d', '--child-frame-id', 'rover_2d'])
    costmap = Node(
        package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap', output='screen',
        parameters=[{
            'global_frame': 'odom_2d', 'robot_base_frame': 'rover_2d',
            'rolling_window': False, 'width': 10, 'height': 6, 'resolution': RES,
            'origin_x': -1.0, 'origin_y': -3.0,
            'update_frequency': 5.0, 'publish_frequency': 5.0,
            'always_send_full_costmap': True,
            'robot_radius': 0.3,
            'plugins': ['tilt_layer'],
            'tilt_layer.plugin': 'nav2_tilt_costmap_plugin::TiltLayer',
            'tilt_layer.topic': '/cloud', 'tilt_layer.frame': 'odom_2d',
            'tilt_layer.alpha_min': 10.0, 'tilt_layer.alpha_max': 33.0,
            'tilt_layer.min_height': 0.05, 'tilt_layer.max_height': 0.2,
            'tilt_layer.z_max_filter': 100.0, 'tilt_layer.dh_radius': 2,
        }])
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager_costmap', output='screen',
                   parameters=[{'autostart': True, 'node_names': ['costmap'],
                                'bond_timeout': 0.0}])
    return launch.LaunchDescription(
        [tf, costmap, manager, launch_testing.actions.ReadyToTest()]), {}


class TestTiltLayer(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_tilt_layer')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def cell(self, grid, x, y):
        i = int((x - grid.info.origin.position.x) / grid.info.resolution)
        j = int((y - grid.info.origin.position.y) / grid.info.resolution)
        self.assertTrue(0 <= i < grid.info.width and 0 <= j < grid.info.height, (x, y))
        return grid.data[j * grid.info.width + i]

    def test_slope_and_step_costs(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grids = []
        # standalone nav2_costmap_2d node 'costmap' without namespace publishes '/costmap';
        # inside a namespace (local_costmap/local_costmap) it would be '/costmap/costmap'
        for topic in ('/costmap', '/costmap/costmap'):
            self.node.create_subscription(OccupancyGrid, topic, grids.append, qos)
        pub = self.node.create_publisher(PointCloud2, '/cloud', 10)

        def marked(g):
            return self.cell(g, STEP_X, 0.0) >= 99
        end = time.time() + 60.0
        while time.time() < end and not (grids and marked(grids[-1])):
            pub.publish(synthetic_cloud(self.node.get_clock().now().to_msg()))
            rclpy.spin_once(self.node, timeout_sec=0.2)
        seen = [t for t, types in self.node.get_topic_names_and_types()
                if 'nav_msgs/msg/OccupancyGrid' in types]
        self.assertTrue(grids, f'no costmap OccupancyGrid received; visible grid topics: {seen}')
        g = grids[-1]
        self.assertTrue(marked(g), f'step edge not lethal: {self.cell(g, STEP_X, 0.0)}')
        for x in (1.0, 1.5, 2.0):
            self.assertEqual(self.cell(g, x, 0.0), 0, f'flat ground at x={x} should be free')
        for x in (4.0, 4.5):
            self.assertEqual(self.cell(g, x, 0.0), 0, f'plateau at x={x} should be free')
        ramp = self.cell(g, 6.5, 0.0)
        self.assertTrue(0 < ramp < 99, f'20 deg ramp should get intermediate cost, got {ramp}')
        # the step edge must be lethal across the whole width, not just at y=0
        for y in (-1.0, 1.0):
            self.assertGreaterEqual(self.cell(g, STEP_X, y), 99, f'step edge at y={y}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
