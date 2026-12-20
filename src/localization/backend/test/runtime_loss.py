"""Inject unsupported scans on a private ROS domain with the RMUC simulation prior."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String


def simulate(pcd):
    # Synthetic local subset of the prior, not a ray-traced sensor simulation.
    xyz = np.frombuffer(pcd.read_bytes().split(b'DATA binary\n')[1], dtype='<f4').reshape(-1, 3)
    xyz = xyz - [3.4, 9.5, 0.]
    xyz = xyz[np.linalg.norm(xyz, axis=1) < 12.]
    count = 16000
    points = xyz[np.random.default_rng(42).choice(len(xyz), count, replace=False)]
    cloud = PointCloud2(height=1, width=count, point_step=24, row_step=count*24)
    cloud.header.frame_id = 'aft_mapped'
    cloud.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32
                               if i != 5 else PointField.UINT16, count=1)
                    for i, k in enumerate(['x', 'y', 'z', 'intensity', 'time', 'ring'])]

    def packet(offset):
        return np.column_stack([points + offset, np.ones(count), np.linspace(0, .099, count),
                                np.zeros(count)]).astype('float32').tobytes()

    good, broken = packet(0.), packet(45.)
    node = rclpy.create_node('restart_check')
    imu = node.create_publisher(Imu, '/livox/imu', 30)
    lasers = [node.create_publisher(PointCloud2, topic, 5)
              for topic in ['/velodyne_points', '/velodyne_points_aux']]
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    phases, poses, sessions = [], [], set()

    def health(msg):
        data = json.loads(msg.data)
        if data['phase'] == 'NORMAL':
            sessions.add(data['session'])

    def status(msg):
        phases.append(msg.data)
        if msg.data == 'LOST':
            poses.clear()

    node.create_subscription(String, '/odom/status', health, qos)
    node.create_subscription(String, '/localization/status', status, qos)
    node.create_subscription(PoseWithCovarianceStamped, '/initpose', poses.append, 10)
    start = time.monotonic()
    for i in range(5000):
        sample = Imu()
        sample.header.stamp = rclpy.time.Time(nanoseconds=10000000000+i*5000000).to_msg()
        sample.linear_acceleration.z = 9.81
        imu.publish(sample)
        if i % 20 == 0:
            cloud.data = broken if 'NORMAL' in phases and 'LOST' not in phases else good
            cloud.header.stamp = sample.header.stamp
            for laser in lasers:
                laser.publish(cloud)
        rclpy.spin_once(node, timeout_sec=0)
        if 'LOST' in phases and poses and phases[-1] == 'NORMAL':
            pose = poses[-1].pose.pose
            assert len(sessions) == 2 and 'RECOVERING' in phases, (sessions, phases)
            assert np.hypot(pose.position.x-3.4, pose.position.y-9.5) < .15, pose
            assert abs(pose.orientation.w) > .99, pose
            print('PASS runtime restart', phases, pose.position)
            return
        time.sleep(max(0, start+(i+1)*.005-time.monotonic()))
    raise AssertionError((sessions, phases))


if __name__ == '__main__':
    os.environ['ROS_DOMAIN_ID'] = str(160 + os.getpid() % 50)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    pcd = Path(get_package_share_directory('bringup')) / 'map/rmuc_2027.pcd'
    config = get_package_share_directory('adaptive_lio') + '/config/mapping_m_sim.yaml'
    backend = [get_package_prefix('backend') + '/lib/backend/backend_node', '--ros-args',
               '--params-file', get_package_share_directory('backend')+'/config/backend_sim.yaml',
               '-p', 'pcd_file:='+str(pcd), '-p', 'enable_tf_modify:=false',
               '-p', 'auto_initial_pose:=true']
    rclpy.init()
    with tempfile.TemporaryDirectory() as directory:
        with subprocess.Popen(['ros2', 'launch', 'adaptive_lio', 'run.launch.py',
                               'adaptive_lio_cfg_dir:='+config], cwd=directory) as frontend:
            try:
                with subprocess.Popen(backend, cwd=directory) as matcher:
                    try:
                        simulate(pcd)
                    finally:
                        matcher.terminate()
            finally:
                frontend.send_signal(signal.SIGINT)
                rclpy.shutdown()
