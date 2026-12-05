#!/usr/bin/env python3
"""
16-channel virtual IR reflectance sensor array (ROS 2 Humble).

Replaces the downward-looking camera with 16 virtual IR channels positioned at
the PCB optical centers (ir_channel_01..16 in Untitled.urdf), sampling the
arena floor texture from Gazebo's bridged dynamic model pose:

    /world/<world>/dynamic_pose/info (tf2_msgs/TFMessage) <- from Gazebo via ros_gz_bridge
    /line_sensors     (std_msgs/Float32MultiArray) -> 16 values, 1.0 = white floor, 0.0 = black line
    /ir_reflectance   (std_msgs/Float32MultiArray) -> 16 reflectance*gain values
    /line_position    (std_msgs/Float32)           -> line position across the IR bar in metres,
                                                      + = line to the robot's LEFT, - = RIGHT,
                                                      NaN = line lost / ambiguous / out of range
    /krpy_ir/pose     (geometry_msgs/Pose)         -> robot world pose used for sampling
    /krpy_ir/state    (std_msgs/String)            -> tracking / lost / ambiguous / out_of_range / waiting_pose

Channel 0 is the left-most sensor (+y = +0.0813 m), channel 15 the right-most (-y = -0.0813 m).

Run:
    python3 line_sensor_node.py --ros-args -p use_sim_time:=true \
      -p arena_texture:=/home/zmerrr/Line-Follower/worlds/Arena_KRPY_Separuh/assets/arena_track.png
"""

import json
import math
import os
import sys
from threading import Lock
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, Quaternion
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reflectance_model import (
    CHANNEL_COUNT,
    ReflectanceFloor,
    classify_pattern,
    extract_clusters,
    locate_line,
    rotation_matrix,
)


class LineSensorNode(Node):
    def __init__(self):
        super().__init__('line_sensor_node')

        default_texture = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'worlds', 'Arena_KRPY_Separuh', 'assets', 'arena_track.png',
        )

        self.declare_parameter('arena_texture', default_texture)
        self.declare_parameter('robot_name', 'line_follower')
        self.declare_parameter('pose_topic', '/world/arena_krpy_merah/dynamic_pose/info')
        self.declare_parameter('floor_width', 3.3)
        self.declare_parameter('floor_height', 4.4)
        self.declare_parameter('update_rate', 30.0)
        self.declare_parameter('line_mode', 'dark')
        self.declare_parameter('threshold', 0.5)
        self.declare_parameter('noise_sigma', 0.0)
        self.declare_parameter('noise_seed', 925)

        seed = int(self.get_parameter('noise_seed').value)
        self.generator = np.random.default_rng(seed)
        self.last_seed = seed
        self.add_on_set_parameters_callback(self.validate)

        texture = str(self.get_parameter('arena_texture').value)
        floor_width = float(self.get_parameter('floor_width').value)
        floor_height = float(self.get_parameter('floor_height').value)
        self.robot_name = str(self.get_parameter('robot_name').value)
        self.pose_topic = str(self.get_parameter('pose_topic').value)
        update_rate = max(1.0, float(self.get_parameter('update_rate').value))

        self.floor = ReflectanceFloor(texture, floor_width=floor_width, floor_height=floor_height)

        self.sensors_pub = self.create_publisher(Float32MultiArray, '/line_sensors', 10)
        self.intensity_pub = self.create_publisher(Float32MultiArray, '/ir_reflectance', 10)
        self.pos_pub = self.create_publisher(Float32, '/line_position', 10)
        self.model_pose_pub = self.create_publisher(Pose, '/krpy_ir/pose', 10)
        self.state_pub = self.create_publisher(String, '/krpy_ir/state', 10)
        self.pattern_pub = self.create_publisher(String, '/ir_pattern', 10)

        self.prev_mask = np.zeros(CHANNEL_COUNT, dtype=bool)
        self.lock = Lock()
        self.pose = None
        self.create_subscription(TFMessage, self.pose_topic, self.on_pose_tf, 10)
        self.create_timer(1.0 / update_rate, self.update)

        self.get_logger().info(
            f'{CHANNEL_COUNT} virtual IR channels ready ({update_rate:.0f} Hz), '
            f'waiting for pose of "{self.robot_name}" on {self.pose_topic}')

    def validate(self, updates):
        for parameter in updates:
            if parameter.name == 'noise_sigma' and not 0.0 <= parameter.value <= 0.05:
                return SetParametersResult(successful=False, reason='noise_sigma harus dalam 0–0.05')
            if parameter.name == 'noise_seed' and parameter.value < 0:
                return SetParametersResult(successful=False, reason='noise_seed harus nonnegatif')
            if parameter.name in ('arena_texture', 'floor_width', 'floor_height', 'pose_topic', 'robot_name'):
                return SetParametersResult(successful=False, reason=f'{parameter.name} dibaca saat launch')
            if parameter.name == 'line_mode' and parameter.value not in ('dark', 'bright'):
                return SetParametersResult(successful=False, reason='line_mode harus dark atau bright')
            if parameter.name == 'threshold' and not 0.0 < parameter.value < 1.0:
                return SetParametersResult(successful=False, reason='threshold harus di antara 0 dan 1')
        return SetParametersResult(successful=True)

    def on_pose_tf(self, msg):
        for tf in msg.transforms:
            frame = tf.child_frame_id
            if frame == self.robot_name or frame.endswith('/' + self.robot_name):
                t = tf.transform.translation
                q = tf.transform.rotation
                xyz = (float(t.x), float(t.y), float(t.z))
                quat = (float(q.w), float(q.x), float(q.y), float(q.z))
                with self.lock:
                    self.pose = (monotonic(), xyz, quat)
                break

    def update(self):
        with self.lock:
            pose = self.pose
        state = 'waiting_pose'
        pattern = 'OUT_OF_RANGE'
        clusters = []
        mode = str(self.get_parameter('line_mode').value)
        error = math.nan
        values, intensity = np.zeros(CHANNEL_COUNT), np.zeros(CHANNEL_COUNT)

        if pose and monotonic() - pose[0] < 0.5:
            rotation = rotation_matrix(*pose[2])
            if rotation is not None and all(math.isfinite(v) for v in pose[1]):
                x, y, z = pose[1]
                qw, qx, qy, qz = pose[2]
                self.model_pose_pub.publish(
                    Pose(
                        position=Point(x=x, y=y, z=z),
                        orientation=Quaternion(w=qw, x=qx, y=qy, z=qz),
                    )
                )
                signal, valid = self.floor.read(np.asarray(pose[1]), rotation)
                values, intensity = signal
                sigma = float(self.get_parameter('noise_sigma').value)
                if sigma > 0.0:
                    seed = int(self.get_parameter('noise_seed').value)
                    if seed != self.last_seed:
                        self.generator = np.random.default_rng(seed)
                        self.last_seed = seed
                    values = np.clip(values + self.generator.normal(0.0, sigma, CHANNEL_COUNT), 0.0, 1.0)
                thresh = float(self.get_parameter('threshold').value)
                error, state = locate_line(values, valid, mode, thresh)
                clusters, self.prev_mask = extract_clusters(values, valid, mode, thresh, self.prev_mask)
                pattern = classify_pattern(values, valid, clusters, mode)

        self.sensors_pub.publish(Float32MultiArray(data=values.tolist()))
        self.intensity_pub.publish(Float32MultiArray(data=intensity.tolist()))
        self.pos_pub.publish(Float32(data=float(error)))
        self.state_pub.publish(String(data=state))
        self.pattern_pub.publish(String(data=json.dumps({
            'pattern': pattern,
            'polarity': mode,
            'active_count': sum(c['width'] for c in clusters),
            'clusters': clusters,
        })))


def main():
    rclpy.init()
    node = LineSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown() if rclpy.ok() else None


if __name__ == '__main__':
    main()
