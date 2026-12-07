#!/usr/bin/env python3
"""
PID Line Follower (ROS 2 Humble).

16-channel virtual IR (/line_sensors) and wheel odometry (/odom) 
to run either:
  1. Reactive PID mode (when plan_file is empty), or
  2. Competitive Index/Mission PID mode (when plan_file points to a YAML plan
     such as config/krpy_pid_plan.yaml) with:
       - 16-IR hysteresis cluster extraction & branch selection (left/center/right)
       - Automatic & per-step polarity switching (dark <-> bright)
       - Junction / inverted-box / end-of-line triggers gated by wheel odometry
       - Post-junction axle alignment (post_advance_m) before turns
       - Damped encoder-controlled in-place turns with optional IR lock-on
       - Heading-hold gap coasting across dashed lines & arena gaps
       - Per-step speed/gain scheduling, pre-braking, steering filter, lateral
         acceleration cap, and max wheel speed limit

Enable / disable:
    ros2 topic pub --once /line_follow_enable std_msgs/msg/Bool "{data: true}"
    ros2 topic pub --once /line_follow_enable std_msgs/msg/Bool "{data: false}"

Live runtime gain tuning (applies on the next control step):
    ros2 param set /line_pid kp 3.5
    ros2 param set /line_pid ki 0.0
    ros2 param set /line_pid kd 0.05
"""

import json
import math
import os
import sys

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reflectance_model import (
    CHANNEL_COUNT,
    HALF_SPAN,
    classify_pattern,
    extract_clusters,
    select_line_position,
)

GAIN_NAMES = ("kp", "ki", "kd")


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class PidMissionCore:
    def __init__(self, cfg, plan_data=None, logger=None):
        self.cfg = dict(cfg)
        self.logger = logger
        self.plan_data = plan_data
        self.presets = (plan_data or {}).get("presets", {})
        self.steps = (plan_data or {}).get("steps", [])
        self.mission_mode = bool(self.steps)

        # Base gains (may be tuned at runtime via set_gains)
        self.base_gains = (
            float(cfg.get("kp", 3.5)),
            float(cfg.get("ki", 0.0)),
            float(cfg.get("kd", 0.05)),
        )
        self.gain_override = None 

        self.half_span = float(cfg.get("half_span", HALF_SPAN))
        self.integral_limit = float(cfg.get("integral_limit", 0.5))
        self.d_filter = float(cfg.get("d_filter", 0.80))
        self.k_gyro = float(cfg.get("k_gyro", 0.12))
        self.error_curve = float(cfg.get("error_curve", 0.35))
        self.base_speed = float(cfg.get("base_speed", 0.80))
        self.min_speed = float(cfg.get("min_speed", 0.04))
        self.slow_gain = float(cfg.get("slow_gain", 0.88))
        self.max_angular = float(cfg.get("max_angular", 5.0))
        self.angular_accel = float(cfg.get("angular_accel", 12.0))
        self.brake_decel = float(cfg.get("brake_decel", 1.10))
        self.steering_tau = float(cfg.get("steering_tau", 0.070))
        self.steering_deadband = float(cfg.get("steering_deadband", 0.015))
        self.v_tau = float(cfg.get("v_tau", 0.070))
        self.w_tau = float(cfg.get("w_tau", 0.050))
        self.max_lin_accel = float(cfg.get("max_lin_accel", 1.40))
        self.max_ang_accel = float(cfg.get("max_ang_accel", 9.0))
        self.lateral_limit = float(cfg.get("lateral_limit", 0.92))
        self.wheel_speed = float(cfg.get("wheel_speed", 1.25))
        self.half_track = float(cfg.get("wheel_separation", 0.140)) / 2.0
        self.lost_timeout = float(cfg.get("lost_timeout", 2.5))
        self.lost_turn_speed = float(cfg.get("lost_turn_speed", 3.5))

        self.reset_all()

    def log(self, msg):
        if self.logger is not None:
            self.logger(msg)

    def set_gains(self, kp, ki, kd):
        gains = (float(kp), float(ki), float(kd))
        if gains != self.base_gains:
            self.base_gains = gains
            self.gain_override = gains
            self.reset_pid_state()

    def _soft_reset_pid_state(self):
        self.integral = 0.0
        self.prev_error = None
        self.d_term = 0.0
        self.lost_since = None

    def reset_pid_state(self):
        self._soft_reset_pid_state()
        self.prev_time = None
        self.steering = 0.0

    def reset_all(self):
        self.reset_pid_state()
        self.out_v = 0.0
        self.out_w = 0.0
        self.prev_shape_time = None
        self.ir_mask = np.zeros(CHANNEL_COUNT, dtype=bool)
        self.prev_y = 0.0
        self.last_side = 1.0
        self.hold_yaw = None
        self.aligned_yaw = None
        self.aligned_ticks = 0
        self.finished = False
        self.started_at = None
        self.yaw_ref = None
        self.step_index = 0
        self.step_start_dist = 0.0
        self.step_start_yaw = 0.0
        self.step_yaw_accum = 0.0
        self.prev_odom_yaw = None
        self.step_entered_at = None
        self.gap_start_dist = None
        self.lost_trigger_since = None
        self.confirm_count = 0
        self.post_adv_start_dist = None
        self.turn_target_yaw = None
        self.turn_dir = 0.0
        self.active_polarity = "dark"
        self.last_pattern = "LOST"
        self.last_mode = "idle"
        self.last_error = 0.0

    def _enter_step(self, idx, now, odom_dist, odom_yaw):
        self.step_index = idx
        self.step_start_dist = odom_dist
        self.step_start_yaw = odom_yaw
        self.step_yaw_accum = 0.0
        self.step_entered_at = now
        self.gap_start_dist = None
        self.lost_trigger_since = None
        self.confirm_count = 0
        self.post_adv_start_dist = None
        self.turn_target_yaw = None
        self.turn_dir = 0.0
        self.hold_yaw = odom_yaw
        self.aligned_yaw = None
        self.aligned_ticks = 0
        self._soft_reset_pid_state()

        if idx >= len(self.steps):
            self.finished = True
            self.last_mode = "finished"
            elapsed = (now - self.started_at) if self.started_at is not None else 0.0
            self.log(f"PID MISSION FINISHED in {elapsed:.2f} s")
            return

        step = self.steps[idx]
        name = step.get("name", f"step_{idx}")
        action = step.get("action", "pid")
        self.active_polarity = step.get("polarity", "dark")
        
        if action == "turn":
            if "heading_deg" in step:
                target = wrap(self.yaw_ref + math.radians(float(step["heading_deg"])))
                diff = wrap(target - odom_yaw)
                force_dir = step.get("turn_dir")
                if force_dir == "left" and diff <= 0.0:
                    diff += 2.0 * math.pi
                elif force_dir == "right" and diff >= 0.0:
                    diff -= 2.0 * math.pi
                self.turn_target_yaw = target
                self.turn_dir = 1.0 if diff >= 0.0 else -1.0
                self.turn_total_rad = abs(diff)
            
            else:
                delta = math.radians(float(step.get("turn_deg", 90.0)))
                self.turn_target_yaw = wrap(odom_yaw + delta)
                self.turn_dir = 1.0 if delta >= 0.0 else -1.0
                self.turn_total_rad = abs(delta)
        
        elif action == "straight":
            if "heading_deg" in step:
                self.hold_yaw = wrap(self.yaw_ref + math.radians(float(step["heading_deg"])))
            
            else:
                self.hold_yaw = odom_yaw
        
        elif action == "stop":
            self.finished = True
            self.last_mode = "finished"
            elapsed = (now - self.started_at) if self.started_at is not None else 0.0
            self.log(f"PID MISSION FINISHED ({name}) in {elapsed:.2f} s")
            return

        self.log(f"[{idx:02d}/{len(self.steps)}] {name} ({action}, pol={self.active_polarity})")

    def _step_params(self, step):
        preset_name = step.get("preset")
        params = dict(self.presets.get(preset_name, {})) if preset_name else {}
        for k in ("base_speed", "min_speed", "slow_gain", "kp", "ki", "kd",
                  "max_angular", "lateral_limit", "wheel_speed", "steering_tau"):
            if k in step:
                params[k] = step[k]
        
        kp, ki, kd = self.base_gains
        
        if self.gain_override is not None:
            kp, ki, kd = self.gain_override
        
        else:
            kp = float(params.get("kp", kp))
            ki = float(params.get("ki", ki))
            kd = float(params.get("kd", kd))
        
        return {
            "kp": kp,
            "ki": ki,
            "kd": kd,
            "base_speed": float(params.get("base_speed", self.base_speed)),
            "min_speed": float(params.get("min_speed", self.min_speed)),
            "slow_gain": float(params.get("slow_gain", self.slow_gain)),
            "max_angular": float(params.get("max_angular", self.max_angular)),
            "lateral_limit": float(params.get("lateral_limit", self.lateral_limit)),
            "wheel_speed": float(params.get("wheel_speed", self.wheel_speed)),
            "steering_tau": float(params.get("steering_tau", self.steering_tau)),
        }

    def _apply_limits(self, linear, angular, max_angular, lateral_limit, wheel_speed):
        angular = clamp(angular, -max_angular, max_angular)
        if lateral_limit > 0.0 and linear > 0.0:
            linear = min(linear, lateral_limit / max(0.1, abs(angular)))
        
        if wheel_speed > 0.0:
            scale = max(1.0, (abs(linear) + self.half_track * abs(angular)) / wheel_speed)
            linear /= scale
            angular /= scale
        return linear, angular

    def _pid_follow(self, now, y_pos, params, odom_w=0.0, speed_cap=None):
        error = clamp(y_pos / self.half_span, -1.5, 1.5)
        self.last_error = error

        if abs(error) > 0.05:
            self.last_side = math.copysign(1.0, error)

        dt = 0.0 if self.prev_time is None else max(0.0, now - self.prev_time)

        if dt > 0.0:
            self.integral = clamp(
                self.integral + params["ki"] * error * dt,
                -self.integral_limit,
                self.integral_limit,
            )
            raw_d = (error - self.prev_error) / dt if self.prev_error is not None else 0.0
            self.d_term = self.d_filter * self.d_term + (1.0 - self.d_filter) * raw_d

        self.prev_error = error
        self.prev_time = now

        # Soft quadratic error shaping: calm near center, full authority on curves
        ae = abs(error)
        ec = clamp(self.error_curve, 0.0, 1.0)
        e_shaped = math.copysign((1.0 - ec) * ae + ec * ae * ae, error)

        demand = params["kp"] * e_shaped + self.integral + params["kd"] * self.d_term - self.k_gyro * odom_w

        if self.steering_deadband > 0.0:
            demand = math.copysign(max(0.0, abs(demand) - self.steering_deadband), demand)
        tau = params["steering_tau"]

        if dt > 0.0 and tau > 0.0:
            self.steering += (demand - self.steering) * dt / (tau + dt)
        else:
            self.steering = demand

        linear = max(
            params["min_speed"],
            params["base_speed"] * (1.0 - params["slow_gain"] * min(ae, 1.0)),
        )

        if speed_cap is not None:
            linear = min(linear, max(params["min_speed"], speed_cap))
        return self._apply_limits(
            linear,
            self.steering,
            params["max_angular"],
            params["lateral_limit"],
            params["wheel_speed"],
        )

    def _heading_hold(self, target_yaw, odom_yaw, odom_w, speed, max_angular=None):
        err = wrap(target_yaw - odom_yaw)
        max_w = max_angular if max_angular is not None else self.max_angular
        w = clamp(4.5 * err - 0.16 * odom_w, -max_w, max_w)
        return self._apply_limits(speed, w, max_w, self.lateral_limit, self.wheel_speed)

    def _in_place_turn(self, rem_angle, odom_w, max_spin, blend_v=0.0):
        mag = abs(rem_angle)
        spin_mag = min(
            max_spin,
            math.sqrt(0.90 * self.angular_accel * mag),
            max_spin * math.tanh(mag / 0.30) + 0.35 * mag,
        )
        w = clamp(math.copysign(spin_mag, rem_angle) - 0.18 * odom_w, -max_spin, max_spin)
        if blend_v > 0.0:
            v = blend_v * (0.45 + 0.55 * min(1.0, mag / 0.6))
            return self._apply_limits(v, w, max_spin, self.lateral_limit, self.wheel_speed)
        return 0.0, w

    def _shape_output(self, now, v_cmd, w_cmd):
        if self.finished:
            self.out_v = 0.0
            self.out_w = 0.0
            self.prev_shape_time = now
            return 0.0, 0.0
        if self.prev_shape_time is None:
            self.prev_shape_time = now
            return self.out_v, self.out_w
        dt = clamp(now - self.prev_shape_time, 0.0, 0.1)
        self.prev_shape_time = now
        if dt <= 0.0:
            return self.out_v, self.out_w
        alpha_v = dt / (self.v_tau + dt) if self.v_tau > 0.0 else 1.0
        alpha_w = dt / (self.w_tau + dt) if self.w_tau > 0.0 else 1.0
        v_filt = self.out_v + (float(v_cmd) - self.out_v) * alpha_v
        w_filt = self.out_w + (float(w_cmd) - self.out_w) * alpha_w
        dv = clamp(v_filt - self.out_v, -self.max_lin_accel * dt, self.max_lin_accel * dt)
        dw = clamp(w_filt - self.out_w, -self.max_ang_accel * dt, self.max_ang_accel * dt)
        self.out_v += dv
        self.out_w += dw
        return self.out_v, self.out_w

    def _read_ir(self, ir_values, mode):
        if ir_values is None or len(ir_values) != CHANNEL_COUNT:
            return [], "LOST", 0
        
        vals = np.asarray(ir_values, dtype=float)
        valid = np.isfinite(vals)
        
        if not np.any(valid):
            return [], "OUT_OF_RANGE", 0
        
        dark_count = int(np.count_nonzero(valid & ((1.0 - vals) >= 0.55)))
        eff_mode = mode
        
        if mode == "auto":
            eff_mode = "bright" if dark_count >= 10 else "dark"
        
        clusters, self.ir_mask = extract_clusters(vals, valid, eff_mode, 0.5, self.ir_mask)
        pattern = classify_pattern(vals, valid, clusters, eff_mode)
        return clusters, pattern, dark_count

    def step(self, now, ir_values, odom_dist, odom_yaw, odom_w, line_pos_fallback=math.nan):
        """Compute (linear_x, angular_z) for one control cycle."""
        if self.started_at is None:
            self.started_at = now
            self.yaw_ref = odom_yaw
            self.prev_odom_yaw = odom_yaw
            self.hold_yaw = odom_yaw
            self.prev_shape_time = now
            
            if self.mission_mode:
                self._enter_step(0, now, odom_dist, odom_yaw)

        dyaw = wrap(odom_yaw - self.prev_odom_yaw) if self.prev_odom_yaw is not None else 0.0
        self.prev_odom_yaw = odom_yaw
        self.step_yaw_accum += dyaw

        if not self.mission_mode:
            v_cmd, w_cmd = self._step_reactive(now, ir_values, odom_yaw, odom_w, line_pos_fallback)
            return self._shape_output(now, v_cmd, w_cmd)

        v_cmd, w_cmd = 0.0, 0.0
        for _ in range(4):
            if self.finished or self.step_index >= len(self.steps):
                self.last_mode = "finished"
                return self._shape_output(now, 0.0, 0.0)

            step = self.steps[self.step_index]
            action = step.get("action", "pid")
            step_dist = max(0.0, odom_dist - self.step_start_dist)

            if action == "stop":
                self.finished = True
                self.last_mode = "finished"
                return self._shape_output(now, 0.0, 0.0)

            if action == "turn":
                res = self._step_turn(step, now, ir_values, odom_dist, odom_yaw, odom_w)
            elif action == "straight":
                res = self._step_straight(step, now, ir_values, odom_dist, odom_yaw, odom_w, step_dist)
            else:
                res = self._step_pid(step, now, ir_values, odom_dist, odom_yaw, odom_w, step_dist)

            if res is not None:
                v_cmd, w_cmd = res
                break

        return self._shape_output(now, v_cmd, w_cmd)

    def _step_reactive(self, now, ir_values, odom_yaw, odom_w, line_pos_fallback):
        params = self._step_params({})
        if ir_values is not None and len(ir_values) == CHANNEL_COUNT:
            clusters, pattern, _ = self._read_ir(ir_values, "auto")
            self.last_pattern = pattern
            y_pos = select_line_position(clusters, "center", self.prev_y)
        else:
            y_pos = line_pos_fallback
            self.last_pattern = "LOST" if math.isnan(y_pos) else "TRACKING"

        if math.isnan(y_pos):
            self.last_mode = "search"
            if self.lost_since is None:
                self.lost_since = now
                self.integral = 0.0
                self.prev_error = None
            if now - self.lost_since <= self.lost_timeout:
                w = clamp(math.copysign(self.lost_turn_speed, self.last_side) - 0.14 * odom_w,
                          -self.max_angular, self.max_angular)
                return 0.0, w
            return 0.0, 0.0

        self.lost_since = None
        self.prev_y = y_pos
        self.last_mode = "pid"
        return self._pid_follow(now, y_pos, params, odom_w=odom_w)

    def _step_turn(self, step, now, ir_values, odom_dist, odom_yaw, odom_w):
        self.last_mode = "turn"
        max_spin = float(step.get("spin", self.max_angular))
        tol = math.radians(float(step.get("tol_deg", 3.5)))
        min_turn = math.radians(float(step.get("min_turn_deg", 0.0)))
        blend_v = float(step.get("blend_v", 0.0))
        turned = self.turn_dir * self.step_yaw_accum
        rem_mag = self.turn_total_rad - turned

        if step.get("lock_on_ir", False) and turned >= min_turn:
            pol = step.get("lock_polarity", step.get("polarity", "dark"))
            clusters, pattern, _ = self._read_ir(ir_values, pol)
            self.last_pattern = pattern
            lo_ch = int(step.get("lock_ch_min", 5))
            hi_ch = int(step.get("lock_ch_max", 10))
            if clusters and any(c["start"] <= hi_ch and c["end"] >= lo_ch for c in clusters):
                self.prev_y = select_line_position(clusters, step.get("bias", "center"), 0.0)
                self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
                return None

        if abs(rem_mag) <= tol and (blend_v > 0.0 or abs(odom_w) <= 1.4):
            self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
            return None

        return self._in_place_turn(self.turn_dir * rem_mag, odom_w, max_spin, blend_v=blend_v)

    def _step_straight(self, step, now, ir_values, odom_dist, odom_yaw, odom_w, step_dist):
        self.last_mode = "straight"
        target_dist = float(step.get("dist_m", 0.15))
        min_dist = float(step.get("min_dist_m", 0.0))
        speed = float(step.get("speed", 0.35))
        exit_speed = float(step.get("exit_speed", 0.05))
        brake = float(step.get("brake_decel", self.brake_decel))

        if step.get("stop_on_ir", False) and step_dist >= min_dist:
            pol = step.get("polarity", "dark")
            clusters, pattern, _ = self._read_ir(ir_values, pol)
            self.last_pattern = pattern
            if clusters:
                self.prev_y = select_line_position(clusters, step.get("bias", "center"), 0.0)
                self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
                return None

        rem = target_dist - step_dist
        if rem <= 0.005:
            self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
            return None

        v = min(speed, math.sqrt(exit_speed * exit_speed + 2.0 * brake * max(0.0, rem)))
        if speed < 0.0:
            v = max(speed, -math.sqrt(exit_speed * exit_speed + 2.0 * brake * max(0.0, rem)))
            return v, 0.0
        return self._heading_hold(self.hold_yaw, odom_yaw, odom_w, v)

    def _step_pid(self, step, now, ir_values, odom_dist, odom_yaw, odom_w, step_dist):
        params = self._step_params(step)
        pol = step.get("polarity", "dark")
        bias = step.get("bias", "center")
        clusters, pattern, dark_count = self._read_ir(ir_values, pol)
        self.last_pattern = pattern

        # If currently rolling forward to align wheel axle onto vertex
        if self.post_adv_start_dist is not None:
            adv_target = float(step.get("post_advance_m", 0.0))
            adv_rem = adv_target - (odom_dist - self.post_adv_start_dist)
            if adv_rem <= 0.005:
                if "sync_heading_deg" in step and self.aligned_yaw is not None and self.aligned_ticks >= 3:
                    self.yaw_ref = wrap(self.aligned_yaw - math.radians(float(step["sync_heading_deg"])))
                self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
                return None
            self.last_mode = "post_advance"
            adv_speed = float(step.get("post_advance_speed", 0.25))
            exit_speed = float(step.get("exit_speed", 0.04))
            v = min(adv_speed, math.sqrt(exit_speed * exit_speed + 2.0 * self.brake_decel * max(0.0, adv_rem)))
            if step.get("post_advance_pid", False) and clusters:
                y_pos = select_line_position(clusters, bias, self.prev_y)
                self.prev_y = y_pos
                return self._pid_follow(now, y_pos, params, odom_w=odom_w, speed_cap=v)
            return self._heading_hold(self.hold_yaw, odom_yaw, odom_w, v)

        until = step.get("until", "dist")
        min_dist = float(step.get("min_dist_m", 0.0))
        max_dist = float(step.get("max_dist_m", 99.0))
        triggered = False

        if step_dist >= max_dist:
            triggered = True
        elif step_dist >= min_dist:
            if until == "dist":
                triggered = step_dist >= max_dist
            elif until == "junction":
                targets = step.get("patterns", ["T_OR_CROSS", "LEFT_BRANCH", "RIGHT_BRANCH"])
                if pattern in targets:
                    self.confirm_count += 1
                    if self.confirm_count >= int(step.get("confirm_ticks", 1)):
                        triggered = True
                else:
                    self.confirm_count = 0
            elif until == "lost":
                if pattern == "LOST":
                    if self.lost_trigger_since is None:
                        self.lost_trigger_since = now
                    if now - self.lost_trigger_since >= float(step.get("lost_hold_s", 0.04)):
                        triggered = True
                else:
                    self.lost_trigger_since = None
            elif until == "inverted":
                if dark_count >= int(step.get("dark_min", 10)):
                    self.confirm_count += 1
                    if self.confirm_count >= int(step.get("confirm_ticks", 2)):
                        triggered = True
                else:
                    self.confirm_count = 0
            elif until == "bright_exit":
                if dark_count <= int(step.get("dark_max", 4)):
                    self.confirm_count += 1
                    if self.confirm_count >= int(step.get("confirm_ticks", 2)):
                        triggered = True
                else:
                    self.confirm_count = 0
            elif until == "yaw":
                target_yaw = math.radians(float(step.get("target_yaw_deg", 360.0)))
                if abs(self.step_yaw_accum) >= abs(target_yaw):
                    triggered = True

        if triggered:
            if float(step.get("post_advance_m", 0.0)) > 0.0:
                self.post_adv_start_dist = odom_dist
                return self._step_pid(step, now, ir_values, odom_dist, odom_yaw, odom_w, step_dist)
            if "sync_heading_deg" in step and self.aligned_yaw is not None and self.aligned_ticks >= 3:
                self.yaw_ref = wrap(self.aligned_yaw - math.radians(float(step["sync_heading_deg"])))
            self._enter_step(self.step_index + 1, now, odom_dist, odom_yaw)
            return None

        speed_cap = None
        brake_at = step.get("brake_at_m")
        if brake_at is not None and step_dist >= float(brake_at):
            exit_v = float(step.get("exit_speed", 0.20))
            rem_brake = max(0.0, max_dist - step_dist)
            speed_cap = math.sqrt(exit_v * exit_v + 2.0 * self.brake_decel * rem_brake)

        y_pos = select_line_position(clusters, bias, self.prev_y)
        if not math.isnan(y_pos):
            self.gap_start_dist = None
            self.lost_since = None
            self.prev_y = y_pos
            norm_err = abs(y_pos / self.half_span)
            if norm_err < 0.35:
                self.hold_yaw = odom_yaw
            if pattern == "TRACKING" and norm_err < 0.20 and abs(odom_w) < 0.35:
                if self.aligned_yaw is None:
                    self.aligned_yaw = odom_yaw
                else:
                    self.aligned_yaw = wrap(self.aligned_yaw + 0.35 * wrap(odom_yaw - self.aligned_yaw))
                self.aligned_ticks += 1
            self.last_mode = "pid"
            return self._pid_follow(now, y_pos, params, odom_w=odom_w, speed_cap=speed_cap)

        gap_coast_m = float(step.get("gap_coast_m", 0.0))
        if gap_coast_m > 0.0:
            if self.gap_start_dist is None:
                self.gap_start_dist = odom_dist
            if odom_dist - self.gap_start_dist <= gap_coast_m:
                self.last_mode = "gap_coast"
                coast_v = float(step.get("coast_speed", min(params["base_speed"], 0.45)))
                if speed_cap is not None:
                    coast_v = min(coast_v, max(params["min_speed"], speed_cap))
                target_h = self.hold_yaw
                if "coast_heading_deg" in step:
                    target_h = wrap(self.yaw_ref + math.radians(float(step["coast_heading_deg"])))
                return self._heading_hold(target_h, odom_yaw, odom_w, coast_v)

        self.last_mode = "search"
        if self.lost_since is None:
            self.lost_since = now
            self.integral = 0.0
            self.prev_error = None
        if now - self.lost_since <= self.lost_timeout:
            w = clamp(math.copysign(self.lost_turn_speed, self.last_side) - 0.14 * odom_w,
                      -self.max_angular, self.max_angular)
            return 0.0, w
        return 0.0, 0.0


class LinePid(Node):
    def __init__(self):
        super().__init__("line_pid")

        p = self.declare_parameter
        self.enabled = bool(p("start_enabled", False).value)
        kp = float(p("kp", 3.2).value)
        ki = float(p("ki", 0.0).value)
        kd = float(p("kd", 0.05).value)
        self.gains = (kp, ki, kd)

        validation = self.validate_gains(self.get_parameters(GAIN_NAMES))
        if not validation.successful:
            raise ValueError(validation.reason)
        self.add_on_set_parameters_callback(self.validate_gains)

        cfg = {
            "kp": kp,
            "ki": ki,
            "kd": kd,
            "integral_limit": float(p("integral_limit", 0.5).value),
            "d_filter": float(p("d_filter", 0.80).value),
            "k_gyro": float(p("k_gyro", 0.12).value),
            "error_curve": float(p("error_curve", 0.35).value),
            "half_span": float(p("half_span", HALF_SPAN).value),
            "base_speed": float(p("base_speed", 0.80).value),
            "min_speed": float(p("min_speed", 0.04).value),
            "slow_gain": float(p("slow_gain", 0.88).value),
            "max_angular": float(p("max_angular", 5.0).value),
            "angular_accel": float(p("angular_accel", 12.0).value),
            "brake_decel": float(p("brake_decel", 1.10).value),
            "steering_tau": float(p("steering_tau", 0.070).value),
            "steering_deadband": float(p("steering_deadband", 0.015).value),
            "v_tau": float(p("v_tau", 0.070).value),
            "w_tau": float(p("w_tau", 0.050).value),
            "max_lin_accel": float(p("max_lin_accel", 1.40).value),
            "max_ang_accel": float(p("max_ang_accel", 9.0).value),
            "lateral_limit": float(p("lateral_limit", 0.92).value),
            "wheel_speed": float(p("wheel_speed", 1.25).value),
            "wheel_separation": float(p("wheel_separation", 0.140).value),
            "lost_timeout": float(p("lost_timeout", 2.5).value),
            "lost_turn_speed": float(p("lost_turn_speed", 3.5).value),
        }
        control_rate = max(10.0, float(p("control_rate", 60.0).value))

        plan_file = str(p("plan_file", "").value).strip()
        plan_data = None
        if plan_file:
            if not os.path.isfile(plan_file):
                raise FileNotFoundError(f"PID plan file not found: {plan_file}")
            with open(plan_file, "r", encoding="utf-8") as f:
                plan_data = yaml.safe_load(f) or {}

        self.core = PidMissionCore(cfg, plan_data=plan_data, logger=self.get_logger().info)

        self.odom_ready = False
        self.odom_dist = 0.0
        self.odom_yaw = 0.0
        self.odom_w = 0.0
        self.prev_odom_xy = None
        self.imu_ready = False
        self.gyro_yaw = 0.0
        self.gyro_w = 0.0
        self.prev_imu_time = None
        self.prev_gyro_w = 0.0
        self.latest_ir = None
        self.latest_pos = math.nan
        self.last_status_pub = -1.0

        self.pub = self.create_publisher(Twist, "/cmd_vel_line", 10)
        self.status_pub = self.create_publisher(String, "/line_pid/status", 10)
        self.create_subscription(Float32MultiArray, "/line_sensors", self.on_sensors, 10)
        self.create_subscription(Float32, "/line_position", self.on_position, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Imu, "/imu", self.on_imu, 20)
        self.create_subscription(Bool, "/line_follow_enable", self.on_enable, 10)
        self.create_timer(1.0 / control_rate, self.control_tick)

        mode_str = f"mission ({len(self.core.steps)} steps)" if self.core.mission_mode else "reactive"
        self.get_logger().info(
            f"Line PID ready [{mode_str}] ("
            + ("enabled" if self.enabled else "disabled, send /line_follow_enable")
            + ")"
        )

    @staticmethod
    def validate_gains(parameters):
        for parameter in parameters:
            if parameter.name in GAIN_NAMES:
                gain = parameter.value
                if not isinstance(gain, float) or not math.isfinite(gain) or gain < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must be a finite non-negative decimal number",
                    )
        return SetParametersResult(successful=True)

    def on_enable(self, msg):
        self.enabled = bool(msg.data)
        self.core.reset_all()
        if not self.enabled:
            self.pub.publish(Twist())
        self.get_logger().info("Line following " + ("ENABLED" if self.enabled else "DISABLED"))

    def on_sensors(self, msg):
        if len(msg.data) == CHANNEL_COUNT:
            self.latest_ir = list(msg.data)

    def on_position(self, msg):
        self.latest_pos = float(msg.data)

    def on_odom(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if self.prev_odom_xy is not None:
            step = math.hypot(x - self.prev_odom_xy[0], y - self.prev_odom_xy[1])
            if step < 0.5:  
                self.odom_dist += step
        self.prev_odom_xy = (x, y)
        self.odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_w = float(msg.twist.twist.angular.z)
        self.odom_ready = True

    def on_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        wz = float(msg.angular_velocity.z)
        if not math.isfinite(wz):
            return
        q = msg.orientation
        if all(math.isfinite(float(v)) for v in (q.x, q.y, q.z, q.w)):
            q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        else:
            q_norm = 0.0
        if q_norm > 0.5:
            self.gyro_yaw = yaw_from_quaternion(q)
        elif self.prev_imu_time is not None and stamp > self.prev_imu_time:
            dt = stamp - self.prev_imu_time
            if dt < 0.2:
                self.gyro_yaw = wrap(self.gyro_yaw + 0.5 * (self.prev_gyro_w + wz) * dt)
        self.prev_imu_time = stamp
        self.prev_gyro_w = wz
        self.gyro_w = wz
        self.imu_ready = True

    def control_tick(self):
        if not self.enabled or not self.odom_ready:
            return
        if self.latest_ir is None and math.isnan(self.latest_pos):
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return

        gains = tuple(parameter.value for parameter in self.get_parameters(GAIN_NAMES))
        if gains != self.gains:
            self.gains = gains
            self.core.set_gains(*gains)

        yaw = self.gyro_yaw if self.imu_ready else self.odom_yaw
        yaw_rate = self.gyro_w if self.imu_ready else self.odom_w

        v, w = self.core.step(
            now,
            self.latest_ir,
            self.odom_dist,
            yaw,
            yaw_rate,
            self.latest_pos,
        )
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub.publish(cmd)

        just_finished = self.core.finished
        if just_finished:
            self.enabled = False
            self.pub.publish(Twist())

        if just_finished or self.last_status_pub > now or now - self.last_status_pub >= 0.20:
            self.last_status_pub = now
            step_name = ""
            if self.core.mission_mode and self.core.step_index < len(self.core.steps):
                step_name = self.core.steps[self.core.step_index].get("name", "")
            self.status_pub.publish(String(data=json.dumps({
                "enabled": self.enabled,
                "finished": self.core.finished,
                "mode": self.core.last_mode,
                "step": self.core.step_index,
                "step_total": len(self.core.steps),
                "step_name": step_name,
                "pattern": self.core.last_pattern,
                "polarity": self.core.active_polarity,
                "odom_dist": round(self.odom_dist, 3),
                "error": round(self.core.last_error, 3),
                "v": round(v, 3),
                "w": round(w, 3),
            })))


def main():
    rclpy.init()
    node = LinePid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
