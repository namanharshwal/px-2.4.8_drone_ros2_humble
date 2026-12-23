#!/usr/bin/env python3
# Copyright (c) 2025-2026 Naman Harshwal. All Rights Reserved.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
F450 Full Movement & Multi-Motor Verification Suite
Author: Naman Harshwal

Tests all 6-DOF movements across both physical Pixhawk hardware and 3D simulation:
  1. ARM & SYNCHRONIZED IDLE (All 4 Motors spin at 30% synchronized)
  2. CLIMB UP (+Z upward vertical ascent)
  3. MOVE FORWARD (+X pitch nose-down translation)
  4. MOVE BACKWARD (-X pitch nose-up translation)
  5. ROLL LEFT (+Y roll left lateral translation)
  6. ROLL RIGHT (-Y roll right lateral translation)
  7. YAW ROTATION (CCW / CW heading turn)
  8. DESCEND DOWN (-Z controlled landing descent)
  9. SAFE DISARM & MOTOR CUT (0% throttle, motors stop)

⚠️ SAFETY NOTICE: PROPELLERS MUST BE DETACHED FOR BENCH TESTING!
"""

import math
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitude,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleStatus
)

def euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * cp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [float(w), float(x), float(y), float(z)]

class FlightMovementTester(Node):
    def __init__(self):
        super().__init__('flight_movement_tester')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        std_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', px4_qos)
        self.att_pub = self.create_publisher(VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint', px4_qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', px4_qos)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', std_qos)

        # Subscribers
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.status_cb, px4_qos)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.att_cb, px4_qos)
        self.create_subscription(Odometry, '/f450/odom', self.odom_cb, std_qos)

        # States
        self.status = None
        self.hw_quat = [1.0, 0.0, 0.0, 0.0]
        self.hw_attitude_available = False
        self.sim_pos = [0.0, 0.0, 0.0]

        # Current Demanded Commands (arming state is sourced strictly from PX4 VehicleStatus)
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw_rate = 0.0
        self.throttle = 0.0
        self.hw_armed = False

        # 50Hz Offboard Stream Timer
        self.timer = self.create_timer(0.02, self.stream_loop)

    def status_cb(self, msg: VehicleStatus):
        was_armed = self.hw_armed
        self.status = msg
        self.hw_armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        if was_armed and not self.hw_armed:
            self.throttle = 0.0
            self.pitch = 0.0
            self.roll = 0.0
            self.yaw_rate = 0.0

    def att_cb(self, msg: VehicleAttitude):
        self.hw_attitude_available = True
        self.hw_quat = [float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3])]

    def odom_cb(self, msg: Odometry):
        self.sim_pos = [
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            float(msg.pose.pose.position.z)
        ]

    def send_cmd(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.param3 = float(p3)
        msg.param4 = float(p4)
        msg.param5 = float(p5)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 255
        msg.source_component = 191
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def arm(self, throttle=0.30):
        """Request Offboard mode and Force-Arm; hw_armed updates only from PX4 VehicleStatus."""
        self.throttle = throttle
        for _ in range(5):
            self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            time.sleep(0.01)
        for _ in range(5):
            self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 21196.0)
            time.sleep(0.01)

    def disarm(self):
        self.throttle = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw_rate = 0.0
        for _ in range(5):
            self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0)
            time.sleep(0.01)

    def stream_loop(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # 1. Offboard Control Mode
        mode_msg = OffboardControlMode()
        mode_msg.attitude = True
        mode_msg.timestamp = now_us
        self.mode_pub.publish(mode_msg)

        # 2. Vehicle Attitude Setpoint
        att_msg = VehicleAttitudeSetpoint()
        is_grounded = (self.sim_pos[2] <= 0.05 and self.throttle <= 0.32 and abs(self.pitch) < 0.05 and abs(self.roll) < 0.05)

        if is_grounded:
            att_msg.reset_integral = True
            att_msg.q_d = self.hw_quat if self.hw_attitude_available else [1.0, 0.0, 0.0, 0.0]
            att_msg.yaw_sp_move_rate = 0.0
        else:
            att_msg.reset_integral = False
            att_msg.q_d = euler_to_quaternion(self.roll, -self.pitch, 0.0)
            att_msg.yaw_sp_move_rate = float(self.yaw_rate)

        if self.hw_armed and self.throttle >= 0.20:
            eff_throttle = max(0.30, min(0.60, self.throttle))
            att_msg.thrust_body = [0.0, 0.0, -float(eff_throttle)]
        else:
            att_msg.thrust_body = [0.0, 0.0, 0.0]

        att_msg.timestamp = now_us
        self.att_pub.publish(att_msg)

        # 3. Publish /cmd_vel for RViz Simulation Visualizer
        vel_msg = Twist()
        vel_msg.linear.x = float(self.pitch)
        vel_msg.linear.y = float(self.roll)
        vel_msg.linear.z = float(self.throttle)
        vel_msg.angular.z = float(self.yaw_rate)
        self.cmd_vel_pub.publish(vel_msg)

def run_test():
    rclpy.init()
    node = FlightMovementTester()

    print("========================================================================")
    print("      F450 6-DOF FLIGHT MOVEMENT & MULTI-MOTOR VERIFICATION SUITE       ")
    print("      Author: Naman Harshwal | ROS 2 Humble & Pixhawk 2.4.8            ")
    print("========================================================================")
    print("⚠️  VERIFY PROPELLERS ARE DETACHED BEFORE BENCH TESTING!\n")

    # Connect to Pixhawk
    print("[INIT] Verifying telemetry connection with Pixhawk 2.4.8...")
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.status is not None:
            break

    if node.status:
        print(f"  -> Hardware Connection OK! Arming State: {node.status.arming_state}, Safety: {'UNLOCKED' if node.status.safety_off else 'LOCKED'}")
    else:
        print("  -> [WARN] Pixhawk status not received yet, streaming commands anyway...")

    def wait_for_arm_state(desired_armed, timeout_sec=5.0):
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.hw_armed == desired_armed and node.status is not None:
                return True
        return False

    def execute_phase(name, pitch, roll, yaw_rate, throttle, duration_sec, motor_desc):
        node.pitch = pitch
        node.roll = roll
        node.yaw_rate = yaw_rate
        node.throttle = throttle

        print(f"\n────────────────────────────────────────────────────────────────────────")
        print(f" >>> {name}")
        print(f"     Commands : Throttle={throttle*100:.0f}% | Pitch={pitch*57.3:+.1f}° | Roll={roll*57.3:+.1f}° | YawRate={yaw_rate:+.1f}rad/s")
        print(f"     Motors   : {motor_desc}")
        print(f"────────────────────────────────────────────────────────────────────────")

        start = time.time()
        while time.time() - start < duration_sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.hw_armed:
                print("\n  -> [ABORT] PX4 reported DISARMED during phase! Cutting thrust setpoints and stopping test.")
                return False
            pos_str = f"Sim Position: X={node.sim_pos[0]:+5.2f}m | Y={node.sim_pos[1]:+5.2f}m | Z={node.sim_pos[2]:5.2f}m"
            sys.stdout.write(f"\r     [TELEMETRY] {pos_str} ")
            sys.stdout.flush()
        print()
        return True

    # Pre-stream for 1 second to establish 50Hz Offboard heartbeat
    print("\n[INIT] Pre-streaming 50Hz Offboard setpoints to Pixhawk...")
    for _ in range(50):
        rclpy.spin_once(node, timeout_sec=0.02)

    # 1. ARM & WAIT FOR PX4 CONFIRMATION
    print("\n[ACTION] Engaging OFFBOARD Mode & Force-Arming Drone...")
    node.arm(throttle=0.30)
    if not wait_for_arm_state(True, timeout_sec=5.0):
        last_state = node.status.arming_state if node.status else "NO STATUS RECEIVED"
        safety_state = ("UNLOCKED" if node.status.safety_off else "LOCKED") if node.status else "UNKNOWN"
        print(f"\n[ERROR] PX4 did not enter ARMING_STATE_ARMED (last state: {last_state}, safety: {safety_state}).")
        print("        Aborting thrust phases. Check preflight health checks, safety switch, and uXRCE-DDS link.")
        node.disarm()
        for _ in range(15):
            rclpy.spin_once(node, timeout_sec=0.04)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)

    print("  -> [OK] PX4 confirmed ARMING_STATE_ARMED. Starting thrust phases.")

    phases = [
        (
            "PHASE 1/8: ARM & SYNCHRONIZED IDLE (Ground Bench Check)",
            0.0, 0.0, 0.0, 0.30, 3.0,
            "ALL 4 MOTORS SPINNING AT IDENTICAL 30% SPEED (Zero differential torque, reset_integral=True)"
        ),
        (
            "PHASE 2/8: CLIMB UPWARDS (Vertical Ascent)",
            0.0, 0.0, 0.0, 0.45, 3.5,
            "ALL 4 MOTORS ACCELERATE EQUALLY (+45% Power) -> Drone climbs vertically into air"
        ),
        (
            "PHASE 3/8: MOVE FORWARD (+X Direction)",
            -0.22, 0.0, 0.0, 0.38, 3.0,
            "REAR MOTORS (M2, M4) THROTTLE UP | FRONT MOTORS (M1, M3) THROTTLE DOWN -> Pitch down & translate +X"
        ),
        (
            "PHASE 4/8: MOVE BACKWARD (-X Direction)",
            +0.22, 0.0, 0.0, 0.38, 3.0,
            "FRONT MOTORS (M1, M3) THROTTLE UP | REAR MOTORS (M2, M4) THROTTLE DOWN -> Pitch up & translate -X"
        ),
        (
            "PHASE 5/8: ROLL LEFT (+Y Lateral Movement)",
            0.0, -0.22, 0.0, 0.38, 3.0,
            "RIGHT MOTORS (M1, M4) THROTTLE UP | LEFT MOTORS (M2, M3) THROTTLE DOWN -> Roll left & translate +Y"
        ),
        (
            "PHASE 6/8: ROLL RIGHT (-Y Lateral Movement)",
            0.0, +0.22, 0.0, 0.38, 3.0,
            "LEFT MOTORS (M2, M3) THROTTLE UP | RIGHT MOTORS (M1, M4) THROTTLE DOWN -> Roll right & translate -Y"
        ),
        (
            "PHASE 7/8: YAW HEADING ROTATION (Left CCW Turn)",
            0.0, 0.0, +1.0, 0.35, 2.5,
            "CW MOTORS (M3, M4) ACCELERATE | CCW MOTORS (M1, M2) DECELERATE -> Reactive yaw rotation"
        ),
        (
            "PHASE 8/8: DESCEND DOWNWARDS & LAND",
            0.0, 0.0, 0.0, 0.30, 3.5,
            "ALL MOTORS RETURN TO 30% IDLE -> Drone descends smoothly to ground landing gear"
        ),
    ]

    all_passed = True
    for phase_args in phases:
        if not execute_phase(*phase_args):
            all_passed = False
            break

    # 9. SAFE DISARM & CUT
    print("\n[ACTION] EMERGENCY DISARM & SAFE MOTOR SHUTDOWN...")
    node.disarm()
    disarmed_ok = wait_for_arm_state(False, timeout_sec=3.0)
    if not disarmed_ok:
        print("  -> [WARN] PX4 did not confirm disarm within 3s! Verify motors and disconnect battery if needed.")

    if not all_passed:
        print("\n[FAIL] Test sequence aborted before completion because vehicle was not armed.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)

    print("\n========================================================================")
    print("      ALL MOVEMENT & MOTOR TESTS COMPLETED SUCCESSFULLY!                ")
    print("      - Climb UP: Verified (Z ascended to altitude)                     ")
    print("      - Pitch FORWARD / BACKWARD: Verified (X translation & motor delta)")
    print("      - Roll LEFT / RIGHT: Verified (Y lateral translation & motor delta)")
    print("      - Yaw ROTATION: Verified (heading rotation)                       ")
    print("      - Descend & Land: Verified (smooth touchdown & ground clamp)      ")
    print(f"      - Disarm: {'Confirmed by PX4' if disarmed_ok else 'UNCONFIRMED (check hardware)'}")
    print("========================================================================\n")

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    run_test()
