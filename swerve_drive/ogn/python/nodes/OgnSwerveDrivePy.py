# SPDX-FileCopyrightText: Copyright (c) 2022-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Modified in this fork from Shaurya Jain's OgnSwerveDriveController.py.
# Renamed the OmniGraph node and added MPO-700 steering limits, caster
# compensation, low-speed handling and drive joint sign corrections.
# The forward_ver2 implementation adapts Frank Shi's MIT-licensed
# swerve-nav controller. See README.md for the MIT notice.

import numpy as np
from isaacsim.core.nodes import BaseResetNode
from isaacsim.core.utils.types import ArticulationAction
from swerve_drive.ogn.OgnSwerveDrivePyDatabase import OgnSwerveDrivePyDatabase
import math


class SwerveDriveController:
    """
    Swerve drive controller for robots with independently steerable wheels.
    
    Each wheel module can steer (rotate around vertical axis) and drive independently,
    allowing for omnidirectional movement and zero-radius turning.
    """
    
    def __init__(
        self,
        name: str,
        wheel_radius: np.ndarray,
        wheel_positions: np.ndarray,
        wheel_base_length: float = 1.0,
        wheel_base_width: float = 1.0,
        up_axis: np.ndarray = np.array([0, 0, 1]),
        max_linear_speed: float = 1.0e20,
        max_angular_speed: float = 1.0e20,
        max_wheel_speed: float = 1.0e20,
        max_steering_speed: float = 10.0,
        linear_gain: float = 1.0,
        angular_gain: float = 1.0,
        optimize_steering: bool = True,
    ):
        """
        Args:
            name: Name of the controller
            wheel_radius: Array of wheel radii in meters
            wheel_positions: Array of wheel positions [x, y, z] relative to robot center
            wheel_base_length: Distance between front and rear axles
            wheel_base_width: Distance between left and right wheels
            up_axis: Up direction vector
            max_linear_speed: Maximum linear velocity (m/s)
            max_angular_speed: Maximum angular velocity (rad/s)
            max_wheel_speed: Maximum wheel rotation speed (rad/s)
            max_steering_speed: Maximum steering angular velocity (rad/s)
            linear_gain: Gain for linear velocity
            angular_gain: Gain for angular velocity
            optimize_steering: If True, optimize steering to minimize rotation
        """
        self._name = name
        self._wheel_radius = np.asarray(wheel_radius)
        self._wheel_positions = np.asarray(wheel_positions)
        self._wheel_base_length = wheel_base_length
        self._wheel_base_width = wheel_base_width
        self._up_axis = np.asarray(up_axis)
        self._max_linear_speed = max_linear_speed
        self._max_angular_speed = max_angular_speed
        self._max_wheel_speed = max_wheel_speed
        self._max_steering_speed = max_steering_speed
        self._linear_gain = linear_gain
        self._angular_gain = angular_gain
        self._optimize_steering = optimize_steering
        
        self._num_wheels = len(wheel_radius)
        self._previous_steering_angles = np.zeros(self._num_wheels)
        
    def forward(self, command: np.ndarray) -> tuple:
        """
        Compute wheel drive velocities and steering angles from chassis velocity command.
        
        Args:
            command: [vx, vy, omega] - linear velocities (m/s) and angular velocity (rad/s)
            
        Returns:
            tuple: (drive_velocities, steering_angles)
                - drive_velocities: wheel angular velocities in rad/s
                - steering_angles: steering angles in radians
        """
        # Extract and scale command
        vx = command[0] * self._linear_gain
        vy = command[1] * self._linear_gain
        omega = command[2] * self._angular_gain
        
        # Apply velocity limits
        linear_speed = np.sqrt(vx**2 + vy**2)
        if linear_speed > self._max_linear_speed:
            scale = self._max_linear_speed / linear_speed
            vx *= scale
            vy *= scale
            
        if abs(omega) > self._max_angular_speed:
            omega = np.sign(omega) * self._max_angular_speed
        
        # Stop deadband
        linear_deadband = 1.0e-3
        angular_deadband = 5.0e-3

        # if np.hypot(vx, vy) < linear_deadband and abs(omega) < angular_deadband:
        #     drive_velocities = np.zeros(self._num_wheels)
        #     steering_angles = self._previous_steering_angles.copy()
        #     return drive_velocities, steering_angles
        if abs(omega)< angular_deadband:
           omega = 0
        # Initialize output arrays
        drive_velocities = np.zeros(self._num_wheels)
        steering_angles = np.zeros(self._num_wheels)
        
        # Calculate velocity and steering angle for each wheel
        for i in range(self._num_wheels):
          # Get wheel position (x, y relative to robot center)
          wheel_x = self._wheel_positions[i][0]
          wheel_y = self._wheel_positions[i][1]
          
          # Calculate wheel velocity components
          # Linear contribution + rotational contribution
          wheel_vx = vx - omega * wheel_y
          wheel_vy = vy + omega * wheel_x
          
          # Calculate wheel speed and angle
          wheel_speed = np.sqrt(wheel_vx**2 + wheel_vy**2)
          speed_epsilon = 1.0e-5  # m/s, tune later

          if wheel_speed < speed_epsilon:
              wheel_angle = self._previous_steering_angles[i]
            #   wheel_speed = 0.0
          else:
              wheel_angle = np.arctan2(wheel_vy, wheel_vx)
            # Optimize steering angle to minimize rotation
              if self._optimize_steering and wheel_speed >= speed_epsilon:
                previous_angle = self._previous_steering_angles[i]

                # Choose the equivalent steering angle closest to the previous angle
                angle_diff = self._normalize_angle(wheel_angle - previous_angle)
                wheel_angle = previous_angle + angle_diff

                # If rotating more than 90 degrees, flip steering by pi and reverse drive
                if abs(angle_diff) > np.pi / 2:
                    wheel_angle = wheel_angle - np.sign(angle_diff) * np.pi
                    wheel_speed = -wheel_speed

                    # Re-continuize after the pi flip
                    angle_diff = self._normalize_angle(wheel_angle - previous_angle)
                    wheel_angle = previous_angle + angle_diff
          
          # Apply wheel speed limit
          wheel_angular_velocity = wheel_speed / self._wheel_radius[i]
          if abs(wheel_angular_velocity) > self._max_wheel_speed:
              wheel_angular_velocity = np.sign(wheel_angular_velocity) * self._max_wheel_speed
          
          drive_velocities[i] = wheel_angular_velocity
          steering_angles[i] = wheel_angle
            
        # Update previous steering angles
        self._previous_steering_angles = steering_angles.copy()
        
        return drive_velocities, steering_angles

    def forward_ver2(self, command: np.ndarray) -> tuple:
        """
        MPO-700 inverse kinematics adapted from FunanShi's
        SwerveController::compute().

        Input:
            command: [vx, vy, omega] in robot BODY frame.

        Output:
            drive_velocities: wheel angular velocities [rad/s]
            steering_angles: steering joint targets [rad]

        Wheel order: BL, BR, FL, FR

        Uses previous COMMANDED steering angles as an
        approximation of actual steering joint angles.
        """

        # MPO-700 steering pivot coordinates (BODY frame)
        module_positions = np.array([
            [-0.24,  0.18],  # Back left
            [-0.24, -0.18],  # Back right
            [ 0.24,  0.18],  # Front left
            [ 0.24, -0.18],  # Front right
        ], dtype=np.float64)

        caster_offset_y = np.array([
            0.045,  # BL
            -0.045,  # BR
            0.045,  # FL
            -0.045,  # FR
        ])
        steer_limit = np.deg2rad(95.0)
        speed_epsilon = 1.0e-6

        if self._num_wheels != 4:
            raise ValueError("MPO-700 IK requires four wheels")

        # Extract and scale body velocity
        vx = float(command[0]) * self._linear_gain
        vy = float(command[1]) * self._linear_gain
        omega = float(command[2]) * self._angular_gain

        # Apply chassis velocity limits
        linear_speed = np.hypot(vx, vy)

        if linear_speed > self._max_linear_speed:
            scale = self._max_linear_speed / linear_speed
            vx *= scale
            vy *= scale

        omega = np.clip(
            omega,
            -self._max_angular_speed,
            self._max_angular_speed
        )

        # Outputs
        drive_velocities = np.zeros(4, dtype=np.float64)

        steering_angles = (
            self._previous_steering_angles.copy()
        )

        # Small command deadband
        # Reduced from FunanShi defaults for Nav2 precision
        if np.hypot(vx, vy) < 0.001 and abs(omega) < 0.005:
            return drive_velocities, steering_angles

        for i in range(4):

            wheel_x, wheel_y = module_positions[i]

            # Rigid-body velocity at steering pivot
            wx = vx - omega * wheel_y
            wy = vy + omega * wheel_x

            speed = np.hypot(wx, wy)

            # Undefined direction at near-zero module speed
            if speed < speed_epsilon:
                continue

            # Desired rolling direction
            theta_raw = np.arctan2(wy, wx)

            # Equivalent steering configurations
            c1 = theta_raw
            c2 = self._normalize_angle(theta_raw + np.pi)

            valid1 = abs(c1) <= steer_limit
            valid2 = abs(c2) <= steer_limit

            # Approximate current angle with previous target
            previous_angle = self._previous_steering_angles[i]

            if valid1 and valid2:

                d1 = abs(
                    self._normalize_angle(c1 - previous_angle)
                )

                d2 = abs(
                    self._normalize_angle(c2 - previous_angle)
                )

                # Choose nearest valid steering target
                if d2 < d1:
                    theta = c2
                    sign = -1.0
                else:
                    theta = c1
                    sign = 1.0

            elif valid1:
                theta = c1
                sign = 1.0

            elif valid2:
                theta = c2
                sign = -1.0

            else:
                raise ValueError(
                    f"No valid steering angle for wheel {i}"
                )

            # Correct rolling velocity for caster offset
            wheel_linear_velocity = (
                sign * speed - omega * caster_offset_y[i]
            )

            wheel_velocity = (
                wheel_linear_velocity / self._wheel_radius[i]
            )

            # Apply wheel angular velocity limit
            wheel_velocity = np.clip(
                wheel_velocity,
                -self._max_wheel_speed,
                self._max_wheel_speed
            )

            drive_velocities[i] = wheel_velocity
            steering_angles[i] = theta

        # Store commanded steering angles
        self._previous_steering_angles = steering_angles.copy()

        return drive_velocities, steering_angles
    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return (angle + np.pi) % (2 * np.pi) - np.pi


class OgnSwerveDrivePyInternalState(BaseResetNode):
    """Convenience class for maintaining per-node state information"""

    def __init__(self):
        self.wheel_radius = [0.0]
        self.wheel_positions = np.array([])
        self.wheel_base_length = 1.0
        self.wheel_base_width = 1.0
        self.up_axis = np.array([0, 0, 1])
        self.controller_handle = None
        self.max_linear_speed = 1.0e20
        self.max_angular_speed = 1.0e20
        self.max_wheel_speed = 1.0e20
        self.max_steering_speed = 10.0
        self.linear_gain = 1.0
        self.angular_gain = 1.0
        self.optimize_steering = True
        self.node = None
        self.graph_id = None
        super().__init__(initialize=False)

    def initialize_controller(self) -> None:
      self.controller_handle = SwerveDriveController(
        name="swerve_drive_controller",
        wheel_radius=np.asarray(self.wheel_radius),
        wheel_positions=np.asarray(self.wheel_positions),
        wheel_base_length=self.wheel_base_length,
        wheel_base_width=self.wheel_base_width,
        up_axis=self.up_axis,
        max_linear_speed=self.max_linear_speed,
        max_angular_speed=self.max_angular_speed,
        max_wheel_speed=self.max_wheel_speed,
        max_steering_speed=self.max_steering_speed,
        linear_gain=self.linear_gain,
        angular_gain=self.angular_gain,
        optimize_steering=self.optimize_steering,
      )
      self.initialized = True
    
    def forward(self, command: np.ndarray) -> tuple:
      return self.controller_handle.forward_ver2(command)

    def custom_reset(self):
      if self.initialized:
        self.node.get_attribute("inputs:inputVelocity").set([0, 0, 0])
        self.node.get_attribute("outputs:driveVelocityCommand").set([])
        self.node.get_attribute("outputs:steeringAngleCommand").set([])
        # Reset previous steering angles
        self.controller_handle._previous_steering_angles = np.zeros(len(self.wheel_radius))


class OgnSwerveDrivePy(BaseResetNode):
    """The Ogn node class"""

    @staticmethod
    def init_instance(node, graph_instance_id):
      print("init instance print", graph_instance_id)
      state = OgnSwerveDrivePyDatabase.get_internal_state(node, graph_instance_id)
      state.node = node
      state.graph_id = graph_instance_id

    @staticmethod
    def release_instance(node, graph_instance_id):
      try:
          state = OgnSwerveDrivePyDatabase.get_internal_state(node, graph_instance_id)
      except Exception:
          state = None
          pass

      if state is not None:
          state.reset()
          state.initialized = False

    @staticmethod
    def internal_state():
      return OgnSwerveDrivePyInternalState()

    @staticmethod
    def compute(db) -> bool:
      state = db.per_instance_state

      try:
          if not state.initialized:
              stop = False
              error_log = ""
              
              # Validate inputs
              if len(db.inputs.wheelRadius) == 0:
                  error_log += "Wheel radius list is empty\n"
                  stop = True
              if len(db.inputs.wheelPositions) == 0:
                  error_log += "Wheel positions list is empty\n"
                  stop = True
              if len(db.inputs.wheelRadius) != len(db.inputs.wheelPositions):
                  error_log += "Number of wheel radii must match number of wheel positions\n"
                  stop = True
                  
              if stop:
                  db.log_warning(error_log)
                  return False

              # Initialize controller parameters
              state.wheel_positions = np.array(db.inputs.wheelPositions, dtype=np.float64, copy=True)
              state.wheel_radius = np.array(db.inputs.wheelRadius, dtype=np.float64, copy=True)
              state.wheel_base_length = db.inputs.wheelBaseLength
              state.wheel_base_width = db.inputs.wheelBaseWidth
              # L = state.wheel_base_length
              # W = state.wheel_base_width
              # state.wheel_positions = np.array([
              #     [-L / 2.0,  W / 2.0, 0.0],  # rear-left
              #     [-L / 2.0, -W / 2.0, 0.0],  # rear-right
              #     [ L / 2.0,  W / 2.0, 0.0],  # front-left
              #     [ L / 2.0, -W / 2.0, 0.0],  # front-right
              # ])
              state.up_axis = db.inputs.upAxis
              state.max_linear_speed = db.inputs.maxLinearSpeed
              state.max_angular_speed = db.inputs.maxAngularSpeed
              state.max_wheel_speed = db.inputs.maxWheelSpeed
              state.max_steering_speed = db.inputs.maxSteeringSpeed
              state.linear_gain = db.inputs.linearGain
              state.angular_gain = db.inputs.angularGain
              state.optimize_steering = db.inputs.optimizeSteeringAngles

              state.initialize_controller()

          # Compute wheel commands
          drive_velocities, steering_angles = state.forward(np.array(db.inputs.inputVelocity))
          drive_velocities *= np.array([(-1)**(i+1) for i in range(drive_velocities.shape[0])])
        #   steering_angles *= np.array([(-1)**(i+1) for i in range(drive_velocities.shape[0])])
          # Set outputs
          db.outputs.driveVelocityCommand = drive_velocities.tolist()
          db.outputs.steeringAngleCommand = steering_angles.tolist()
          # print("wheelRadius:", np.asarray(state.wheel_radius))
          # print("wheelPositions:", np.asarray(state.wheel_positions))

          # for i, p in enumerate(np.asarray(state.wheel_positions)):
          #     x = p[0]
          #     y = p[1]
          #     r = np.linalg.norm([x, y])
          #     print(
          #         f"wheel {i}: x={x:.4f}, y={y:.4f}, "
          #         f"distance_from_center={r:.4f}, radius={state.wheel_radius[i]:.4f}"
          #     )

      except Exception as error:
          db.log_warning(f"SwerveDriveController error: {str(error)}")
          return False

      return True
