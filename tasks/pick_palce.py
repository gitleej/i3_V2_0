# -*- coding: utf-8 -*-
# ----------------------------------------------------------------------------------------------------------------------
# pick_palce.py
# Author:           AILEE
# Create:           2026-04-29 09:50:46
# Last Modified:    2026-05-12 11:14:19
# Last Modified By: AILEE
# Description:      pick place 任务定义
# Copy Right @ 2026 AILEE All Rights Reserved.
# ----------------------------------------------------------------------------------------------------------------------
import os

import isaacsim.core.api.tasks as tasks
import numpy as np

from typing import Optional
from isaacsim.robot.manipulators.manipulators import SingleManipulator
from isaacsim.robot.manipulators.grippers import SurfaceGripper
from isaacsim.core.utils.stage import add_reference_to_stage
from omni.isaac.core.utils.rotations import quat_to_euler_angles
from omni.isaac.core.utils.math import radians_to_degrees

class PickPlace(tasks.PickPlace):
    def __init__(self, 
                 name = "i3_pick_place", 
                 cube_initial_position: Optional[np.ndarray] = None, 
                 cube_initial_orientation: Optional[np.ndarray] = None, 
                 target_position: Optional[np.ndarray] = None, 
                 cube_size: Optional[np.ndarray] = np.array([0.0515, 0.0515, 0.0515]), 
                 offset: Optional[np.ndarray] = None)-> None:
        tasks.PickPlace.__init__(
            self,
            name=name, 
            cube_initial_position=cube_initial_position, 
            cube_initial_orientation=cube_initial_orientation, 
            target_position=target_position, 
            cube_size=cube_size, 
            offset=offset
            )
        return
    
    def set_robot(self):
        current_dir = os.path.dirname(os.path.abspath(__file__))
        assert_path = os.path.abspath(os.path.sep.join([current_dir, "..", "assets/i3-V2.0_with_gripper.usd"]))
        print("assert_path: ", assert_path)
        add_reference_to_stage(
            usd_path=assert_path,
            prim_path="/i3"
        )
        # 定义真空吸盘
        gripper = SurfaceGripper(
            # end_effector_prim_path="/i3/Link6/flange/gripper",
            end_effector_prim_path="/i3/ee_Link",
            surface_gripper_path="/i3/ee_Link/Suction_Cup/SurfaceGripper",
        )
        # 定义机械臂
        manipulator = SingleManipulator(
            prim_path="/i3",
            name="i3_robot",
            # end_effector_prim_path="/i3/Link6/flange/gripper",
            end_effector_prim_path="/i3/ee_Link",
            gripper=gripper,
        )

        return manipulator
    
    def get_observations(self) -> dict:
        """[summary]

        Returns:
            dict: [description]
        """
        joints_state = self._robot.get_joints_state()
        cube_position, cube_orientation = self._cube.get_local_pose()
        end_effector_position, end_effector_orientation = self._robot.end_effector.get_local_pose()
        roll, pitch, yaw = quat_to_euler_angles(end_effector_orientation)
        return {
            self._cube.name: {
                "position": cube_position,
                "orientation": cube_orientation,
                "target_position": self._target_position,
            },
            self._robot.name: {
                "joint_positions": joints_state.positions,
                "end_effector_position": end_effector_position,
                "end_effector_orientation": np.array([radians_to_degrees(roll), radians_to_degrees(pitch), radians_to_degrees(yaw)]),
            },
        }
