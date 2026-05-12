# -*- coding: utf-8 -*-
# ----------------------------------------------------------------------------------------------------------------------
# rmpflow.py
# Author:           AILEE
# Create:           2026-04-29 11:32:13
# Last Modified:    2026-05-12 11:24:23
# Last Modified By: AILEE
# Description:      RMPFlow控制器定义
# Copy Right @ 2026 AILEE All Rights Reserved.
# ----------------------------------------------------------------------------------------------------------------------

import os

import isaacsim.robot_motion.motion_generation as mg
from isaacsim.core.prims import Articulation

class RMPFlowController(mg.MotionPolicyController):
    def __init__(self, 
                 name:str, 
                 robot_articulation: Articulation,
                 physics_dt: float = 1.0 / 60.0) -> None:
        current_dir = os.path.dirname(os.path.abspath(__file__))
        self.rmpflow = mg.lula.motion_policies.RmpFlow(
            robot_description_path=os.path.sep.join([current_dir, "..", "conf/i3-V2.0_robot_conf.yaml"]),
            rmpflow_config_path=os.path.sep.join([current_dir, "..", "conf/i3-V2.0_robot_rmpflow_conf.yaml"]),
            urdf_path=os.path.sep.join([current_dir, "..", "assets/i3-V2.0.urdf"]),
            end_effector_frame_name="ee_Link_Suction_Cup_Suction_Cup",
            maximum_substep_size=0.00334
        )

        # --- 添加以下代码来开启可视化 ---
        # 开启 RMPFlow 的目标坐标轴显示
        # self.rmpflow.set_visualization_enabled(True) 
        # self.rmpflow.visualize_end_effector_position()
        # 开启碰撞球显示（非常有用于排查为什么“不敢放下”物体）
        self.rmpflow.visualize_collision_spheres() 
        # ----------------------------

        # self.articulation_rmp = mg.ArticulationMotionPolicy(
        #     robot_articulation=robot_articulation,
        #     motion_policy=self.rmpflow,
        #     default_physics_dt=physics_dt
        # )
        
        # mg.MotionPolicyController.__init__(
        #     self,
        #     name=name,
        #     articulation_motion_policy=self.articulation_rmp
        # )

        # self._default_position, self._default_orientation = (
        #     self._articulation_motion_policy._robot_articulation.get_world_pose()
        # )

        # self._motion_policy.set_robot_base_pose(
        #     robot_position=self._default_position, robot_orientation=self._default_orientation
        # )
        # return
        self.articulation_rmp = mg.ArticulationMotionPolicy(robot_articulation, self.rmpflow, physics_dt)

        mg.MotionPolicyController.__init__(self, name=name, articulation_motion_policy=self.articulation_rmp)
        self._default_position, self._default_orientation = (
            self._articulation_motion_policy._robot_articulation.get_world_pose()
        )
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position, robot_orientation=self._default_orientation
        )
        return
    
    def reset(self):
        mg.MotionPolicyController.reset(self)
        self._motion_policy.set_robot_base_pose(
            robot_position=self._default_position, robot_orientation=self._default_orientation
        )