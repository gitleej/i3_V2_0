# -*- coding: utf-8 -*-
# ----------------------------------------------------------------------------------------------------------------------
# pick_place.py
# Author:           AILEE
# Create:           2026-04-29 11:27:15
# Last Modified:    2026-05-08 16:57:47
# Last Modified By: AILEE
# Description:      pick place 控制器定义，基于RMPFlow实现
# Copy Right @ 2026 AILEE All Rights Reserved.
# ----------------------------------------------------------------------------------------------------------------------

import isaacsim.robot.manipulators.controllers as manipulators_controllers
from isaacsim.core.prims import SingleArticulation
from isaacsim.robot.manipulators.grippers import SurfaceGripper

from .rmpflow import RMPFlowController

class PickPlaceController(manipulators_controllers.PickPlaceController):
    def __init__(self, 
                 name: str, 
                 gripper: SurfaceGripper, 
                 robot_articulation: SingleArticulation, 
                 events_dt = None) -> None:
        if events_dt is None:
            events_dt = [0.005, 0.002, 1, 0.05, 0.008, 0.005, 0.0008, 0.1, 0.0008, 0.008]
        manipulators_controllers.PickPlaceController.__init__(
            self,
            name=name,
            cspace_controller=RMPFlowController(
                name=name + "_cspace_controller", robot_articulation=robot_articulation
            ),
            gripper=gripper,
            events_dt=events_dt,
            end_effector_initial_height=0.3,
        )
        return