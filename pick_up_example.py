# -*- coding: utf-8 -*-
# ----------------------------------------------------------------------------------------------------------------------
# pick_up_example.py
# Author:           AILEE
# Create:           2026-04-29 09:43:48
# Last Modified:    2026-05-12 11:31:42
# Last Modified By: AILEE
# Description:      驱动i3机械臂实现拾取和放置的示例脚本
# Copy Right @ 2026 AILEE All Rights Reserved.
# ----------------------------------------------------------------------------------------------------------------------

from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})

from isaacsim.core.api import World
from tasks.pick_palce import PickPlace
from controller.pick_place import PickPlaceController
from omni.isaac.core.utils.math import radians_to_degrees

import numpy as np
np.set_printoptions(precision=3, suppress=True)


my_world = World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=20 / 200)
target_position = np.array([-0.3, 0.3, 0.0])
target_position[2] = 0.0515
my_task = PickPlace(
     name="i3_pick_place", 
     target_position=target_position, 
     cube_size=np.array([0.1, 0.1, 0.0515]), 
     cube_initial_position=np.array([0.3, 0.3, 0.026]),
    #  cube_initial_orientation=np.array([0.0, -1.0, 0.0, 0.0])
     )
my_world.add_task(my_task)
my_world.reset()
task_params = my_world.get_task("i3_pick_place").get_params()
r1sc_name = task_params["robot_name"]["value"]
my_r1sc = my_world.scene.get_object(r1sc_name)

# 初始化控制器
my_controller = PickPlaceController(
    name="controller",
    robot_articulation=my_r1sc,
    gripper=my_r1sc.gripper
)

task_params = my_world.get_task("i3_pick_place").get_params()
articulation_controller = my_r1sc.get_articulation_controller()

reset_needed = False
task_completed = False

while simulation_app.is_running():
    my_world.step(render=True)
    if my_world.is_playing():
        if reset_needed:
            my_world.reset()
            reset_needed = False
            my_controller.reset()
            task_completed = False
    
        if my_world.current_time_step_index == 0:
            my_controller.reset()
        
        observations = my_world.get_observations()

        actions = my_controller.forward(
            picking_position=observations[task_params["cube_name"]["value"]]["position"],
            # end_effector_orientation=observations[task_params["cube_name"]["value"]]["orientation"], # 增加姿态输入
            end_effector_orientation=np.array([0, -1, 0, 0]), # 如果不想使用物体姿态，可以设置为固定值
            # placing_position=observations[task_params["cube_name"]["value"]]["target_position"],
            placing_position=target_position,
            current_joint_positions=observations[task_params["robot_name"]["value"]]["joint_positions"],
            # 增加下探距离，确保控制器有“下探”这个动作的空间
            end_effector_offset=np.array([0, 0, 0.024]), 
        )
        if my_controller.is_done() and not task_completed:
                print("done picking and placing")
                task_completed = True
        articulation_controller.apply_action(actions)
        
        end_position = observations[task_params["robot_name"]["value"]]["end_effector_position"]
        end_orientation = observations[task_params["robot_name"]["value"]]["end_effector_orientation"]
        # observations = my_world.get_observations()
        joint_positions = radians_to_degrees( observations[task_params["robot_name"]["value"]]["joint_positions"])
        actions_joint_positions = actions.joint_positions if actions.joint_positions[0] is None else radians_to_degrees(actions.joint_positions)
        # 2. 打印当前状态，排查是否在放置阶段卡住
        current_event = my_controller.get_current_event()
        print("[{}]".format(current_event), "current cube position:", observations[task_params["cube_name"]["value"]]["position"])
        print("[{}]".format(current_event), "current end effector position:", end_position, end_orientation)
        print("[{}]".format(current_event), "actions joint positions:{}".format(actions_joint_positions))
        print("[{}]".format(current_event), "current joint positions:{}".format(joint_positions))

            

    if my_world.is_stopped():
        reset_needed = True


simulation_app.close()