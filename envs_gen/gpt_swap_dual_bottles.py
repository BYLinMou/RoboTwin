from envs._base_task import Base_Task
from envs.swap_dual_bottles import swap_dual_bottles
from envs.utils import *
import sapien

class gpt_swap_dual_bottles(swap_dual_bottles):
    def play_once(self):
        left_arm = ArmTag("left")
        right_arm = ArmTag("right")

        self.save_camera_images(task_name="swap_dual_bottles", step_name="step1_initial_scene", generate_num_id="generate_num_3")

        # 1) Open both grippers first
        self.move(
            self.open_gripper(arm_tag=left_arm, pos=1.0),
            self.open_gripper(arm_tag=right_arm, pos=1.0)
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step2_both_grippers_opened", generate_num_id="generate_num_3")

        # 2) Grasp both bottles simultaneously (must keep both held at the same time)
        self.move(
            self.grasp_actor(
                actor=self.left_bottle,
                arm_tag=left_arm,
                pre_grasp_dis=0.10,
                grasp_dis=0.0,
                gripper_pos=0.0
            ),
            self.grasp_actor(
                actor=self.right_bottle,
                arm_tag=right_arm,
                pre_grasp_dis=0.10,
                grasp_dis=0.0,
                gripper_pos=0.0
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step3_both_bottles_grasped", generate_num_id="generate_num_3")

        # 3) Lift both to avoid collision with table and during crossing
        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.10, move_axis="world"),
            self.move_by_displacement(arm_tag=right_arm, z=0.10, move_axis="world")
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step4_bottles_lifted_upward", generate_num_id="generate_num_3")

        # 4) True swap placement:
        #    - Bottle A (left_bottle) -> left_target_pose (Bottle B original pose)
        #    - Bottle B (right_bottle) -> right_target_pose (Bottle A original pose)
        # Use functional_point_id=0 and pre_dis_axis='fp' for stable target alignment.
        self.move(
            self.place_actor(
                actor=self.left_bottle,
                arm_tag=left_arm,
                target_pose=self.left_target_pose,
                functional_point_id=0,
                pre_dis=0.10,
                dis=0.02,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            ),
            self.place_actor(
                actor=self.right_bottle,
                arm_tag=right_arm,
                target_pose=self.right_target_pose,
                functional_point_id=0,
                pre_dis=0.10,
                dis=0.02,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step5_bottles_swapped_placed", generate_num_id="generate_num_3")

        # 5) Retreat upward after release
        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.08, move_axis="world"),
            self.move_by_displacement(arm_tag=right_arm, z=0.08, move_axis="world")
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step6_arms_retreated_upward", generate_num_id="generate_num_3")

        # 6) Return both arms to origin
        self.move(
            self.back_to_origin(arm_tag=left_arm),
            self.back_to_origin(arm_tag=right_arm)
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step7_arms_back_to_origin", generate_num_id="generate_num_3")

        self.save_camera_images(task_name="swap_dual_bottles", step_name="step8_final_scene", generate_num_id="generate_num_3")

'''
Observation Point Analysis:
1. Capture initial scene before any robot motion
2. Both grippers opened
3. Both bottles grasped simultaneously
4. Both bottles lifted upward
5. Both bottles placed at swapped positions
6. Both arms retreated upward after placement
7. Both arms returned to origin
8. Capture final scene after task completion
'''
