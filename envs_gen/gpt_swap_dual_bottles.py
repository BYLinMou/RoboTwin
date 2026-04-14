from envs._base_task import Base_Task
from envs.swap_dual_bottles import swap_dual_bottles
from envs.utils import *
import sapien

class gpt_swap_dual_bottles(swap_dual_bottles):
    def play_once(self):
        left_arm = ArmTag("left")
        right_arm = ArmTag("right")

        self.save_camera_images(task_name="swap_dual_bottles", step_name="step1_initial_scene", generate_num_id="generate_num_4")

        # 1) Grasp both bottles in parallel
        self.move(
            self.grasp_actor(
                actor=self.left_bottle,
                arm_tag=left_arm,
                pre_grasp_dis=0.08,
                grasp_dis=0.0,
            ),
            self.grasp_actor(
                actor=self.right_bottle,
                arm_tag=right_arm,
                pre_grasp_dis=0.08,
                grasp_dis=0.0,
            ),
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step2_both_bottles_grasped", generate_num_id="generate_num_4")

        # 2) Lift both bottles together for table clearance
        self.move(
            self.move_by_displacement(
                arm_tag=left_arm,
                z=0.08,
                move_axis="world",
            ),
            self.move_by_displacement(
                arm_tag=right_arm,
                z=0.08,
                move_axis="world",
            ),
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step3_both_bottles_lifted", generate_num_id="generate_num_4")

        # 3) Put bottle A into the upper waiting lane first
        self.move(
            self.move_to_pose(
                arm_tag=left_arm,
                target_pose=self.left_high_wait_pose,
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step4_bottle_a_upper_wait", generate_num_id="generate_num_4")

        # 4) Move bottle B through the lower crossing lane toward its target side
        self.move(
            self.move_to_pose(
                arm_tag=right_arm,
                target_pose=self.right_cross_wait_pose,
            )
        )
        self.move(
            self.move_to_pose(
                arm_tag=right_arm,
                target_pose=self.right_low_pre_place_pose,
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step5_bottle_b_low_pre_place", generate_num_id="generate_num_4")

        # 5) While bottle B is already low near the left side, move bottle A across in the upper lane
        self.move(
            self.move_to_pose(
                arm_tag=left_arm,
                target_pose=self.left_cross_wait_pose,
            )
        )
        self.move(
            self.move_to_pose(
                arm_tag=left_arm,
                target_pose=self.left_high_pre_place_pose,
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step6_bottle_a_high_pre_place", generate_num_id="generate_num_4")

        # 6) Place bottle B first at bottle A's original position
        self.move(
            self.place_actor(
                actor=self.right_bottle,
                arm_tag=right_arm,
                target_pose=self.right_target_pose,
                functional_point_id=0,
                pre_dis=0.05,
                dis=0.02,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step7_bottle_b_placed", generate_num_id="generate_num_4")

        # 7) Place bottle A at bottle B's original position
        self.move(
            self.place_actor(
                actor=self.left_bottle,
                arm_tag=left_arm,
                target_pose=self.left_target_pose,
                functional_point_id=0,
                pre_dis=0.05,
                dis=0.02,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            )
        )
        self.save_camera_images(task_name="swap_dual_bottles", step_name="step8_bottle_a_placed", generate_num_id="generate_num_4")

        self.save_camera_images(task_name="swap_dual_bottles", step_name="step9_final_scene", generate_num_id="generate_num_4")

'''
Observation Point Analysis:
1. Initial scene state
2. Both bottles grasped in parallel
3. Both bottles lifted for table clearance
4. Bottle A moved to the upper waiting lane
5. Bottle B moved through the lower lane to the pre-place area
6. Bottle A moved across to the upper pre-place area
7. Bottle B placed at bottle A's original position
8. Bottle A placed at bottle B's original position
9. Final scene state
'''
