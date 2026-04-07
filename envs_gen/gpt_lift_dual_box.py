from envs._base_task import Base_Task
from envs.lift_dual_box import lift_dual_box
from envs.utils import *
import sapien

class gpt_lift_dual_box(lift_dual_box):
    def play_once(self):
        box = self.box
        left_arm = ArmTag("left")
        right_arm = ArmTag("right")

        # Initial scene observation
        self.save_camera_images(task_name="lift_dual_box", step_name="step1_initial_scene", generate_num_id="generate_num_4")

        # Open both grippers first
        self.move(
            self.open_gripper(arm_tag=left_arm, pos=1.0),
            self.open_gripper(arm_tag=right_arm, pos=1.0)
        )
        self.save_camera_images(task_name="lift_dual_box", step_name="step2_grippers_opened", generate_num_id="generate_num_4")

        # Grasp opposite rim sides simultaneously:
        # left arm uses one side from [0,1,2,3], right arm uses opposite side from [4,5,6,7]
        self.move(
            self.grasp_actor(
                actor=box,
                arm_tag=left_arm,
                pre_grasp_dis=0.08,
                grasp_dis=0.0,
                gripper_pos=0.0,
                contact_point_id=[0, 1, 2, 3]
            ),
            self.grasp_actor(
                actor=box,
                arm_tag=right_arm,
                pre_grasp_dis=0.08,
                grasp_dis=0.0,
                gripper_pos=0.0,
                contact_point_id=[4, 5, 6, 7]
            )
        )
        self.save_camera_images(task_name="lift_dual_box", step_name="step3_dual_grasp_completed", generate_num_id="generate_num_4")

        # Lift together while maintaining grasp
        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.12, move_axis='world'),
            self.move_by_displacement(arm_tag=right_arm, z=0.12, move_axis='world')
        )
        self.save_camera_images(task_name="lift_dual_box", step_name="step4_box_lifted", generate_num_id="generate_num_4")

        # Final scene observation
        self.save_camera_images(task_name="lift_dual_box", step_name="step5_final_scene", generate_num_id="generate_num_4")

'''
Observation Point Analysis:
1. Capture initial scene before any robot motion
2. Open both grippers
3. Perform dual-arm grasp on opposite sides of the box rim
4. Lift the box upward with both arms while maintaining grasp
5. Capture final scene after task completion
'''
