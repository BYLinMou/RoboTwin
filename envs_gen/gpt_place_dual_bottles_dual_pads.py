from envs._base_task import Base_Task
from envs.place_dual_bottles_dual_pads import place_dual_bottles_dual_pads
from envs.utils import *
import sapien


class gpt_place_dual_bottles_dual_pads(place_dual_bottles_dual_pads):
    def play_once(self):
        left_arm = ArmTag("left")
        right_arm = ArmTag("right")

        self.save_camera_images(
            task_name="place_dual_bottles_dual_pads",
            step_name="step1_initial_scene",
            generate_num_id="handcrafted",
        )

        self.move(
            self.grasp_actor(self.left_bottle, arm_tag=left_arm, pre_grasp_dis=0.08),
            self.grasp_actor(self.right_bottle, arm_tag=right_arm, pre_grasp_dis=0.08),
        )
        self.save_camera_images(
            task_name="place_dual_bottles_dual_pads",
            step_name="step2_both_bottles_grasped",
            generate_num_id="handcrafted",
        )

        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.08, move_axis="world"),
            self.move_by_displacement(arm_tag=right_arm, z=0.08, move_axis="world"),
        )

        self.move(
            self.place_actor(
                actor=self.left_bottle,
                arm_tag=left_arm,
                target_pose=self.left_target_pose,
                functional_point_id=0,
                pre_dis=0.05,
                dis=0.0,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            ),
            self.place_actor(
                actor=self.right_bottle,
                arm_tag=right_arm,
                target_pose=self.right_target_pose,
                functional_point_id=0,
                pre_dis=0.05,
                dis=0.0,
                is_open=True,
                constrain="free",
                pre_dis_axis="fp",
            ),
        )
        self.save_camera_images(
            task_name="place_dual_bottles_dual_pads",
            step_name="step3_both_bottles_placed",
            generate_num_id="handcrafted",
        )

        self.info["info"] = {
            "{A}": "001_bottle/base13",
            "{B}": "001_bottle/base16",
        }
        return self.info
