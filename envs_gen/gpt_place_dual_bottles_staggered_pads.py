from envs._base_task import Base_Task
from envs.place_dual_bottles_staggered_pads import place_dual_bottles_staggered_pads
from envs.utils import *
import sapien


class gpt_place_dual_bottles_staggered_pads(place_dual_bottles_staggered_pads):
    def play_once(self):
        left_arm_tag = ArmTag("left")
        right_arm_tag = ArmTag("right")
        generate_num_id = "manual_release_v1"

        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step1_initial_scene",
            generate_num_id=generate_num_id
        )

        self.move(
            self.open_gripper(arm_tag=left_arm_tag, pos=1.0),
            self.open_gripper(arm_tag=right_arm_tag, pos=1.0)
        )
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step2_grippers_opened",
            generate_num_id=generate_num_id
        )

        self.move(
            self.grasp_actor(
                actor=self.right_bottle,
                arm_tag=right_arm_tag,
                pre_grasp_dis=0.08,
                grasp_dis=0.0
            )
        )
        self.move(
            self.grasp_actor(
                actor=self.left_bottle,
                arm_tag=left_arm_tag,
                pre_grasp_dis=0.1,
                grasp_dis=0.0
            )
        )
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step3_bottles_grasped",
            generate_num_id=generate_num_id
        )

        self.move(
            self.move_by_displacement(
                arm_tag=left_arm_tag,
                z=0.09,
                move_axis="world"
            ),
            self.move_by_displacement(
                arm_tag=right_arm_tag,
                z=0.09,
                move_axis="world"
            )
        )
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step4_bottles_lifted",
            generate_num_id=generate_num_id
        )

        left_target_pos = np.array(self.left_pad.get_pose().p)
        left_release_z = left_target_pos[2] + 0.002
        left_bottle_pos = np.array(self.left_bottle.get_pose().p)
        left_xy_shift = left_target_pos[:2] - left_bottle_pos[:2]

        self.move(
            self.move_by_displacement(
                arm_tag=left_arm_tag,
                x=float(left_xy_shift[0]),
                move_axis="world"
            )
        )
        left_bottle_pos = np.array(self.left_bottle.get_pose().p)
        self.move(
            self.move_by_displacement(
                arm_tag=left_arm_tag,
                y=float(left_target_pos[1] - left_bottle_pos[1]),
                move_axis="world"
            )
        )
        left_bottle_pos = np.array(self.left_bottle.get_pose().p)
        self.move(
            self.move_by_displacement(
                arm_tag=left_arm_tag,
                z=float(left_release_z - left_bottle_pos[2]),
                move_axis="world"
            )
        )
        self.move(self.open_gripper(arm_tag=left_arm_tag, pos=1.0))
        self.delay(18)
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step5_left_bottle_placed",
            generate_num_id=generate_num_id
        )

        self.move(
            self.move_by_displacement(
                arm_tag=left_arm_tag,
                z=0.12,
                move_axis="world"
            )
        )
        self.move(self.back_to_origin(arm_tag=left_arm_tag))
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step6_left_arm_cleared",
            generate_num_id=generate_num_id
        )

        right_target_pos = np.array(self.right_pad.get_pose().p)
        right_release_z = right_target_pos[2] + 0.002
        right_bottle_pos = np.array(self.right_bottle.get_pose().p)
        right_xy_shift = right_target_pos[:2] - right_bottle_pos[:2]

        self.move(
            self.move_by_displacement(
                arm_tag=right_arm_tag,
                x=float(right_xy_shift[0]),
                move_axis="world"
            )
        )
        right_bottle_pos = np.array(self.right_bottle.get_pose().p)
        self.move(
            self.move_by_displacement(
                arm_tag=right_arm_tag,
                y=float(right_target_pos[1] - right_bottle_pos[1]),
                move_axis="world"
            )
        )
        right_bottle_pos = np.array(self.right_bottle.get_pose().p)
        self.move(
            self.move_by_displacement(
                arm_tag=right_arm_tag,
                z=float(right_release_z - right_bottle_pos[2]),
                move_axis="world"
            )
        )
        self.move(self.open_gripper(arm_tag=right_arm_tag, pos=1.0))
        self.delay(18)
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step7_right_bottle_placed",
            generate_num_id=generate_num_id
        )

        self.move(
            self.move_by_displacement(
                arm_tag=right_arm_tag,
                z=0.12,
                move_axis="world"
            )
        )
        self.delay(8)
        self.move(self.back_to_origin(arm_tag=right_arm_tag))
        self.save_camera_images(
            task_name="place_dual_bottles_staggered_pads",
            step_name="step8_final_scene",
            generate_num_id=generate_num_id
        )

        self.info["info"] = {
            "{A}": "001_bottle/base13",
            "{B}": "001_bottle/base16",
        }
        return self.info


'''
Observation Point Analysis:
1. Initial scene state
2. Both grippers opened
3. Both bottles grasped
4. Both bottles lifted
5. Left bottle placed on its target pad after axis-separated alignment
6. Left arm cleared away from the center
7. Right bottle placed on its target pad after axis-separated alignment
8. Final scene state
'''
