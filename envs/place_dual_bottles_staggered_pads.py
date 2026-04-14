from copy import deepcopy

from ._base_task import Base_Task
from .utils import *
import sapien


class place_dual_bottles_staggered_pads(Base_Task):

    def setup_demo(self, **kwags):
        super()._init_task_env_(**kwags)

    def load_actors(self):
        self.left_bottle = rand_create_actor(
            self,
            xlim=[-0.25, -0.08],
            ylim=[0.06, 0.20],
            modelname="001_bottle",
            rotate_rand=True,
            rotate_lim=[0, 1, 0],
            qpos=[0.66, 0.66, -0.25, -0.25],
            convex=True,
            model_id=13,
        )

        self.right_bottle = rand_create_actor(
            self,
            xlim=[0.08, 0.16],
            ylim=[-0.08, -0.01],
            modelname="001_bottle",
            rotate_rand=True,
            rotate_lim=[0, 1, 0],
            qpos=[0.65, 0.65, 0.27, 0.27],
            convex=True,
            model_id=16,
        )

        self.left_pad = create_box(
            scene=self,
            pose=sapien.Pose([-0.12, -0.08, 0.741], [1, 0, 0, 0]),
            half_size=[0.06, 0.06, 0.0005],
            color=(0.1, 0.4, 1.0),
            name="left_pad",
            is_static=True,
        )
        self.right_pad = create_box(
            scene=self,
            pose=sapien.Pose([0.12, 0.08, 0.741], [1, 0, 0, 0]),
            half_size=[0.06, 0.06, 0.0005],
            color=(1.0, 0.4, 0.1),
            name="right_pad",
            is_static=True,
        )

        render_freq = self.render_freq
        self.render_freq = 0
        for _ in range(4):
            self.together_open_gripper(save_freq=None)
        self.render_freq = render_freq

        self.add_prohibit_area(self.left_bottle, padding=0.08)
        self.add_prohibit_area(self.right_bottle, padding=0.08)
        self.add_prohibit_area(self.left_pad, padding=0.08)
        self.add_prohibit_area(self.right_pad, padding=0.08)

        self.left_target_pose = deepcopy(self.left_pad.get_functional_point(1, "pose"))
        self.right_target_pose = deepcopy(self.right_pad.get_functional_point(1, "pose"))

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

    def check_success(self):
        left_pose = np.array(self.left_bottle.get_pose().p)
        right_pose = np.array(self.right_bottle.get_pose().p)
        left_target = np.array(self.left_pad.get_pose().p)
        right_target = np.array(self.right_pad.get_pose().p)
        target_z = 0.741 + self.table_z_bias
        left_half_xy = np.array(self.left_pad.config["scale"][:2], dtype=float)
        right_half_xy = np.array(self.right_pad.config["scale"][:2], dtype=float)
        margin_xy = 0.02
        z_lower_bound = target_z - 0.005

        return (
            np.all(np.abs(left_pose[:2] - left_target[:2]) < left_half_xy + margin_xy)
            and np.all(np.abs(right_pose[:2] - right_target[:2]) < right_half_xy + margin_xy)
            and left_pose[2] > z_lower_bound
            and right_pose[2] > z_lower_bound
            and self.is_left_gripper_open()
            and self.is_right_gripper_open()
        )
