from copy import deepcopy

from ._GLOBAL_CONFIGS import *
from ._base_task import Base_Task
from .utils import *
import sapien


class swap_dual_bottles(Base_Task):

    def setup_demo(self, **kwags):
        super()._init_task_env_(**kwags)

    def load_actors(self):
        self.left_bottle = rand_create_actor(
            self,
            xlim=[-0.28, -0.20],
            ylim=[0.12, 0.18],
            modelname="001_bottle",
            rotate_rand=False,
            rotate_lim=[0, 1, 0],
            qpos=[0.66, 0.66, -0.25, -0.25],
            convex=True,
            model_id=13,
        )

        self.right_bottle = rand_create_actor(
            self,
            xlim=[0.20, 0.28],
            ylim=[0.02, 0.08],
            modelname="001_bottle",
            rotate_rand=False,
            rotate_lim=[0, 1, 0],
            qpos=[0.65, 0.65, 0.27, 0.27],
            convex=True,
            model_id=16,
        )

        render_freq = self.render_freq
        self.render_freq = 0
        for _ in range(4):
            self.together_open_gripper(save_freq=None)
        self.render_freq = render_freq

        self.add_prohibit_area(self.left_bottle, padding=0.08)
        self.add_prohibit_area(self.right_bottle, padding=0.08)

        # Store the original bottle poses as the final swapped targets.
        self.left_target_pose = deepcopy(
            self.right_bottle.get_pose().p.tolist() + self.right_bottle.get_pose().q.tolist()
        )
        self.right_target_pose = deepcopy(
            self.left_bottle.get_pose().p.tolist() + self.left_bottle.get_pose().q.tolist()
        )

        # Use two separated lanes for the exchange so the wrists do not collide at the center.
        self.left_exchange_mid_pose = [0.22, 0.24, 1.04] + GRASP_DIRECTION_DIC["top_down_little_right"]
        self.right_exchange_mid_pose = [-0.22, -0.06, 1.00] + GRASP_DIRECTION_DIC["top_down_little_left"]

        self.left_pre_place_pose = deepcopy(self.left_target_pose)
        self.right_pre_place_pose = deepcopy(self.right_target_pose)

        self.left_pre_place_pose[:3] = [
            self.left_target_pose[0] + 0.02,
            self.left_target_pose[1] + 0.08,
            max(self.left_target_pose[2] + 0.08, 0.96),
        ]
        self.right_pre_place_pose[:3] = [
            self.right_target_pose[0] - 0.02,
            self.right_target_pose[1] - 0.08,
            max(self.right_target_pose[2] + 0.08, 0.96),
        ]

    def play_once(self):
        left_arm = ArmTag("left")
        right_arm = ArmTag("right")

        self.move(
            self.grasp_actor(self.left_bottle, arm_tag=left_arm, pre_grasp_dis=0.08),
            self.grasp_actor(self.right_bottle, arm_tag=right_arm, pre_grasp_dis=0.08),
        )

        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.12),
            self.move_by_displacement(arm_tag=right_arm, z=0.12),
        )

        self.move(self.move_to_pose(arm_tag=left_arm, target_pose=self.left_exchange_mid_pose))
        self.move(self.move_to_pose(arm_tag=right_arm, target_pose=self.right_exchange_mid_pose))

        self.move(self.move_to_pose(arm_tag=left_arm, target_pose=self.left_pre_place_pose))
        self.move(self.move_to_pose(arm_tag=right_arm, target_pose=self.right_pre_place_pose))

        self.move(
            self.place_actor(
                self.left_bottle,
                arm_tag=left_arm,
                target_pose=self.left_target_pose,
                functional_point_id=0,
                pre_dis=0.03,
                dis=0.0,
                constrain="free",
                is_open=True,
            ),
        )

        self.move(
            self.place_actor(
                self.right_bottle,
                arm_tag=right_arm,
                target_pose=self.right_target_pose,
                functional_point_id=0,
                pre_dis=0.03,
                dis=0.0,
                constrain="free",
                is_open=True,
            ),
        )

        self.move(
            self.move_by_displacement(arm_tag=left_arm, z=0.08),
            self.move_by_displacement(arm_tag=right_arm, z=0.08),
        )

        self.move(
            self.back_to_origin(left_arm),
            self.back_to_origin(right_arm),
        )

        self.info["info"] = {
            "{A}": "001_bottle/base13",
            "{B}": "001_bottle/base16",
        }
        return self.info

    def check_success(self):
        left_pose = np.array(self.left_bottle.get_pose().p)
        right_pose = np.array(self.right_bottle.get_pose().p)
        left_target = np.array(self.left_target_pose)
        right_target = np.array(self.right_target_pose)
        eps_xy = 0.06
        eps_z = 0.05

        return (
            np.linalg.norm(left_pose[:2] - left_target[:2]) < eps_xy
            and np.linalg.norm(right_pose[:2] - right_target[:2]) < eps_xy
            and abs(left_pose[2] - left_target[2]) < eps_z
            and abs(right_pose[2] - right_target[2]) < eps_z
            and self.is_left_gripper_open()
            and self.is_right_gripper_open()
        )
