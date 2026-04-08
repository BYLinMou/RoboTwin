from copy import deepcopy

from ._GLOBAL_CONFIGS import *
from ._base_task import Base_Task
from .utils import *
import sapien


class swap_dual_bottles(Base_Task):

    def setup_demo(self, **kwags):
        super()._init_task_env_(**kwags)

    def grasp_bottle_topdown(self, actor, arm_tag, pre_height=0.08, grasp_height=0.015, gripper_pos=0.0):
        center_pose = actor.get_functional_point(0)
        if arm_tag == ArmTag("left"):
            quat = GRASP_DIRECTION_DIC["front_right"]
            pre_offset = [0.0, -0.06, pre_height]
            grasp_offset = [0.0, -0.015, grasp_height]
        else:
            quat = GRASP_DIRECTION_DIC["front_left"]
            pre_offset = [0.0, -0.04, pre_height]
            grasp_offset = [0.0, -0.005, grasp_height]
        pre_pose = [
            center_pose[0] + pre_offset[0],
            center_pose[1] + pre_offset[1],
            center_pose[2] + pre_offset[2],
        ] + quat
        grasp_pose = [
            center_pose[0] + grasp_offset[0],
            center_pose[1] + grasp_offset[1],
            center_pose[2] + grasp_offset[2],
        ] + quat
        return arm_tag, [
            Action(arm_tag, "move", target_pose=pre_pose),
            Action(
                arm_tag,
                "move",
                target_pose=grasp_pose,
                constraint_pose=[1, 1, 1, 0, 0, 0],
            ),
            Action(arm_tag, "close", target_gripper_pos=gripper_pos),
        ]

    def load_actors(self):
        self.left_bottle = rand_create_actor(
            self,
            xlim=[-0.25, -0.05],
            ylim=[0.03, 0.23],
            modelname="001_bottle",
            rotate_rand=True,
            rotate_lim=[0, 1, 0],
            qpos=[0.66, 0.66, -0.25, -0.25],
            convex=True,
            model_id=13,
        )

        self.right_bottle = rand_create_actor(
            self,
            xlim=[0.05, 0.25],
            ylim=[0.03, 0.23],
            modelname="001_bottle",
            rotate_rand=True,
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

        # Keep the swap corridor compact and reachable.
        # The previous waypoints were too far to the back-left for the right arm, which made
        # the planner fail before placement settings even mattered.
        self.left_exchange_mid_pose = [0.16, 0.16, 1.00] + GRASP_DIRECTION_DIC["front_right"]
        self.right_exchange_mid_pose = [-0.12, 0.02, 0.96] + GRASP_DIRECTION_DIC["front_left"]
        self.left_high_wait_pose = [0.18, 0.14, 1.04] + GRASP_DIRECTION_DIC["front_right"]
        self.right_low_wait_pose = [-0.14, 0.00, 0.94] + GRASP_DIRECTION_DIC["front_left"]
        self.left_cross_wait_pose = [0.10, 0.12, 0.98] + GRASP_DIRECTION_DIC["front_right"]
        self.right_cross_wait_pose = [-0.06, 0.04, 0.92] + GRASP_DIRECTION_DIC["front_left"]

        self.left_pre_place_pose = deepcopy(self.left_target_pose)
        self.right_pre_place_pose = deepcopy(self.right_target_pose)

        self.left_pre_place_pose[:3] = [
            self.left_target_pose[0] + 0.02,
            self.left_target_pose[1] + 0.10,
            max(self.left_target_pose[2] + 0.12, 1.00),
        ]
        self.right_pre_place_pose[:3] = [
            self.right_target_pose[0] - 0.02,
            self.right_target_pose[1] - 0.10,
            max(self.right_target_pose[2] + 0.12, 1.00),
        ]

        self.left_high_pre_place_pose = deepcopy(self.left_target_pose)
        self.right_low_pre_place_pose = deepcopy(self.right_target_pose)
        self.left_high_pre_place_pose[:3] = [
            self.left_target_pose[0] + 0.02,
            self.left_target_pose[1] + 0.08,
            max(self.left_target_pose[2] + 0.12, 1.00),
        ]
        self.right_low_pre_place_pose[:3] = [
            self.right_target_pose[0] - 0.02,
            self.right_target_pose[1] + 0.04,
            max(self.right_target_pose[2] + 0.10, 0.92),
        ]

    def play_once(self):
        pass

    def check_success(self):
        left_pose = np.array(self.left_bottle.get_pose().p)
        right_pose = np.array(self.right_bottle.get_pose().p)
        left_target = np.array(self.left_target_pose)
        right_target = np.array(self.right_target_pose)
        eps_xy = 0.10
        eps_z = 0.06

        return (
            np.linalg.norm(left_pose[:2] - left_target[:2]) < eps_xy
            and np.linalg.norm(right_pose[:2] - right_target[:2]) < eps_xy
            and abs(left_pose[2] - left_target[2]) < eps_z
            and abs(right_pose[2] - right_target[2]) < eps_z
            and self.is_left_gripper_open()
            and self.is_right_gripper_open()
        )
