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
        pass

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
