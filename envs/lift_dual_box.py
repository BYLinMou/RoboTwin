from ._base_task import Base_Task
from .utils import *
import sapien


class lift_dual_box(Base_Task):

    def setup_demo(self, is_test=False, **kwags):
        super()._init_task_env_(**kwags)

    def load_actors(self):
        self.model_name = "062_plasticbox"
        self.model_id = 3
        self.box = rand_create_actor(
            self,
            modelname=self.model_name,
            model_id=self.model_id,
            xlim=[-0.05, 0.05],
            ylim=[-0.02, 0.10],
            zlim=[0.72],
            rotate_rand=False,
            qpos=[0.5, 0.5, 0.5, 0.5],
            convex=True,
        )

        self.add_prohibit_area(self.box, padding=0.12)
        self.target_lift_height = 0.88
        self.delay(2)

    def play_once(self):
        pass

    def check_success(self):
        box_pose = self.box.get_pose()
        left_tcp = np.array(self.robot.get_left_tcp_pose()[:3])
        right_tcp = np.array(self.robot.get_right_tcp_pose()[:3])
        left_grasp = np.array(self.box.get_contact_point(0)[:3])
        right_grasp = np.array(self.box.get_contact_point(4)[:3])
        upright = get_face_prod(box_pose.q, [0, 0, 1], [0, 0, 1])

        return (box_pose.p[2] > 0.88 and np.linalg.norm(left_tcp - left_grasp) < 0.05
                and np.linalg.norm(right_tcp - right_grasp) < 0.05 and upright > 0.9)
