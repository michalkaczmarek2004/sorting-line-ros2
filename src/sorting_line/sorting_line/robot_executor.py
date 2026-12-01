"""
robot_executor - executes /robot/pick_request with MoveIt 2 and the Gazebo vacuum gripper.

Sequence (spec section 10, steps 6-8):
    HOME -> PRE_PICK -> PICK (vacuum on, attach confirmed) -> LIFT -> PRE_BOX_OK/NOK
    -> PLACE_OK/NOK -> RELEASE -> HOME -> verify product in the right bin -> /robot/pick_done

Uses only standard MoveIt interfaces of move_group:
    /compute_ik (GetPositionIK), /move_action (MoveGroup), /compute_cartesian_path,
    /execute_trajectory (ExecuteTrajectory), /apply_planning_scene (ApplyPlanningScene).
The planning scene gets collision objects for the conveyor, gate and bins. Targets are
checked against allowed boxes (safety zone: the robot only reaches the pick zone and bins).
"""

import math
import threading

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import LogicalCameraImage
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from sorting_line import common as c
from std_msgs.msg import Bool, String


JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
TOOL_DOWN = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)   # tool z axis pointing to -Z (world)


class MotionError(RuntimeError):
    pass


class RobotExecutor(Node):

    def __init__(self):
        super().__init__('robot_executor')
        dp = self.declare_parameter
        dp('group', 'arm')
        dp('tip_link', 'vacuum_tip')
        dp('frame', 'world')
        dp('home', [1.5708, -0.2, 1.9, 0.0, 0.9, 0.0])
        dp('robot_base', [0.3, -0.5])
        dp('pick_center', [0.3, 0.0])
        dp('pick_tolerance', 0.08)        # product must be this close to the pick centre
        dp('product_size', 0.06)
        dp('approach_height', 0.12)       # PRE_PICK above the product top
        dp('lift_height', 0.15)
        dp('bin_ok', [0.75, -0.85])
        dp('bin_nok', [-0.15, -0.85])
        dp('bin_slot_pitch', 0.08)       # 3 x 3 grid of place positions per bin
        dp('pre_box_z', 0.55)             # tip height above a bin
        dp('place_z', 0.42)               # tip height at release (product bottom ~0.36)
        dp('velocity_scaling', 0.5)
        dp('acceleration_scaling', 0.5)
        dp('planning_time', 5.0)
        dp('gripper_timeout', 3.0)
        dp('verify_timeout', 6.0)
        dp('verify_bin', True)
        dp('add_scene', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.group = g('group')
        self.tip = g('tip_link')
        self.frame = g('frame')
        self.home = list(g('home'))
        self.base_xy = list(g('robot_base'))
        self.pick_center = list(g('pick_center'))
        self.pick_tol = float(g('pick_tolerance'))
        self.size = float(g('product_size'))
        self.approach = float(g('approach_height'))
        self.lift = float(g('lift_height'))
        self.bins = {'OK': list(g('bin_ok')), 'NOK': list(g('bin_nok'))}
        pitch = float(g('bin_slot_pitch'))
        self.slots = [(dx * pitch, dy * pitch) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]
        self.next_slot = {'OK': 0, 'NOK': 0}
        self.pre_box_z = float(g('pre_box_z'))
        self.place_z = float(g('place_z'))
        self.vel = float(g('velocity_scaling'))
        self.acc = float(g('acceleration_scaling'))
        self.planning_time = float(g('planning_time'))
        self.gripper_timeout = float(g('gripper_timeout'))
        self.verify_timeout = float(g('verify_timeout'))
        self.verify_bin = bool(g('verify_bin'))

        # Safety zone: allowed tip target boxes [xmin, xmax, ymin, ymax, zmin, zmax]
        px, py = self.pick_center
        self.allowed = [
            ('pick', [px - 0.12, px + 0.12, py - 0.12, py + 0.12, 0.5, 0.9]),
        ] + [(f'bin_{k}', [x - 0.16, x + 0.16, y - 0.16, y + 0.16, 0.3, 0.9])
             for k, (x, y) in self.bins.items()]

        cb = ReentrantCallbackGroup()
        self.joint_state = None
        self.products = {}
        self.gripper_holding = False
        self.attached_name = ''
        self.arrivals = {}
        self.current_product = ''
        self.busy = False

        self.done_pub = self.create_publisher(Bool, '/robot/pick_done', 10)
        self.state_pub = self.create_publisher(String, '/robot/state', c.LATCHED_QOS)
        self.gripper_pub = self.create_publisher(Bool, '/gripper/command', 10)
        self.create_subscription(String, '/robot/pick_request', self.on_request, 10,
                                 callback_group=cb)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10,
                                 callback_group=cb)
        self.create_subscription(LogicalCameraImage, '/pick_zone/logical', self.on_pick_zone,
                                 10, callback_group=cb)
        self.create_subscription(Bool, '/gripper/state', self.on_gripper, 10, callback_group=cb)
        self.create_subscription(String, '/gripper/attached', self.on_attached, 10,
                                 callback_group=cb)
        self.create_subscription(String, '/bin/arrival', self.on_arrival, 10, callback_group=cb)
        self.create_subscription(String, '/line/current_product', self.on_product,
                                 c.LATCHED_QOS, callback_group=cb)

        self.ik = self.create_client(GetPositionIK, '/compute_ik', callback_group=cb)
        self.cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path',
                                            callback_group=cb)
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                        callback_group=cb)
        self.move_action = ActionClient(self, MoveGroup, '/move_action', callback_group=cb)
        self.exec_action = ActionClient(self, ExecuteTrajectory, '/execute_trajectory',
                                        callback_group=cb)

        self.set_robot_state('STARTING')
        threading.Thread(target=self.startup, args=(bool(g('add_scene')),), daemon=True).start()

    # ------------------------------------------------------------------ subscriptions
    def on_joints(self, msg):
        self.joint_state = msg

    def on_pick_zone(self, msg):
        self.products = c.logical_camera_models(msg)

    def on_gripper(self, msg):
        self.gripper_holding = msg.data

    def on_attached(self, msg):
        self.attached_name = msg.data

    def on_arrival(self, msg):
        name, _, bin_name = msg.data.partition(':')
        self.arrivals[name] = bin_name

    def on_product(self, msg):
        self.current_product = msg.data

    def set_robot_state(self, state):
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f'Robot: {state}')

    # ------------------------------------------------------------------ waiting helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_future(self, future, timeout, what):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout):
            raise MotionError(f'timeout: {what}')
        if future.result() is None:
            raise MotionError(f'brak odpowiedzi: {what}')
        return future.result()

    def wait_until(self, predicate, timeout):
        """Wait in SIMULATION time (the bridge publishes /clock)."""
        start = self.now()
        wall = threading.Event()
        while not predicate():
            if self.now() - start > timeout:
                return False
            wall.wait(0.05)
        return True

    # ------------------------------------------------------------------ startup
    def startup(self, add_scene):
        self.get_logger().info('Czekam na move_group...')
        for client in (self.ik, self.cartesian, self.scene):
            while not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().info(f'  ...{client.srv_name}', throttle_duration_sec=10.0)
        self.move_action.wait_for_server()
        self.exec_action.wait_for_server()
        while self.joint_state is None:
            threading.Event().wait(0.2)
        if add_scene:
            self.add_collision_objects()
        # move_group may still be connecting to arm_controller/follow_joint_trajectory
        for attempt in range(1, 11):
            try:
                self.move_joints(self.home, 'HOME')
                break
            except MotionError as exc:
                self.get_logger().warn(f'HOME, proba {attempt}/10: {exc}')
                threading.Event().wait(2.0)
        else:
            self.get_logger().error('Nie mozna przejsc do HOME.')
        self.set_robot_state('READY')

    def add_collision_objects(self):
        def box(name, size, xyz):
            obj = CollisionObject()
            obj.header.frame_id = self.frame
            obj.id = name
            prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))
            pose = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]))
            pose.orientation.w = 1.0
            obj.primitives.append(prim)
            obj.primitive_poses.append(pose)
            obj.operation = CollisionObject.ADD
            return obj

        objects = [
            box('floor', (4.0, 4.0, 0.02), (0.0, 0.0, -0.011)),
            # belt surface is z = 0.5; keep the box 5 mm lower so a product resting on the
            # belt (and attached to the tool) does not start in collision
            box('conveyor', (2.3, 0.4, 0.495), (-0.5, 0.0, 0.2475)),
            box('guide_left', (2.3, 0.02, 0.035), (-0.5, 0.215, 0.5125)),
            box('guide_right', (2.3, 0.02, 0.035), (-0.5, -0.215, 0.5125)),
            box('end_stop', (0.04, 0.45, 0.10), (0.67, 0.0, 0.55)),
            box('gate', (0.1, 0.7, 1.15), (-0.8, 0.0, 0.575)),
        ]
        for key, (x, y) in self.bins.items():
            n = f'bin_{key.lower()}'
            objects += [
                box(f'{n}_px', (0.012, 0.33, 0.26), (x + 0.155, y, 0.13)),
                box(f'{n}_nx', (0.012, 0.33, 0.26), (x - 0.155, y, 0.13)),
                box(f'{n}_py', (0.33, 0.012, 0.26), (x, y + 0.155, 0.13)),
                box(f'{n}_ny', (0.33, 0.012, 0.26), (x, y - 0.155, 0.13)),
            ]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = objects
        self.apply_scene(scene)
        self.get_logger().info(f'Dodano {len(objects)} obiektow kolizyjnych do sceny MoveIt.')

    def apply_scene(self, scene):
        req = ApplyPlanningScene.Request(scene=scene)
        res = self.wait_future(self.scene.call_async(req), 5.0, 'apply_planning_scene')
        if not res.success:
            raise MotionError('apply_planning_scene odrzucone')

    def attach_product_to_scene(self, attach):
        """Keep MoveIt aware of the carried product (collision checking during transport)."""
        aco = AttachedCollisionObject()
        aco.link_name = self.tip
        aco.object.id = 'carried_product'
        aco.object.header.frame_id = self.tip
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        if attach:
            pose = Pose(position=Point(x=0.0, y=0.0, z=self.size / 2 + 0.002))
            pose.orientation.w = 1.0
            aco.object.primitives.append(
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[self.size] * 3))
            aco.object.primitive_poses.append(pose)
            aco.object.operation = CollisionObject.ADD
            aco.touch_links = ['vacuum_cup', 'link_6']
            scene.robot_state.attached_collision_objects.append(aco)
        else:
            aco.object.operation = CollisionObject.REMOVE
            scene.robot_state.attached_collision_objects.append(aco)
            removal = CollisionObject(id='carried_product', operation=CollisionObject.REMOVE)
            removal.header.frame_id = self.frame
            scene.world.collision_objects.append(removal)
        self.apply_scene(scene)

    # ------------------------------------------------------------------ motion primitives
    def check_allowed(self, xyz, label):
        for name, (x0, x1, y0, y1, z0, z1) in self.allowed:
            if x0 <= xyz[0] <= x1 and y0 <= xyz[1] <= y1 and z0 <= xyz[2] <= z1:
                return name
        raise MotionError(f'cel {label} {tuple(round(v, 3) for v in xyz)} poza strefa robota')

    def tip_pose(self, xyz):
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        ps.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        ps.pose.orientation = TOOL_DOWN
        return ps

    def solve_ik(self, xyz, label):
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group
        req.ik_request.ik_link_name = self.tip
        req.ik_request.pose_stamped = self.tip_pose(xyz)
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 1
        req.ik_request.robot_state = RobotState(joint_state=self.ik_seed(xyz), is_diff=True)
        res = self.wait_future(self.ik.call_async(req), 5.0, f'IK {label}')
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MotionError(f'brak rozwiazania IK dla {label} (kod {res.error_code.val})')
        names = list(res.solution.joint_state.name)
        return [res.solution.joint_state.position[names.index(j)] for j in JOINTS]

    def ik_seed(self, xyz):
        """Elbow-up, tool-down guess facing the target so KDL always picks the same branch."""
        base_x, base_y = self.base_xy
        seed = JointState()
        seed.name = list(JOINTS)
        seed.position = [math.atan2(xyz[1] - base_y, xyz[0] - base_x), 0.9, 1.2, 0.0, 1.0, 0.0]
        return seed

    def move_joints(self, positions, label):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.group
        req.num_planning_attempts = 5
        req.allowed_planning_time = self.planning_time
        req.max_velocity_scaling_factor = self.vel
        req.max_acceleration_scaling_factor = self.acc
        req.start_state.is_diff = True
        constraints = Constraints(name=label)
        for name, value in zip(JOINTS, positions):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(value),
                tolerance_above=0.005, tolerance_below=0.005, weight=1.0))
        req.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self.run_action(self.move_action, goal, label)

    def move_to(self, xyz, label):
        self.check_allowed(xyz, label)
        self.move_joints(self.solve_ik(xyz, label), label)

    def move_linear(self, xyz, label, fallback=False):
        try:
            self._move_linear(xyz, label)
        except MotionError as exc:
            if not fallback:
                raise
            # free space above a bin: a planned (collision checked) move is acceptable
            self.get_logger().warn(f'{exc} -> ruch planowany OMPL')
            self.move_to(xyz, label)

    def _move_linear(self, xyz, label):
        self.check_allowed(xyz, label)
        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame
        req.start_state = RobotState(joint_state=self.joint_state, is_diff=True)
        req.group_name = self.group
        req.link_name = self.tip
        req.waypoints = [self.tip_pose(xyz).pose]
        req.max_step = 0.005
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = self.vel * 0.5
        req.max_acceleration_scaling_factor = self.acc * 0.5
        res = self.wait_future(self.cartesian.call_async(req), 10.0, f'sciezka {label}')
        if res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.99:
            raise MotionError(f'ruch liniowy {label}: tylko {res.fraction * 100:.0f}% sciezki')
        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        self.run_action(self.exec_action, goal, label)

    def run_action(self, client, goal, label):
        handle = self.wait_future(client.send_goal_async(goal), 10.0, f'goal {label}')
        if not handle.accepted:
            raise MotionError(f'{label}: cel odrzucony')
        wrapped = self.wait_future(handle.get_result_async(), 60.0, f'wynik {label}')
        code = wrapped.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise MotionError(f'{label}: planowanie/wykonanie nieudane (kod {code})')
        self.get_logger().info(f'  {label} OK')

    def gripper(self, on):
        self.gripper_pub.publish(Bool(data=on))

    # ------------------------------------------------------------------ pick & place
    def on_request(self, msg):
        quality = msg.data.strip().upper()
        if self.busy:
            self.get_logger().warn('Robot zajety - pomijam zlecenie.')
            return
        if quality not in self.bins:
            self.get_logger().error(f'Nieznana klasa {quality}')
            self.done_pub.publish(Bool(data=False))
            return
        self.busy = True
        threading.Thread(target=self.cycle, args=(quality,), daemon=True).start()

    def find_product(self):
        if not self.wait_until(lambda: bool(self.products), 2.0):
            raise MotionError('brak produktu w strefie odbioru')
        products = dict(self.products)
        name = self.current_product if self.current_product in products else min(
            products, key=lambda n: c.distance_xy(products[n], self.pick_center))
        pos = products[name]
        if c.distance_xy(pos, self.pick_center) > self.pick_tol:
            raise MotionError(f'{name} poza strefa odbioru ({pos[0]:.3f}, {pos[1]:.3f})')
        return name, pos

    def cycle(self, quality):
        t0 = self.now()
        ok = False
        try:
            name, pos = self.find_product()
            top = pos[2] + self.size / 2
            x, y = pos[0], pos[1]
            # spread products over the bin floor instead of stacking them in one column
            ox, oy = self.slots[self.next_slot[quality] % len(self.slots)]
            bx, by = self.bins[quality][0] + ox, self.bins[quality][1] + oy
            self.set_robot_state(f'PICK {name} -> {quality}')

            self.move_to((x, y, top + self.approach), 'PRE_PICK')
            self.move_linear((x, y, top + 0.002), 'PICK')
            self.gripper(True)   # vacuum on only at the pick pose (no pushing into the belt)
            if not self.wait_until(lambda: self.gripper_holding, self.gripper_timeout):
                raise MotionError('chwytak nie przyssal produktu')
            if self.attached_name and self.attached_name != name:
                raise MotionError(f'chwycono {self.attached_name} zamiast {name}')
            self.attach_product_to_scene(True)
            self.move_linear((x, y, top + self.lift), 'LIFT')
            self.move_to((bx, by, self.pre_box_z), f'PRE_BOX_{quality}')
            self.move_linear((bx, by, self.place_z), f'PLACE_{quality}', fallback=True)
            if not self.gripper_holding:
                raise MotionError('produkt zgubiony w trakcie transportu')
            self.gripper(False)
            if not self.wait_until(lambda: not self.gripper_holding, self.gripper_timeout):
                raise MotionError('chwytak nie zwolnil produktu')
            self.attach_product_to_scene(False)
            self.get_logger().info('  RELEASE OK')
            self.move_linear((bx, by, self.pre_box_z), 'RETREAT', fallback=True)
            self.move_joints(self.home, 'HOME')

            if self.verify_bin:
                if not self.wait_until(lambda: name in self.arrivals, self.verify_timeout):
                    raise MotionError(f'{name} nie zostal wykryty w pojemniku {quality}')
                if self.arrivals[name] != quality:
                    raise MotionError(f'{name} trafil do {self.arrivals[name]}, nie do {quality}')
            self.next_slot[quality] += 1
            ok = True
            self.get_logger().info(
                f'Cykl {name} -> {quality} zakonczony ({self.now() - t0:.1f} s)')
        except MotionError as exc:
            self.get_logger().error(f'BLAD cyklu: {exc}')
            self.recover()
        finally:
            self.busy = False
            self.set_robot_state('READY' if ok else 'ERROR')
            self.done_pub.publish(Bool(data=ok))

    def recover(self):
        """Best effort: switch the vacuum off only if we are above a bin, then go HOME."""
        try:
            if self.gripper_holding:
                self.get_logger().warn('Produkt nadal przyssany - zostawiam chwytak wlaczony.')
            else:
                self.gripper(False)
                self.attach_product_to_scene(False)
            self.move_joints(self.home, 'HOME (recovery)')
        except MotionError as exc:
            self.get_logger().error(f'Recovery nieudane: {exc}')


def main(args=None):
    c.run(RobotExecutor, args, lambda: MultiThreadedExecutor(num_threads=4))


if __name__ == '__main__':
    main()
