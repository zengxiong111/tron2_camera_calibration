#!/usr/bin/env python3
"""Plan one fixed-base arm waypoint in MoveIt 2 and optionally execute it.

Source the deployment's ROS 2 and MoveIt workspace. Use the same move_group
instance for all actions and services, and a measured JointState topic. The
controller configuration and fixture geometry must be validated independently.
The table object must be a horizontal slab or a box assembly with a horizontal
highest top, registered to the commissioned physical-base Z-up frame. Its top
must lie at z = -0.45 m.
Prints one JSON result. Exit 3 means an execution goal may still be active.
"""

import argparse
from copy import deepcopy
import json
import math
import os
import signal
import sys
import time
from uuid import uuid4

try:
    import rclpy
    from action_msgs.msg import GoalStatus
    from action_msgs.srv import CancelGoal
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene, GetStateValidity
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import JointState
    from unique_identifier_msgs.msg import UUID
except ImportError as exc:
    ROS_IMPORT_ERROR = str(exc)
else:
    ROS_IMPORT_ERROR = None


class BackendError(Exception):
    def __init__(self, status, message, exit_code=2):
        super().__init__(message)
        self.status = status
        self.exit_code = exit_code


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--group', required=True)
    parser.add_argument('--joint-names', required=True, nargs=7)
    parser.add_argument('--positions', required=True, nargs=7, type=float)
    parser.add_argument('--table-object', required=True)
    parser.add_argument('--physical-base-frame', required=True, help='commissioned physical-base Z-up frame')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--plan-only', action='store_true')
    mode.add_argument('--execute', action='store_true')
    parser.add_argument('--move-action', default='/move_action')
    parser.add_argument('--execute-action', default='/execute_trajectory')
    parser.add_argument('--planning-scene-service', default='/get_planning_scene')
    parser.add_argument('--state-validity-service', default='/check_state_validity')
    parser.add_argument('--joint-state-topic', default='/joint_states')
    parser.add_argument('--planning-time', type=float, default=5.0)
    parser.add_argument('--service-timeout', type=float, default=8.0)
    parser.add_argument('--execution-timeout', type=float, default=45.0)
    parser.add_argument('--cancel-timeout', type=float, default=8.0)
    argv = sys.argv if ROS_IMPORT_ERROR else remove_ros_args(args=sys.argv)
    args = parser.parse_args(argv[1:])
    if len(set(args.joint_names)) != 7 or not all(args.joint_names):
        parser.error('--joint-names must contain seven distinct, nonempty names')
    if not all(math.isfinite(x) for x in args.positions):
        parser.error('--positions must be finite radians')
    if not (args.group.strip() and args.table_object.strip() and args.physical_base_frame.strip()):
        parser.error('--group, --table-object, and --physical-base-frame must be nonempty')
    for name in ('planning_time', 'service_timeout', 'execution_timeout', 'cancel_timeout'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0.0:
            parser.error('--' + name.replace('_', '-') + ' must be positive and finite')
    return args


START_TOLERANCE = 0.015  # rad
GOAL_TOLERANCE = 0.010  # rad
STATIONARY_TOLERANCE = 0.003  # rad across a short observation window
MAX_STATE_AGE_NS = 500_000_000
STATIONARY_WINDOW_NS = 100_000_000
MAX_SAMPLE_INTERVAL = 0.05  # seconds
MAX_SAMPLE_TRAVEL = 0.025  # rad
MAX_VALIDITY_SAMPLES = 1200
TABLE_TOP_Z_M = -0.45
GEOMETRY_ROUNDOFF = 1e-8
IDENTITY_ROTATION = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def joint_map(message):
    if not message.name or len(message.name) != len(message.position):
        raise ValueError('joint state names and positions must be nonempty and aligned')
    values = dict(zip(message.name, message.position))
    if len(values) != len(message.name) or not all(math.isfinite(q) for q in values.values()):
        raise ValueError('joint state contains duplicate names or invalid positions')
    return values


def near(reference, sample, tolerance):
    return all(name in sample and abs(sample[name] - q) <= tolerance for name, q in reference.items())


def named_vector(names, positions):
    if len(positions) != len(names) or not all(math.isfinite(q) for q in positions):
        raise ValueError('trajectory contains invalid joint positions')
    return dict(zip(names, positions))


def duration_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1_000_000_000


def pose_components(position, orientation):
    translation = (position.x, position.y, position.z)
    quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
    if not all(math.isfinite(value) for value in translation + quaternion):
        raise ValueError('collision geometry has a non-finite pose')
    norm = math.sqrt(sum(value * value for value in quaternion))
    if abs(norm - 1.0) > GEOMETRY_ROUNDOFF:
        raise ValueError('collision geometry pose must use a unit quaternion')
    x, y, z, w = (value / norm for value in quaternion)
    rotation = (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )
    return rotation, translation


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def fixed_frame_transform(scene, source, physical_base):
    if source == physical_base:
        return IDENTITY_ROTATION, (0.0, 0.0, 0.0)
    matches = [edge for edge in scene.fixed_frame_transforms
               if {edge.header.frame_id, edge.child_frame_id} == {source, physical_base}]
    if len(matches) != 1:
        raise ValueError('table collision frame must be the physical base frame or have its unique '
                         'direct transform in the MoveIt planning scene')
    edge = matches[0]
    rotation, translation = pose_components(edge.transform.translation, edge.transform.rotation)
    if edge.header.frame_id == physical_base:
        return rotation, translation
    inverse_rotation = tuple(zip(*rotation))
    return inverse_rotation, tuple(-dot(row, translation) for row in inverse_rotation)


def check_table(scene, table_id, physical_base):
    matches = [item for item in scene.world.collision_objects if item.id == table_id]
    if len(matches) != 1:
        raise ValueError(f'expected one table collision object {table_id!r} in planning scene')
    item = matches[0]
    if not item.header.frame_id:
        raise ValueError('table collision object has no frame')
    if (not item.primitives or len(item.primitives) != len(item.primitive_poses)
            or item.meshes or item.planes):
        raise ValueError('supported table geometry is one or more posed boxes in one collision object')
    frame_rotation, frame_position = fixed_frame_transform(scene, item.header.frame_id, physical_base)
    if hasattr(item, 'pose'):
        object_rotation, object_position = pose_components(item.pose.position, item.pose.orientation)
    else:
        object_rotation, object_position = IDENTITY_ROTATION, (0.0, 0.0, 0.0)
    object_z = frame_position[2] + dot(frame_rotation[2], object_position)
    object_vertical = tuple(dot(frame_rotation[2], axis) for axis in zip(*object_rotation))
    tops = []
    horizontal_tops = []
    for shape, pose in zip(item.primitives, item.primitive_poses):
        if shape.type != shape.BOX or len(shape.dimensions) != 3 or not all(
            math.isfinite(length) and length > 0.0 for length in shape.dimensions
        ):
            raise ValueError('table geometry must contain only nondegenerate boxes')
        rotation, position = pose_components(pose.position, pose.orientation)
        vertical = tuple(dot(object_vertical, axis) for axis in zip(*rotation))
        top = object_z + dot(object_vertical, position) + dot(tuple(map(abs, vertical)), shape.dimensions) / 2
        tops.append(top)
        if math.hypot(vertical[0], vertical[1]) <= GEOMETRY_ROUNDOFF:
            horizontal_tops.append(top)
    if not horizontal_tops or abs(max(horizontal_tops) - max(tops)) > GEOMETRY_ROUNDOFF:
        raise ValueError('highest table collision surface must be horizontal in the physical base frame')
    if abs(max(tops) - TABLE_TOP_Z_M) > GEOMETRY_ROUNDOFF:
        raise ValueError(f'tabletop z={max(tops):.9f} m in {physical_base!r}; required z=-0.45 m')
    matrix = scene.allowed_collision_matrix
    if table_id in matrix.entry_names:
        column = matrix.entry_names.index(table_id)
        if len(matrix.entry_values) != len(matrix.entry_names) or any(
            len(entry.enabled) != len(matrix.entry_names) for entry in matrix.entry_values
        ):
            raise ValueError('planning scene allowed-collision matrix is malformed')
        if any(matrix.entry_values[column].enabled) or any(row.enabled[column] for row in matrix.entry_values):
            raise ValueError('planning scene allows collisions with the specified table')
    if any(name == table_id and allowed for name, allowed in zip(
        matrix.default_entry_names, matrix.default_entry_values
    )):
        raise ValueError('planning scene allows default collisions with the specified table')
    return max(tops)


def scene_geometry(scene):
    """Snapshot collision-relevant scene fields and ignore repeated stamp updates."""
    state = deepcopy((scene.robot_model_name, scene.world, scene.fixed_frame_transforms,
                      scene.allowed_collision_matrix, scene.link_padding, scene.link_scale,
                      scene.robot_state.attached_collision_objects))
    _, world, transforms, _, _, _, attached = state
    stamped = [*world.collision_objects, *transforms, world.octomap, world.octomap.octomap]
    stamped.extend(body.object for body in attached)
    for message in stamped:
        message.header.stamp.sec = 0
        message.header.stamp.nanosec = 0
    return state


def checked_trajectory(trajectory, selected, planned_start):
    joint_trajectory = trajectory.joint_trajectory
    names = list(joint_trajectory.joint_names)
    if len(names) != len(selected) or set(names) != set(selected):
        raise ValueError('planner did not return exactly the selected seven arm joints')
    multi_dof = trajectory.multi_dof_joint_trajectory
    if multi_dof.joint_names or multi_dof.points:
        raise ValueError('unexpected multi-DOF trajectory')
    points = joint_trajectory.points
    if not points:
        raise ValueError('planner returned an empty trajectory')
    if duration_seconds(points[0].time_from_start) != 0.0:
        raise ValueError('trajectory has no explicit point at t=0')
    if not near({name: planned_start[name] for name in names},
                named_vector(names, points[0].positions), START_TOLERANCE):
        raise ValueError('trajectory first point differs from the planned robot start')
    if not near(selected, named_vector(names, points[-1].positions), GOAL_TOLERANCE):
        raise ValueError('trajectory endpoint misses the requested target')
    previous_time = -1.0
    derivative_sizes = (len(points[0].velocities), len(points[0].accelerations))
    if derivative_sizes not in ((0, 0), (len(names), 0), (len(names), len(names))):
        raise ValueError('trajectory has invalid derivative vectors')
    for point in points:
        stamp = duration_seconds(point.time_from_start)
        if stamp <= previous_time:
            raise ValueError('trajectory times must be strictly increasing')
        previous_time = stamp
        named_vector(names, point.positions)
        if (len(point.velocities), len(point.accelerations)) != derivative_sizes:
            raise ValueError('trajectory derivative vectors are inconsistent between points')
        if not all(math.isfinite(x) for x in list(point.velocities) + list(point.accelerations)):
            raise ValueError('trajectory has invalid derivatives')
        if point.effort:
            raise ValueError('trajectory unexpectedly commands effort')
    return names, points


def interpolated_positions(first, second, delta_time):
    """Return per-joint coefficients in normalized time for standard spline interpolation."""
    coefficients = []
    for i, (start, end) in enumerate(zip(first.positions, second.positions)):
        distance = end - start
        if not first.velocities:
            coefficients.append((start, distance))
            continue
        v0, v1 = first.velocities[i] * delta_time, second.velocities[i] * delta_time
        if not first.accelerations:
            coefficients.append((start, v0, 3 * distance - 2 * v0 - v1, -2 * distance + v0 + v1))
            continue
        a0 = first.accelerations[i] * delta_time ** 2 / 2
        a1 = second.accelerations[i] * delta_time ** 2 / 2
        displacement = distance - v0 - a0
        velocity = v1 - v0 - 2 * a0
        acceleration = a1 - a0
        coefficients.append((start, v0, a0,
                             10 * displacement - 4 * velocity + acceleration,
                             -15 * displacement + 7 * velocity - 2 * acceleration,
                             6 * displacement - 3 * velocity + acceleration))
    return coefficients


def collision_samples(points):
    yield points[0].positions
    count = 1
    for first, second in zip(points, points[1:]):
        span = duration_seconds(second.time_from_start) - duration_seconds(first.time_from_start)
        coefficients = interpolated_positions(first, second, span)
        # The l1 norm of derivative coefficients bounds per-axis travel per unit normalized time.
        max_travel = max(sum(power * abs(value) for power, value in enumerate(coef)) for coef in coefficients)
        steps = max(math.ceil(span / MAX_SAMPLE_INTERVAL), math.ceil(max_travel / MAX_SAMPLE_TRAVEL))
        count += steps
        if count > MAX_VALIDITY_SAMPLES:
            raise ValueError('trajectory exceeds the collision validation sample budget')
        for i in range(1, steps + 1):
            fraction = i / steps
            yield [sum(value * fraction ** power for power, value in enumerate(coef)) for coef in coefficients]


class Replay:
    def __init__(self, node, args):
        self.node = node
        self.args = args
        self.interrupted = False
        self.selected = dict(zip(args.joint_names, args.positions))
        self.samples = []
        self.subscription = node.create_subscription(
            JointState, args.joint_state_topic, self.receive_state, qos_profile_sensor_data
        )
        self.scene_service = node.create_client(GetPlanningScene, args.planning_scene_service)
        self.validity_service = node.create_client(GetStateValidity, args.state_validity_service)
        self.planner = ActionClient(node, MoveGroup, args.move_action)
        self.executor = ActionClient(node, ExecuteTrajectory, args.execute_action) if args.execute else None

    def receive_state(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp <= 0 or (self.samples and stamp <= self.samples[-1][0]):
            return
        try:
            positions = joint_map(message)
        except ValueError:
            return
        if self.selected.keys() <= positions.keys():
            self.samples.append((stamp, positions))
            self.samples = self.samples[-1000:]

    def wait(self, predicate, seconds=None):
        deadline = time.monotonic() + (self.args.service_timeout if seconds is None else seconds)
        while not self.interrupted and not predicate():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError('response or fresh state timed out')
            rclpy.spin_once(self.node, timeout_sec=min(remaining, 0.05))
        if self.interrupted:
            raise InterruptedError('interrupted by operator')

    def call(self, service, request, seconds=None):
        future = service.call_async(request)
        self.wait(future.done, seconds)
        return future.result()

    def get_scene(self):
        components = PlanningSceneComponents
        request = GetPlanningScene.Request()
        request.components.components = (
            components.SCENE_SETTINGS | components.ROBOT_STATE | components.ROBOT_STATE_ATTACHED_OBJECTS
            | components.WORLD_OBJECT_GEOMETRY | components.OCTOMAP | components.TRANSFORMS
            | components.ALLOWED_COLLISION_MATRIX | components.LINK_PADDING_AND_SCALING
        )
        scene = self.call(self.scene_service, request).scene
        self.table_top_z = check_table(scene, self.args.table_object, self.args.physical_base_frame)
        if not scene.robot_model_name or scene.robot_state.is_diff:
            raise ValueError('planning scene must provide a full monitored robot state')
        if scene.robot_state.multi_dof_joint_state.joint_names:
            raise ValueError('waypoint backend requires a fixed-base robot model')
        return scene

    def stationary_state(self, reference, *, after_ns=0, tolerance=START_TOLERANCE):
        """Find fresh actual feedback near the MoveIt state and stationary over a short window."""
        def latest():
            if not self.samples:
                return None
            stamp, positions = self.samples[-1]
            now = self.node.get_clock().now().nanoseconds
            if stamp <= after_ns or not 0 <= now - stamp <= MAX_STATE_AGE_NS or not near(reference, positions, tolerance):
                return None
            for old_stamp, old_positions in reversed(self.samples[:-1]):
                if old_stamp <= after_ns or not 0 <= now - old_stamp <= MAX_STATE_AGE_NS:
                    break
                observed = {key: positions[key] for key in reference}
                if not near(observed, old_positions, STATIONARY_TOLERANCE):
                    return None
                if stamp - old_stamp >= STATIONARY_WINDOW_NS:
                    return stamp, positions
            return None

        self.wait(latest)
        result = latest()
        if result is None:
            raise ValueError('monitored robot state became stale during verification')
        return result

    def cancel(self, action_name, goal_id, goal_future, result_future, cancel_service):
        """Cancel only our UUID. A cancel ACK is not the action's terminal result."""
        deadline = time.monotonic() + self.args.cancel_timeout
        request = CancelGoal.Request()
        request.goal_info.goal_id = goal_id
        cancel_future = None
        next_cancel = 0.0
        cancellation = 'unconfirmed'
        while time.monotonic() < deadline:
            if result_future is None and goal_future is not None and goal_future.done():
                handle = goal_future.result()
                if not handle.accepted:
                    return 'goal_rejected'
                result_future = handle.get_result_async()
            if result_future is not None and result_future.done():
                status = result_future.result().status
                if status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED):
                    return f'goal_terminal_status_{status}'
            if cancel_future is not None and cancel_future.done():
                response = cancel_future.result()
                if response.return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED:
                    return 'goal_terminal_result_unavailable'
                if response.return_code == CancelGoal.Response.ERROR_NONE:
                    cancellation = 'accepted_but_no_terminal_result'
                cancel_future = None
            if cancel_future is None and time.monotonic() >= next_cancel and cancel_service.service_is_ready():
                cancel_future = cancel_service.call_async(request)
                next_cancel = time.monotonic() + 0.25
            rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
        return f'{action_name}_cancellation_{cancellation}'

    def action(self, client, action_name, goal, result_timeout, *, moves=False, before_dispatch=None):
        self.wait(client.server_is_ready)
        cancel_service = self.node.create_client(CancelGoal, action_name.rstrip('/') + '/_action/cancel_goal')
        goal_id = UUID(uuid=list(uuid4().bytes))
        readable_id = bytes(goal_id.uuid).hex()
        goal_future = result_future = None
        dispatched = False
        try:
            if moves:
                self.wait(cancel_service.service_is_ready)
            if before_dispatch is not None:
                before_dispatch()
            if self.interrupted:
                raise BackendError('interrupted', 'interrupted before action dispatch')
            dispatched = True
            goal_future = client.send_goal_async(goal, goal_uuid=goal_id)
            self.wait(goal_future.done)
            handle = goal_future.result()
            if not handle.accepted:
                raise BackendError('goal_rejected', f'{action_name} rejected {readable_id}')
            result_future = handle.get_result_async()
            self.wait(result_future.done, result_timeout)
            result = result_future.result()
        except BackendError:
            raise
        except Exception as exc:
            if not dispatched:
                raise
            try:
                cancellation = self.cancel(action_name, goal_id, goal_future, result_future, cancel_service)
            except Exception as cancel_exc:
                cancellation = f'cancellation_error: {cancel_exc}'
            confirmed = cancellation.startswith('goal_terminal_') or cancellation == 'goal_rejected'
            unknown = moves and not confirmed
            status = 'execution_unknown' if unknown else 'action_wait_failed'
            raise BackendError(status, f'{action_name} goal {readable_id}: {exc}; {cancellation}',
                               3 if unknown else 2) from exc
        finally:
            self.node.destroy_client(cancel_service)
        status = result.status
        code = result.result.error_code.val
        if status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            terminal = status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED)
            unknown = moves and not terminal
            raise BackendError('execution_unknown' if unknown else 'action_failed',
                               f'{action_name} goal {readable_id}: action status={status}, MoveIt code={code}',
                               3 if unknown else 2)
        return result.result

    def plan(self, original, geometry):
        goal = MoveGroup.Goal()
        goal.request.group_name = self.args.group
        goal.request.allowed_planning_time = self.args.planning_time
        goal.request.num_planning_attempts = 1
        goal.request.max_velocity_scaling_factor = 0.15
        goal.request.max_acceleration_scaling_factor = 0.15
        constraint = Constraints()
        for name, position in self.selected.items():
            constraint.joint_constraints.append(JointConstraint(
                joint_name=name, position=position, tolerance_above=GOAL_TOLERANCE,
                tolerance_below=GOAL_TOLERANCE, weight=1.0
            ))
        goal.request.goal_constraints = [constraint]
        options = goal.planning_options
        options.plan_only = True
        options.look_around = False
        options.replan = False
        options.planning_scene_diff.is_diff = True
        options.planning_scene_diff.robot_state.is_diff = True
        def prepare_start():
            current_scene = self.get_scene()
            if geometry != scene_geometry(current_scene):
                raise ValueError('collision scene changed before planning dispatch')
            current_positions = joint_map(current_scene.robot_state.joint_state)
            if current_positions.keys() != original.keys() or not near(original, current_positions, START_TOLERANCE):
                raise ValueError('MoveIt robot state changed before planning dispatch')
            stamp, measured = self.stationary_state(current_positions)
            start = current_scene.robot_state
            joint_state = start.joint_state
            joint_state.header.stamp.sec, joint_state.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            joint_state.position = [measured[name] for name in joint_state.name]
            joint_state.velocity = []
            joint_state.effort = []
            goal.request.start_state = start

        return self.action(self.planner, self.args.move_action, goal,
                           self.args.planning_time + self.args.service_timeout, before_dispatch=prepare_start)

    def validate_positions(self, names, points, start):
        # Check the whole robot in the active scene, including the stationary right arm and head.
        request = GetStateValidity.Request()
        request.robot_state = deepcopy(start)
        request.group_name = ''
        joint_state = request.robot_state.joint_state
        index = [joint_state.name.index(name) for name in names]
        deadline = time.monotonic() + self.args.service_timeout * 3
        count = 0
        for positions in collision_samples(points):
            for axis, position in zip(index, positions):
                joint_state.position[axis] = position
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError('collision validation timed out')
            reply = self.call(self.validity_service, request, min(remaining, self.args.service_timeout))
            count += 1
            if not reply.valid:
                raise ValueError(f'MoveIt reports invalid robot state at collision sample {count}')
        return count

    def execute(self, trajectory, planned, geometry):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        def verify_start():
            scene = self.get_scene()
            if geometry != scene_geometry(scene):
                raise ValueError('collision scene changed after trajectory validation')
            if not near(planned, joint_map(scene.robot_state.joint_state), START_TOLERANCE):
                raise ValueError('MoveIt robot state changed after planning')
            self.stationary_state(planned)

        self.action(self.executor, self.args.execute_action, goal, self.args.execution_timeout,
                    moves=True, before_dispatch=verify_start)
        completed_ns = self.node.get_clock().now().nanoseconds
        final = dict(planned)
        final.update(self.selected)
        try:
            self.stationary_state(final, after_ns=completed_ns)
        except (ValueError, TimeoutError, InterruptedError) as exc:
            raise BackendError('executed_unverified', f'controller reported success; final measured state unverified: {exc}') from exc

    def run(self):
        self.wait(self.scene_service.service_is_ready)
        self.wait(self.validity_service.service_is_ready)
        scene = self.get_scene()
        original = joint_map(scene.robot_state.joint_state)
        if not self.selected.keys() <= original.keys():
            raise ValueError('selected joints are absent from the MoveIt robot state')
        self.stationary_state(original)
        geometry = scene_geometry(scene)
        result = self.plan(original, geometry)
        planned = joint_map(result.trajectory_start.joint_state)
        if planned.keys() != original.keys() or not near(original, planned, START_TOLERANCE):
            raise ValueError('planner changed the measured start state')
        trajectory = result.planned_trajectory
        names, points = checked_trajectory(trajectory, self.selected, planned)
        if self.args.execute and duration_seconds(points[-1].time_from_start) >= self.args.execution_timeout:
            raise ValueError('planned duration exceeds the execution time budget')
        check_scene = self.get_scene()
        if geometry != scene_geometry(check_scene) or not near(
            planned, joint_map(check_scene.robot_state.joint_state), START_TOLERANCE
        ):
            raise ValueError('robot state or collision scene changed during planning')
        checked_start = check_scene.robot_state
        checked_start.joint_state.position = [planned[name] for name in checked_start.joint_state.name]
        samples = self.validate_positions(names, points, checked_start)
        if self.args.execute:
            self.execute(trajectory, planned, geometry)
        else:
            checked_scene = self.get_scene()
            if geometry != scene_geometry(checked_scene) or not near(
                planned, joint_map(checked_scene.robot_state.joint_state), START_TOLERANCE
            ):
                raise ValueError('robot state or collision scene changed during trajectory validation')
            self.stationary_state(planned)
        return {
            'status': 'executed' if self.args.execute else 'planned',
            'group': self.args.group,
            'robot_model': scene.robot_model_name,
            'table_object': self.args.table_object,
            'physical_base_frame': self.args.physical_base_frame,
            'table_top_z_m': self.table_top_z,
            'table_to_physical_base_m': -self.table_top_z,
            'trajectory_points': len(points),
            'collision_samples': samples,
            'trajectory_duration_sec': duration_seconds(points[-1].time_from_start),
        }


def main():
    args = arguments()
    if ROS_IMPORT_ERROR is not None:
        print(json.dumps({'status': 'configuration_error', 'detail': ROS_IMPORT_ERROR}))
        return 2
    node = None
    try:
        rclpy.init(args=sys.argv)
        node = rclpy.create_node(f'tron2_replay_moveit_{os.getpid()}')
        replay = Replay(node, args)
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, lambda _signum, _frame: setattr(replay, 'interrupted', True))
        outcome = replay.run()
        code = 0
    except BackendError as exc:
        outcome, code = {'status': exc.status, 'detail': str(exc)}, exc.exit_code
    except (ValueError, TimeoutError, InterruptedError) as exc:
        outcome, code = {'status': 'preflight_failed', 'detail': str(exc)}, 2
    except Exception as exc:
        outcome, code = {'status': 'backend_error', 'detail': str(exc)}, 2
    print(json.dumps(outcome), flush=True)
    if node is not None:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
