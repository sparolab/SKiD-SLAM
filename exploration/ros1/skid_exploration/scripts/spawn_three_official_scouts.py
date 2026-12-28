#!/usr/bin/env python3
"""Spawn three Scout URDFs serially and wait for their controllers.

Gazebo can acknowledge a large-world spawn request late (or even return a
failure response while model insertion is still completing).  Treat Gazebo's
observable state as authoritative: a Scout is ready only after its model is in
``/gazebo/model_states`` and all five upstream Scout controllers are running.
"""

import math
import sys
import threading
import time

import rospy
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SpawnModel, SpawnModelRequest
from geometry_msgs.msg import Pose
from tf.transformations import quaternion_from_euler


REQUIRED_CONTROLLERS = (
    "scout_state_controller",
    "scout_motor_fr_controller",
    "scout_motor_fl_controller",
    "scout_motor_rl_controller",
    "scout_motor_rr_controller",
)
# Controllers that must run before a robot counts as ready, per platform.
PLATFORM_CONTROLLERS = {
    "scout": REQUIRED_CONTROLLERS,
    "husky": ("husky_joint_publisher", "husky_velocity_controller"),
    "go1": ("joint_states_controller", "joint_group_position_controller"),
    "anymal_c": ("joint_states_controller", "joint_group_position_controller"),
    # Kinematic drone: a Gazebo model plugin takes cmd_vel; no ros_control.
    "drone": (),
}
# The ANYmal C under tbai (~anymal_controller: tbai, from SKID_ANYMAL_CONTROLLER): its torque controller instead of
# CHAMP's position controller, and the robot counts as ready only when tbai's supervisor has stood it up
# (/<robot>/tbai/ready; skid_tbai/scripts/tbai_supervisor.py). The sensors, the odometry and the planner wait for
# that readiness as for every other robot.
TBAI_CONTROLLERS = ("joint_states_controller", "tbai_joint_controller")

DEFAULT_SPAWN_SERVICE_CALL_TIMEOUT = 30.0
DEFAULT_CONTROLLER_SERVICE_CALL_TIMEOUT = 2.0
DEFAULT_SPAWN_POSE_XY_TOLERANCE = 0.75
DEFAULT_SPAWN_POSE_Z_TOLERANCE = 1.0


class ServiceCallTimeout(RuntimeError):
    """A rospy service call exceeded its wall-clock budget."""


class BoundedServiceCaller:
    """Run at most one potentially blocking service call at a time.

    rospy does not expose a response timeout for ServiceProxy calls.  A daemon
    worker lets the owner keep enforcing monotonic wall-time deadlines.  If a
    call remains stuck after timing out, later calls through this instance fail
    immediately instead of accumulating additional blocked threads.
    """

    def __init__(self, service_callable, service_name):
        self._service_callable = service_callable
        self._service_name = service_name
        self._lock = threading.Lock()
        self._worker = None

    def call(self, timeout, *args, **kwargs):
        timeout = float(timeout)
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("service call timeout must be finite and positive")

        with self._lock:
            if self._worker is not None and self._worker.is_alive():
                raise ServiceCallTimeout(
                    "{} still has a timed-out call in progress".format(
                        self._service_name))

            done = threading.Event()
            outcome = {}

            def invoke():
                try:
                    outcome["result"] = self._service_callable(*args, **kwargs)
                except BaseException as error:  # Re-raise in the owner thread.
                    outcome["error"] = error
                finally:
                    done.set()

            worker = threading.Thread(
                target=invoke,
                name="bounded-service-call-{}".format(
                    self._service_name.strip("/").replace("/", "-")),
                daemon=True,
            )
            self._worker = worker
            worker.start()

        if not done.wait(timeout):
            raise ServiceCallTimeout(
                "{} exceeded {:.3f}s wall time".format(
                    self._service_name, timeout))
        worker.join(timeout=0.1)
        if "error" in outcome:
            raise outcome["error"]
        return outcome["result"]


class SequentialScoutSpawner:
    def __init__(self):
        self._model_poses = {}
        self._model_lock = threading.Lock()
        self._spawn_callers = {}
        self._model_subscriber = rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self._model_states_callback,
            queue_size=1,
        )
        self._timeout = float(rospy.get_param("~readiness_timeout", 300.0))
        self._spawn_call_timeout = float(rospy.get_param(
            "~spawn_service_call_timeout",
            DEFAULT_SPAWN_SERVICE_CALL_TIMEOUT,
        ))
        self._controller_call_timeout = float(rospy.get_param(
            "~controller_service_call_timeout",
            DEFAULT_CONTROLLER_SERVICE_CALL_TIMEOUT,
        ))
        self._anymal_controller = str(rospy.get_param("~anymal_controller", "champ"))
        # Wall seconds: the first start of tbai compiles its model libraries (75 to 105 s here), standing up takes
        # 10 simulated seconds.
        self._tbai_timeout = float(rospy.get_param("~tbai_ready_timeout", 1800.0))
        self._spawn_pose_xy_tolerance = float(rospy.get_param(
            "~spawn_pose_xy_tolerance",
            DEFAULT_SPAWN_POSE_XY_TOLERANCE,
        ))
        self._spawn_pose_z_tolerance = float(rospy.get_param(
            "~spawn_pose_z_tolerance",
            DEFAULT_SPAWN_POSE_Z_TOLERANCE,
        ))
        timeout_and_tolerance_values = (
            self._timeout,
            self._spawn_call_timeout,
            self._controller_call_timeout,
            self._spawn_pose_xy_tolerance,
            self._spawn_pose_z_tolerance,
        )
        if not all(
                math.isfinite(value) and value > 0.0
                for value in timeout_and_tolerance_values):
            raise RuntimeError(
                "all Scout spawn/readiness timeouts and tolerances must be "
                "finite and positive")
        # ~more_robots: the fourth robot of a team of four (campus_three.launch), listed after the three of ~robots
        listed = rospy.get_param("~robots") + rospy.get_param("~more_robots", [])
        self._robots = listed
        # The explicit launch roster remains authoritative. Never wait for or
        # insert Robot3 in the opt-in two-robot experiment.
        enabled_count = int(rospy.get_param(
            "~enabled_robot_count", len(self._robots)))
        if not 1 <= enabled_count <= len(self._robots):
            raise RuntimeError("enabled_robot_count must select one to %d listed robots" % len(self._robots))
        self._robots = self._robots[:enabled_count]
        # SKID_SOLO (campus_three.launch): only that robot, with its listed pose.
        only = str(rospy.get_param("~only_robot", "") or "")
        if only:
            self._robots = [r for r in listed if r.get("name") == only]
            if not self._robots:
                raise RuntimeError("only_robot %s is not in the listed robots" % only)

    def _model_states_callback(self, message):
        with self._model_lock:
            self._model_poses = {
                name: (pose.position.x, pose.position.y, pose.position.z)
                for name, pose in zip(message.name, message.pose)
            }

    def _model_matches_requested_pose(self, name, requested_position):
        with self._model_lock:
            observed = self._model_poses.get(name)
        if observed is None:
            return False
        xy_error = math.hypot(
            observed[0] - requested_position.x,
            observed[1] - requested_position.y,
        )
        z_error = abs(observed[2] - requested_position.z)
        return (
            xy_error <= self._spawn_pose_xy_tolerance and
            z_error <= self._spawn_pose_z_tolerance)

    @staticmethod
    def _wait_until(predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            result = predicate(remaining)
            if result and time.monotonic() <= deadline:
                return result
            time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))
        raise RuntimeError("timed out waiting for " + description)

    def _wait_for_service_wall(self, service_name):
        def available(remaining):
            try:
                rospy.wait_for_service(
                    service_name, timeout=min(0.5, remaining))
                return True
            except rospy.ROSException:
                return False

        self._wait_until(available, self._timeout, service_name)

    def _spawn(self, robot):
        platform = str(robot.get("platform", "scout"))
        tbai = platform == "anymal_c" and self._anymal_controller == "tbai"
        required = TBAI_CONTROLLERS if tbai else PLATFORM_CONTROLLERS[platform]
        name = str(robot["name"]).strip("/")
        description_param = "/{}/robot_description".format(name)
        model_xml = self._wait_until(
            lambda _remaining: rospy.get_param(description_param, ""),
            self._timeout,
            description_param,
        )

        request = SpawnModelRequest()
        request.model_name = name
        request.model_xml = model_xml
        request.robot_namespace = "/" + name
        request.reference_frame = "world"
        request.initial_pose = Pose()
        request.initial_pose.position.x = float(robot["x"])
        request.initial_pose.position.y = float(robot["y"])
        request.initial_pose.position.z = float(robot["z"])
        if robot.get("platform") == "drone":
            request.initial_pose.position.z += float(rospy.get_param("~drone_altitude_m", 2.0))
        if robot.get("platform") == "anymal_c":
            # The zero-joint toe extends 0.63 m below the base, before CHAMP
            # bends into its 0.43 m stance. Clear the 0.5 m indoor/tunnel spawn.
            request.initial_pose.position.z += 0.20
        # A drone hovers level; the scene's roll/pitch are for wheels on the ground.
        level = robot.get("platform") == "drone"
        quaternion = quaternion_from_euler(
            0.0 if level else float(robot.get("roll", 0.0)),
            0.0 if level else float(robot.get("pitch", 0.0)),
            float(robot["yaw"]))
        request.initial_pose.orientation.x = quaternion[0]
        request.initial_pose.orientation.y = quaternion[1]
        request.initial_pose.orientation.z = quaternion[2]
        request.initial_pose.orientation.w = quaternion[3]

        rospy.loginfo("[Sequential Spawn] requesting model=%s", name)
        spawn_service_name = "/gazebo/spawn_urdf_model"
        if name not in self._spawn_callers:
            self._spawn_callers[name] = BoundedServiceCaller(
                rospy.ServiceProxy(spawn_service_name, SpawnModel),
                "{}[{}]".format(spawn_service_name, name),
            )
        spawn_service = self._spawn_callers[name]
        try:
            response = spawn_service.call(self._spawn_call_timeout, request)
            if not response.success:
                rospy.logwarn(
                    "[Sequential Spawn] Gazebo returned success=false for %s: "
                    "%s; waiting for observable model state",
                    name,
                    response.status_message,
                )
        except (rospy.ServiceException, ServiceCallTimeout) as error:
            # Gazebo may finish insertion after the service-side timeout.  The
            # model/controller checks below decide whether the spawn succeeded.
            rospy.logwarn(
                "[Sequential Spawn] spawn service raised for %s: %s; "
                "waiting for observable model state",
                name,
                error,
            )

        self._wait_until(
            lambda _remaining: self._model_matches_requested_pose(
                name, request.initial_pose.position),
            self._timeout,
            "Gazebo model {} at its requested spawn pose".format(name),
        )
        rospy.loginfo(
            "[Sequential Spawn] model=%s is present at the requested pose",
            name,
        )

        if not required:
            rospy.set_param("~{}_ready".format(name), True)
            rospy.loginfo("[Sequential Spawn] model=%s is ready (no controllers)", name)
            return
        service_name = "/{}/controller_manager/list_controllers".format(name)
        self._wait_for_service_wall(service_name)
        list_controllers = BoundedServiceCaller(
            rospy.ServiceProxy(service_name, ListControllers),
            service_name,
        )
        last_states = {}

        def controllers_running(remaining):
            nonlocal last_states
            try:
                response = list_controllers.call(
                    min(self._controller_call_timeout, remaining))
            except (rospy.ServiceException, ServiceCallTimeout):
                return False
            last_states = {
                controller.name: controller.state
                for controller in response.controller
            }
            return all(
                last_states.get(controller) == "running"
                for controller in required
            )

        try:
            self._wait_until(
                controllers_running,
                self._timeout,
                "running controllers for {}".format(name),
            )
        except RuntimeError:
            missing = {
                controller: last_states.get(controller, "missing")
                for controller in required
                if last_states.get(controller) != "running"
            }
            raise RuntimeError(
                "controllers not running for {}: {}".format(name, missing)
            )
        if tbai:
            ready_param = "/{}/tbai/ready".format(name)
            self._wait_until(
                lambda _remaining: bool(rospy.get_param(ready_param, False)),
                self._tbai_timeout,
                "tbai standing ({})".format(ready_param),
            )
            rospy.loginfo("[Sequential Spawn] model=%s stands under tbai", name)
        rospy.set_param("~{}_ready".format(name), True)
        rospy.loginfo(
            "[Sequential Spawn] model=%s and its %d controllers are ready",
            name, len(required),
        )

    def run(self):
        if (
            not isinstance(self._robots, list)
            or not self._robots
        ):
            raise RuntimeError("~robots must contain at least one robot entry")
        names = [str(robot.get("name", "")).strip("/") for robot in self._robots]
        if len(set(names)) != len(names) or any(not name for name in names):
            raise RuntimeError("~robots must contain unique non-empty names")

        rospy.set_param("/skid_exploration/spawn_ready", False)
        # A retained master must not advertise a prior run's per-robot
        # readiness while new sensor/startup gates are waiting for this run.
        for name in names:
            rospy.set_param("~{}_ready".format(name), False)
        self._wait_for_service_wall("/gazebo/spawn_urdf_model")
        # No robot enters the simulator before the ANYmal's controller is up. Its first start in a container compiles a
        # model library; a robot inserted meanwhile lies limp and rolls over on a slope (mine: 7 s at 9 deg).
        for robot, name in zip(self._robots, names):
            if robot.get("platform") != "anymal_c" or self._anymal_controller != "tbai":
                continue
            ready = "/{}/tbai/library_ready".format(name)
            if not rospy.get_param(ready, False):
                rospy.loginfo("[Sequential Spawn] waiting for the walking controller of %s before any robot enters; the "
                              "first start in a container compiles for about a minute", name)
            self._wait_until(lambda _remaining: rospy.get_param(ready, False), self._tbai_timeout,
                             "the walking controller of {} (model library)".format(name))
        for robot in self._robots:
            self._spawn(robot)

        # The start of the run: every robot is in and the ANYmal stands. Odometry, planners and controllers of all robots
        # wait for it; run_scene.sh counts STOP from it.
        rospy.set_param("/skid_exploration/start_s", rospy.get_time())
        rospy.set_param("/skid_exploration/spawn_ready", True)
        rospy.loginfo(
            "[Sequential Spawn] all %d Scout(s) and their controllers are ready",
            len(self._robots),
        )
        # This node is required by roslaunch.  Remaining alive turns a failed
        # spawn into a launch failure while permitting a successful launch to
        # continue for the full experiment.
        rospy.spin()


def main():
    rospy.init_node("sequential_scout_spawner")
    try:
        SequentialScoutSpawner().run()
    except Exception as error:  # pylint: disable=broad-except
        rospy.logfatal("[Sequential Spawn] %s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
