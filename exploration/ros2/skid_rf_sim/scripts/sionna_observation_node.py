#!/usr/bin/env python3
"""ROS 2 snapshot bridge for distance-only RF or opt-in Sionna RT."""

import array
import importlib
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from skid_rf_sim.ipc_contract import (
    ContractError, FixedSourceModelGuard, LatestSnapshotBuffer, PROTOCOL_VERSION,
    SimulationClockGuard, canonical_json, configured_radios,
    expected_directed_links, radios_from_model_states, validate_snapshot)
from skid_rf_sim.msg import (
    SionnaLinkObservation, SionnaObservationStatus)
from skid_rf_sim.scene_contract import (
    validate_campus_scene, validate_flat_fixed_anchor_scene, validate_scene_scenario, validate_aede_scene,
    GAZEBO_MAPS_SCENARIOS, TRAVEL_SCENARIOS)
from skid_rf_sim.gazebo_maps_contract import validate_gazebo_maps_scene

TF_MESSAGE_TYPE = "tf2_msgs/msg/TFMessage"
MODEL_STATES_TYPE = "gazebo_msgs/msg/ModelStates"
DEFAULT_MODEL_POSES_TOPICS = {
    TF_MESSAGE_TYPE: "/skid/model_poses",
    MODEL_STATES_TYPE: "/gazebo/model_states",
}
# Parameters every rclpy node has; they are not part of the RF configuration.
NODE_PARAMETERS = ("use_sim_time", "start_type_description_service")


def plain_value(value):
    """rclpy array parameters may be array.array; the worker needs JSON lists."""
    if isinstance(value, (array.array, list, tuple)):
        return [plain_value(item) for item in value]
    return value


def nested_parameters(parameters):
    """Rebuild ROS 1's nested private namespace from dotted ROS 2 names."""
    config = {}
    for name in sorted(parameters):
        if name in NODE_PARAMETERS or name.startswith("qos_overrides."):
            continue
        keys = name.split(".")
        level = config
        for key in keys[:-1]:
            level = level.setdefault(key, {})
            if not isinstance(level, dict):
                raise ContractError("parameter {} conflicts with a scalar".format(name))
        level[keys[-1]] = plain_value(parameters[name])
    return config


def model_poses_from_tf(message):
    """One world-frame transform per model: child_frame_id is the model name."""
    return SimpleNamespace(
        name=[transform.child_frame_id for transform in message.transforms],
        pose=[SimpleNamespace(position=transform.transform.translation,
                              orientation=transform.transform.rotation)
              for transform in message.transforms])


def time_from_sec(seconds):
    stamp = Time()
    stamp.sec = int(math.floor(seconds))
    stamp.nanosec = int(round((seconds - stamp.sec) * 1e9))
    if stamp.nanosec >= 1000000000:
        stamp.sec += 1
        stamp.nanosec -= 1000000000
    return stamp


class ObservationNode(object):
    def __init__(self, node):
        self.node = node
        self.logger = node.get_logger()
        self.config = nested_parameters({
            name: parameter.value for name, parameter in
            node.get_parameters_by_prefix("").items()})
        self._validate_configuration()
        for name in ("propagation_model", "backend", "worker_python", "scene_id", "config_id"):
            if node.has_parameter(name):
                node.set_parameters([Parameter(name, value=self.config[name])])
            else:
                node.declare_parameter(name, self.config[name])
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.clock_guard = SimulationClockGuard()
        self.fixed_model_guard = FixedSourceModelGuard(self.config, self.fixed_radio_ids)
        self.latest = LatestSnapshotBuffer()
        self.worker = None
        self.worker_ready = False
        self.worker_busy = False
        self.worker_versions = {}
        self.stopping = False
        self.last_created_stamp_ns = None
        self.next_snapshot_id = 1
        self.counters = {
            "snapshots_created": 0, "snapshots_submitted": 0,
            "snapshots_dropped": 0, "repeated_sim_stamp_count": 0,
            "reset_count": 0, "invalid_snapshot_count": 0,
            "results_received": 0, "results_rejected": 0,
            "stale_result_count": 0,
        }
        self.last_metrics = {
            "last_valid_links": 0, "last_no_path_links": 0,
            "last_error_links": 0, "last_compute_duration_s": 0.0,
            "last_observation_age_s": 0.0, "worker_max_rss_bytes": 0,
            "last_status": "STARTING", "last_detail": "",
            "latest_source_stamp_sec": 0.0, "latest_snapshot_id": 0,
        }
        log_dir = Path(self.config["logging"]["directory"])
        log_dir.mkdir(parents=True, exist_ok=True)
        self.snapshot_log = (log_dir / self.config["logging"][
            "snapshot_jsonl"]).open("a", encoding="utf-8", buffering=1)
        self.observation_log = (log_dir / self.config["logging"][
            "observation_jsonl"]).open("a", encoding="utf-8", buffering=1)
        self.worker_event_log = (log_dir / self.config["logging"][
            "worker_jsonl"]).open("a", encoding="utf-8", buffering=1)
        self.worker_stderr = (log_dir / self.config["logging"][
            "worker_stderr"]).open("a", encoding="utf-8", buffering=1)
        self.link_publisher = node.create_publisher(
            SionnaLinkObservation, "/sionna_observation/links", 100)
        # ROS 1 latch: late subscribers get the last status/markers.
        self.status_publisher = node.create_publisher(
            SionnaObservationStatus, "/sionna_observation/status", QoSProfile(
                depth=2, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Ground-truth visualization only. No navigation, registration, or
        # communication consumer subscribes to this marker topic.
        self.marker_publisher = node.create_publisher(
            MarkerArray, "/sionna_observation/radio_markers", QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._start_worker()
        self.scheduler_thread = threading.Thread(
            target=self._scheduler_loop, name="sionna-snapshot-scheduler",
            daemon=True)
        self.scheduler_thread.start()
        self.status_thread = threading.Thread(
            target=self._status_loop, name="sionna-status-publisher",
            daemon=True)
        self.status_thread.start()
        self.subscriber = node.create_subscription(
            self.model_poses_class, self.model_poses_topic,
            self._model_poses, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.logger.info("Sionna observation model poses: {} [{}]".format(
            self.model_poses_topic, self.model_poses_type))

    def _validate_configuration(self):
        model = self.config.setdefault("propagation_model", "distance_only")
        if model not in ("distance_only", "sionna_rt"):
            raise ContractError("unsupported RF propagation_model: {}".format(model))
        if model == "distance_only":
            # No Sionna environment, RF mesh, materials or visibility queries.
            self.config["worker_python"] = sys.executable
            self.config["backend"] = "distance_only"
            self.config["scene_id"] = self.config["scenario"] + "_distance_only"
            suffix = ":distance_only_fspl_v1"
            if not self.config["config_id"].endswith(suffix):
                self.config["config_id"] += suffix
            minimum = float(self.config.setdefault("distance_min_m", 1.0))
            if not math.isfinite(minimum) or minimum <= 0.0:
                raise ContractError("distance_min_m must be positive")
        elif os.environ.get("SKID_SIONNA_BACKEND"):
            self.config["backend"] = os.environ["SKID_SIONNA_BACKEND"]
        mvsim_scenarios = ("forest", "urban_street")
        if self.config.get("scenario") not in ("garage", "campus", "flat_fixed_anchor", "tunnel", "indoor") + GAZEBO_MAPS_SCENARIOS + TRAVEL_SCENARIOS + mvsim_scenarios:
            raise ContractError("unsupported Sionna scene scenario")
        if self.config.get("scenario") in mvsim_scenarios and model != "distance_only":
            raise ContractError("MVSim scenes currently support distance-only RF")
        required_paths = ("worker_python", "worker_script")
        if model == "sionna_rt":
            required_paths += ("scene_path", "scene_metadata_path")
        for name in required_paths:
            path = Path(self.config.get(name, ""))
            if not path.is_file():
                raise ContractError("{} does not exist: {}".format(name, path))
        if model == "sionna_rt" and self.config.get("backend") not in (
                "llvm_ad_mono_polarized", "cuda_ad_mono_polarized"):
            raise ContractError("unsupported Sionna backend")
        for name in ("frequency_hz", "update_hz", "max_snapshot_age_s",
                     "max_result_age_s", "status_publish_hz"):
            value = float(self.config.get(name, 0.0))
            if not math.isfinite(value) or value <= 0.0:
                raise ContractError("{} must be positive".format(name))
        self.max_ipc_bytes = int(self.config.get("max_ipc_bytes", 0))
        if self.max_ipc_bytes < 1024:
            raise ContractError("max_ipc_bytes is too small")
        if model == "sionna_rt":
            self._validate_rt_scene()
        (self.radio_ids, self.fixed_radio_ids, self.mobile_radio_ids,
         self.radio_source_types) = configured_radios(self.config)
        self.period_ns = int(round(1e9 / float(self.config["update_hz"])))
        self._select_model_poses_input()

    def _select_model_poses_input(self):
        # Gazebo Classic ModelStates is optional; gz worlds arrive as TFMessage.
        self.model_poses_type = self.config.get("model_poses_type") or TF_MESSAGE_TYPE
        if self.model_poses_type not in DEFAULT_MODEL_POSES_TOPICS:
            raise ContractError("unsupported model_poses_type: {}".format(
                self.model_poses_type))
        self.model_poses_topic = (self.config.get("model_poses_topic")
                                  or DEFAULT_MODEL_POSES_TOPICS[self.model_poses_type])
        if self.model_poses_type == MODEL_STATES_TYPE:
            try:
                self.model_poses_class = importlib.import_module(
                    "gazebo_msgs.msg").ModelStates
            except ImportError:
                raise ContractError("model_poses_type {} needs gazebo_msgs".format(
                    MODEL_STATES_TYPE))
        else:
            self.model_poses_class = TFMessage

    def _validate_rt_scene(self):
        metadata = json.loads(Path(self.config["scene_metadata_path"])
                              .read_text(encoding="utf-8"))
        validate_scene_scenario(self.config["scenario"], metadata)
        if self.config.get("scenario") == "campus":
            validate_campus_scene(self.config, metadata)
        if self.config.get("scenario") == "flat_fixed_anchor":
            validate_flat_fixed_anchor_scene(self.config, metadata)
        if self.config.get("scenario") in ("tunnel", "indoor"):
            validate_aede_scene(self.config, metadata)
        if self.config.get("scenario") in GAZEBO_MAPS_SCENARIOS + TRAVEL_SCENARIOS:
            validate_gazebo_maps_scene(self.config, metadata)
        if metadata.get("scene_id") != self.config.get("scene_id"):
            raise ContractError("scene metadata identity mismatch")
        if metadata.get("sionna_from_gazebo_world") != \
                "identity; metres; right-handed Z-up":
            raise ContractError("scene coordinate contract mismatch")
        configured_min = [float(item) for item in
                          self.config["scene_bounds"]["minimum"]]
        configured_max = [float(item) for item in
                          self.config["scene_bounds"]["maximum"]]
        for actual, configured in zip(metadata["bounds_min_m"], configured_min):
            if abs(float(actual) - configured) > 1e-5:
                raise ContractError("scene minimum bound mismatch")
        for actual, configured in zip(metadata["bounds_max_m"], configured_max):
            if abs(float(actual) - configured) > 1e-5:
                raise ContractError("scene maximum bound mismatch")

    @staticmethod
    def _point(values):
        point = Point()
        point.x, point.y, point.z = (float(value) for value in values)
        return point

    def _publish_radio_markers(self, radios, stamp):
        if not self.config.get("publish_ground_truth_markers", True):
            return
        by_id = {radio["id"]: radio for radio in radios}
        markers = MarkerArray()
        colors = {
            "base": (1.0, 0.75, 0.05),
            "robot1": (0.0, 0.8, 1.0),
            "robot2": (1.0, 0.35, 0.05),
            "robot3": (0.55, 0.25, 1.0),
            "robot4": (0.95, 0.2, 0.55),
        }
        for index, radio_id in enumerate(self.radio_ids):
            radio = by_id[radio_id]
            position = radio["position"]
            red, green, blue = colors.get(radio_id, (1.0, 0.75, 0.05))
            sphere = Marker()
            sphere.header.frame_id = "world"
            sphere.header.stamp = stamp
            sphere.ns = "sionna_radio_gt_visualization"
            sphere.id = index * 3
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = self._point(position)
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = (
                1.5 if radio_id in self.fixed_radio_ids else 1.0)
            sphere.color.r, sphere.color.g, sphere.color.b = red, green, blue
            sphere.color.a = 0.95
            markers.markers.append(sphere)

            label = Marker()
            label.header = sphere.header
            label.ns = "sionna_radio_gt_labels"
            label.id = index * 3 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = self._point(
                [position[0], position[1], position[2] + 1.6])
            label.pose.orientation.w = 1.0
            label.scale.z = 1.2
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            label.text = "{} radio (GT visual only) z={:.2f} m".format(
                radio_id, float(position[2]))
            markers.markers.append(label)

        fixed_id = self.fixed_radio_ids[0]
        installation = self.config["radios"][fixed_id]["installation"]
        base = by_id[fixed_id]["position"]
        pole = Marker()
        pole.header.frame_id = "world"
        pole.header.stamp = stamp
        pole.ns = "sionna_base_installation_gt"
        pole.id = 100
        pole.type = Marker.LINE_LIST
        pole.action = Marker.ADD
        pole.scale.x = 0.15
        pole.color.r, pole.color.g, pole.color.b, pole.color.a = (
            1.0, 0.75, 0.05, 0.9)
        pole.points = [
            self._point([base[0], base[1],
                         float(installation["floor_world_z_m"])]),
            self._point(base),
        ]
        markers.markers.append(pole)
        self.marker_publisher.publish(markers)

    def _init_message(self):
        return {
            "type": "init", "protocol_version": PROTOCOL_VERSION,
            "propagation_model": self.config["propagation_model"],
            "distance_min_m": float(self.config.get("distance_min_m", 1.0)),
            "scene_path": self.config.get("scene_path", ""),
            "scene_id": self.config["scene_id"],
            "config_id": self.config["config_id"],
            "backend": self.config["backend"],
            "frequency_hz": float(self.config["frequency_hz"]),
            "antenna_pattern": self.config["antenna_pattern"],
            "polarization": self.config["polarization"],
            "radio_ids": list(self.radio_ids),
            "radio_source_types": dict(self.radio_source_types),
            "fixed_radios": {radio_id: {
                "position": list(self.config["radios"][radio_id]["fixed_position"]),
                "orientation": list(self.config["radios"][radio_id]["fixed_orientation_sionna"]),
                "tx_power_dbm": float(self.config["radios"][radio_id]["tx_power_dbm"]),
            } for radio_id in self.fixed_radio_ids},
            "max_snapshot_age_s": float(self.config["max_snapshot_age_s"]),
            "solver": dict(self.config.get("solver", {})),
            "enable_test_controls": bool(
                self.config.get("enable_test_controls", False)),
        }

    def _start_worker(self):
        command = [self.config["worker_python"], self.config["worker_script"],
                   "--max-ipc-bytes", str(self.max_ipc_bytes)]
        try:
            self.worker = subprocess.Popen(
                command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=self.worker_stderr, bufsize=0, start_new_session=True)
            payload = (canonical_json(self._init_message()) + "\n").encode(
                "utf-8")
            self.worker.stdin.write(payload)
            self.worker.stdin.flush()
            ready_fds, _, _ = select.select(
                [self.worker.stdout], [], [], float(
                    self.config.get("worker_startup_timeout_s", 30.0)))
            if not ready_fds:
                raise RuntimeError("timed out waiting for RF worker")
            line = self.worker.stdout.readline(self.max_ipc_bytes + 1)
            response = json.loads(line.decode("utf-8"))
            self._log(self.worker_event_log, response)
            if response.get("type") != "ready":
                raise RuntimeError(response.get("detail", "worker init failed"))
            with self.lock:
                self.worker_ready = True
                self.worker_versions = response
                self.last_metrics["worker_max_rss_bytes"] = int(
                    response.get("worker_max_rss_bytes", 0))
                self.last_metrics["last_status"] = "READY"
            reader = threading.Thread(
                target=self._reader_loop, name="sionna-worker-reader",
                daemon=True)
            reader.start()
            self.reader_thread = reader
            self.logger.info("Sionna observation worker ready: backend={} scene={}".format(
                self.config["backend"], self.config["scene_id"]))
        except Exception as error:
            self._mark_worker_failed("WORKER_START_ERROR", str(error))
            self.logger.error("Sionna observation worker failed to start: {}".format(error))

    @staticmethod
    def _log(stream, value):
        stream.write(json.dumps(value, sort_keys=True, allow_nan=False) + "\n")

    def _mark_worker_failed(self, status, detail):
        with self.condition:
            self.worker_ready = False
            self.worker_busy = False
            self.last_metrics["last_status"] = status
            self.last_metrics["last_detail"] = detail
            self.condition.notify_all()

    def _reader_loop(self):
        while not self.stopping:
            line = self.worker.stdout.readline(self.max_ipc_bytes + 1)
            if not line:
                if not self.stopping:
                    code = self.worker.poll()
                    self._mark_worker_failed(
                        "WORKER_EXITED", "worker stdout closed; exit={}".format(
                            code))
                return
            try:
                if len(line) > self.max_ipc_bytes or not line.endswith(b"\n"):
                    raise ContractError("worker response exceeds IPC limit")
                response = json.loads(line.decode("utf-8"))
                self._log(self.worker_event_log, response)
                self._handle_worker_response(response)
            except Exception as error:
                with self.condition:
                    self.counters["results_rejected"] += 1
                    self.worker_busy = False
                    self.last_metrics["last_status"] = "INVALID_WORKER_RESULT"
                    self.last_metrics["last_detail"] = str(error)
                    self.condition.notify_all()

    def _handle_worker_response(self, response):
        with self.condition:
            if self.fixed_model_guard.failed:
                # A solver may finish an older valid snapshot after the actual
                # fixed model moved/disappeared. Never publish that stale truth.
                self.counters["results_rejected"] += 1
                self.worker_busy = False
                self.last_metrics["last_status"] = self.fixed_model_guard.status
                self.last_metrics["last_detail"] = self.fixed_model_guard.detail
                self.condition.notify_all()
                return
        if response.get("type") == "snapshot_error":
            with self.condition:
                self.counters["results_rejected"] += 1
                self.worker_busy = False
                self.last_metrics["last_status"] = "COMPUTE_ERROR"
                self.last_metrics["last_detail"] = response.get("detail", "")
                self.condition.notify_all()
            return
        if response.get("type") != "result":
            raise ContractError("unexpected worker response type")
        links = response.get("links")
        expected_links = expected_directed_links(self.radio_ids)
        if not isinstance(links, list) or len(links) != len(expected_links):
            raise ContractError("worker must return every active directed link")
        found = {(item.get("tx_id"), item.get("rx_id")) for item in links}
        if found != expected_links:
            raise ContractError("worker link identifiers are invalid")
        if any(item.get("tx_source_type") != self.radio_source_types[item["tx_id"]]
               for item in links):
            raise ContractError("worker transmitter source type is invalid")
        receive_ns = time.monotonic_ns()
        age_s = (receive_ns - int(
            response["capture_wall_monotonic_ns"])) / 1e9
        with self.condition:
            self.worker_busy = False
            if self.fixed_model_guard.failed:
                self.counters["results_rejected"] += 1
                self.last_metrics["last_status"] = self.fixed_model_guard.status
                self.last_metrics["last_detail"] = self.fixed_model_guard.detail
                self.condition.notify_all()
                return
            current_run = self.clock_guard.run_id
            if int(response["run_id"]) != current_run:
                self.counters["results_rejected"] += 1
                self.last_metrics["last_status"] = "OLD_RUN_REJECTED"
                self.last_metrics["last_detail"] = (
                    "result run {} != current run {}".format(
                        response["run_id"], current_run))
                self.condition.notify_all()
                return
            self.counters["results_received"] += 1
            stale = age_s > float(self.config["max_result_age_s"])
            if stale:
                self.counters["stale_result_count"] += 1
            valid_count = no_path_count = error_count = 0
            for link in links:
                status = "STALE_RESULT" if stale else link["status"]
                if status == "VALID":
                    valid_count += 1
                elif status == "NO_PATH":
                    no_path_count += 1
                else:
                    error_count += 1
                message = SionnaLinkObservation()
                message.source_stamp = time_from_sec(
                    float(response["source_stamp_sec"]))
                message.run_id = int(response["run_id"])
                message.snapshot_id = int(response["snapshot_id"])
                message.tx_id = link["tx_id"]
                message.tx_source_type = link["tx_source_type"]
                message.rx_id = link["rx_id"]
                message.compute_start_monotonic_ns = int(
                    response["compute_start_monotonic_ns"])
                message.compute_end_monotonic_ns = int(
                    response["compute_end_monotonic_ns"])
                message.compute_duration_s = float(
                    response["compute_duration_s"])
                message.observation_age_s = float(age_s)
                message.path_gain_linear = self._number_or_nan(
                    link.get("path_gain_linear"))
                message.path_gain_db = self._number_or_nan(
                    link.get("path_gain_db"))
                message.simulated_rx_power_dbm = self._number_or_nan(
                    link.get("simulated_rx_power_dbm"))
                message.path_count = int(link["path_count"])
                message.status = status
                message.detail = ("result exceeded age limit" if stale else
                                  link.get("detail", ""))
                message.scene_id = response["scene_id"]
                message.config_id = response["config_id"]
                message.sionna_version = response["sionna_version"]
                message.mitsuba_version = response["mitsuba_version"]
                message.drjit_version = response["drjit_version"]
                message.backend = response["backend"]
                self.link_publisher.publish(message)
            self.last_metrics.update({
                "latest_source_stamp_sec": float(response["source_stamp_sec"]),
                "latest_snapshot_id": int(response["snapshot_id"]),
                "last_valid_links": valid_count,
                "last_no_path_links": no_path_count,
                "last_error_links": error_count,
                "last_compute_duration_s": float(
                    response["compute_duration_s"]),
                "last_observation_age_s": float(age_s),
                "worker_max_rss_bytes": int(
                    response.get("worker_max_rss_bytes", 0)),
                "last_status": "STALE_RESULT" if stale else "OK",
                "last_detail": "result exceeded age limit" if stale else "",
            })
            observation_record = dict(response)
            observation_record["receive_wall_monotonic_ns"] = receive_ns
            observation_record["measured_observation_age_s"] = age_s
            observation_record["stale_result"] = stale
            self._log(self.observation_log, observation_record)
            self.condition.notify_all()

    @staticmethod
    def _number_or_nan(value):
        return float("nan") if value is None else float(value)

    def _model_poses(self, message):
        if self.model_poses_class is TFMessage:
            message = model_poses_from_tf(message)
        self._model_states(message)

    def _model_states(self, message):
        stamp = self.node.get_clock().now()
        stamp_ns = stamp.nanoseconds
        with self.condition:
            # Check every actual model pose update, including repeated stamps
            # and callbacks between RF sampling times; this is sensor-only GT.
            if not self.fixed_model_guard.observe(message):
                self.last_metrics["last_status"] = self.fixed_model_guard.status
                self.last_metrics["last_detail"] = self.fixed_model_guard.detail
                self.last_metrics["last_valid_links"] = 0
                if self.latest.clear():
                    self.counters["snapshots_dropped"] += 1
                self.condition.notify_all()
                return
            event, run_id = self.clock_guard.observe(stamp_ns)
            if event == "REPEAT":
                self.counters["repeated_sim_stamp_count"] += 1
                return
            if event == "RESET":
                self.counters["reset_count"] += 1
                if self.latest.clear():
                    self.counters["snapshots_dropped"] += 1
                self.last_created_stamp_ns = None
            if self.last_created_stamp_ns is not None \
                    and stamp_ns - self.last_created_stamp_ns < self.period_ns:
                return
            indices = {name: index for index, name in enumerate(message.name)}
            missing = [self.config["radios"][radio_id]["model_name"]
                       for radio_id in self.mobile_radio_ids
                       if self.config["radios"][radio_id]["model_name"]
                       not in indices]
            if missing:
                self.last_metrics["last_status"] = "WAITING_FOR_MODELS"
                self.last_metrics["last_detail"] = ",".join(missing)
                return
            try:
                radios = radios_from_model_states(
                    self.config, self.radio_ids, self.fixed_radio_ids, message)
                snapshot = {
                    "type": "snapshot", "protocol_version": PROTOCOL_VERSION,
                    "run_id": run_id, "snapshot_id": self.next_snapshot_id,
                    "source_stamp_sec": stamp_ns / 1e9,
                    "capture_wall_monotonic_ns": time.monotonic_ns(),
                    "radios": radios,
                }
                validate_snapshot(
                    snapshot, radio_ids=self.radio_ids, bounds=(
                        self.config["scene_bounds"]["minimum"],
                        self.config["scene_bounds"]["maximum"]),
                    margin=float(self.config["scene_bounds"][
                        "validation_margin_m"]),
                    max_ipc_bytes=self.max_ipc_bytes)
                self._publish_radio_markers(radios, stamp.to_msg())
            except Exception as error:
                self.counters["invalid_snapshot_count"] += 1
                self.last_metrics["last_status"] = "INVALID_SNAPSHOT"
                self.last_metrics["last_detail"] = str(error)
                return
            self.next_snapshot_id += 1
            self.last_created_stamp_ns = stamp_ns
            self.counters["snapshots_created"] += 1
            if self.latest.put(snapshot):
                self.counters["snapshots_dropped"] += 1
            self._log(self.snapshot_log, snapshot)
            self.condition.notify_all()

    def _scheduler_loop(self):
        while not self.stopping:
            with self.condition:
                while not self.stopping and (
                        not self.worker_ready or self.worker_busy
                        or self.fixed_model_guard.failed
                        or not self.latest.has_value()):
                    self.condition.wait(timeout=0.5)
                if self.stopping:
                    return
                snapshot = self.latest.pop()
                self.worker_busy = True
            try:
                payload = (canonical_json(snapshot) + "\n").encode("utf-8")
                self.worker.stdin.write(payload)
                self.worker.stdin.flush()
                with self.lock:
                    self.counters["snapshots_submitted"] += 1
            except Exception as error:
                self._mark_worker_failed("WORKER_WRITE_ERROR", str(error))

    def _status_loop(self):
        period = 1.0 / float(self.config["status_publish_hz"])
        while not self.stopping and rclpy.ok():
            try:
                self._publish_status()
            except Exception:
                # The context may shut down between the check and publish.
                if self.stopping or not rclpy.ok():
                    return
                raise
            time.sleep(period)

    def _publish_status(self):
        with self.lock:
            message = SionnaObservationStatus()
            message.latest_source_stamp = time_from_sec(
                self.last_metrics["latest_source_stamp_sec"])
            message.run_id = self.clock_guard.run_id
            message.latest_snapshot_id = self.last_metrics[
                "latest_snapshot_id"]
            message.worker_alive = self.worker is not None \
                and self.worker.poll() is None
            message.worker_ready = self.worker_ready
            message.worker_busy = self.worker_busy
            message.worker_pid = int(self.worker_versions.get("worker_pid", 0))
            for key, value in self.counters.items():
                setattr(message, key, value)
            for key in ("last_valid_links", "last_no_path_links",
                        "last_error_links", "last_compute_duration_s",
                        "last_observation_age_s", "worker_max_rss_bytes",
                        "last_status", "last_detail"):
                setattr(message, key, self.last_metrics[key])
            message.scene_id = self.config["scene_id"]
            message.config_id = self.config["config_id"]
            message.sionna_version = self.worker_versions.get(
                "sionna_version", "")
            message.mitsuba_version = self.worker_versions.get(
                "mitsuba_version", "")
            message.drjit_version = self.worker_versions.get(
                "drjit_version", "")
            message.backend = self.config["backend"]
            if self.fixed_model_guard.failed:
                message.last_status = self.fixed_model_guard.status
                message.last_detail = self.fixed_model_guard.detail
        self.status_publisher.publish(message)

    def shutdown(self):
        if self.stopping:
            return
        self.stopping = True
        with self.condition:
            self.condition.notify_all()
        if self.worker is not None and self.worker.poll() is None:
            try:
                self.worker.stdin.write(b'{"type":"shutdown"}\n')
                self.worker.stdin.flush()
                self.worker.wait(timeout=3.0)
            except Exception:
                self.worker.terminate()
                try:
                    self.worker.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.worker.kill()
        for stream in (self.snapshot_log, self.observation_log,
                       self.worker_event_log, self.worker_stderr):
            stream.close()


def main():
    rclpy.init(args=sys.argv)
    node = Node("sionna_observation",
                automatically_declare_parameters_from_overrides=True)
    observer = None
    try:
        observer = ObservationNode(node)
    except Exception as error:
        # A broken optional observer must not terminate the simulation stack.
        node.get_logger().error(
            "Sionna observation node configuration error: {}".format(error))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if observer is not None:
            observer.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
