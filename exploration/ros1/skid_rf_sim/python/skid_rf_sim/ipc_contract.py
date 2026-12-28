"""Bounded IPC and coordinate contracts for the Sionna observation process."""

from __future__ import division

import json
import math
import threading


PROTOCOL_VERSION = 1
RADIO_IDS = ("base", "robot1", "robot2", "robot3")
RADIO_SOURCE_FIXED_ANCHOR = "fixed_anchor"
RADIO_SOURCE_MOVING_PEER = "moving_peer"
LINK_STATUS_VALID = "VALID"
LINK_STATUS_NO_PATH = "NO_PATH"
LINK_STATUS_COMPUTE_ERROR = "COMPUTE_ERROR"
LINK_STATUS_STALE_INPUT = "STALE_INPUT"
LINK_STATUS_STALE_RESULT = "STALE_RESULT"


class ContractError(ValueError):
    """Raised when an IPC object violates the observation-only contract."""


class FixedModelMissingError(ContractError):
    """The optional, explicitly configured physical anchor model is absent."""


def canonical_json(value):
    return json.dumps(value, allow_nan=False, separators=(",", ":"),
                      sort_keys=True)


def encoded_size(value):
    return len((canonical_json(value) + "\n").encode("utf-8"))


def _finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ContractError("{} must be a number".format(name))
    result = float(value)
    if not math.isfinite(result):
        raise ContractError("{} must be finite".format(name))
    return result


def _positive_integer(value, name, allow_zero=False):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ContractError("{} must be an integer".format(name))
    if value < (0 if allow_zero else 1):
        raise ContractError("{} is out of range".format(name))
    return value


def _vector(value, length, name):
    if not isinstance(value, list) or len(value) != length:
        raise ContractError("{} must contain {} values".format(name, length))
    return [_finite_number(item, "{}[{}]".format(name, index))
            for index, item in enumerate(value)]


def normalize_quaternion(quaternion):
    values = _vector(list(quaternion), 4, "quaternion")
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-12:
        raise ContractError("quaternion norm is zero")
    return [value / norm for value in values]


def quaternion_multiply(left, right):
    lx, ly, lz, lw = normalize_quaternion(left)
    rx, ry, rz, rw = normalize_quaternion(right)
    return normalize_quaternion([
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ])


def quaternion_from_rpy(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return normalize_quaternion([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def rotate_vector(quaternion, vector):
    x, y, z, w = normalize_quaternion(quaternion)
    vx, vy, vz = _vector(list(vector), 3, "vector")
    # R(q) v, expanded to avoid normalizing the pure-vector quaternion.
    return [
        (1.0 - 2.0 * (y * y + z * z)) * vx
        + 2.0 * (x * y - z * w) * vy
        + 2.0 * (x * z + y * w) * vz,
        2.0 * (x * y + z * w) * vx
        + (1.0 - 2.0 * (x * x + z * z)) * vy
        + 2.0 * (y * z - x * w) * vz,
        2.0 * (x * z - y * w) * vx
        + 2.0 * (y * z + x * w) * vy
        + (1.0 - 2.0 * (x * x + y * y)) * vz,
    ]


def quaternion_to_sionna_orientation(quaternion):
    """Return Sionna's [alpha(z), beta(y), gamma(x)] Euler convention."""
    x, y, z, w = normalize_quaternion(quaternion)
    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sin_pitch) \
        if abs(sin_pitch) >= 1.0 else math.asin(sin_pitch)
    sin_yaw_cos_pitch = 2.0 * (w * z + x * y)
    cos_yaw_cos_pitch = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw_cos_pitch, cos_yaw_cos_pitch)
    return [yaw, pitch, roll]


def antenna_pose(base_position, base_quaternion, offset_xyz, offset_rpy):
    base = _vector(list(base_position), 3, "base_position")
    rotated_offset = rotate_vector(base_quaternion, offset_xyz)
    position = [base[index] + rotated_offset[index] for index in range(3)]
    antenna_quaternion = quaternion_multiply(
        base_quaternion, quaternion_from_rpy(*offset_rpy))
    return position, quaternion_to_sionna_orientation(antenna_quaternion)


def expected_directed_links(radio_ids=RADIO_IDS):
    return {(tx_id, rx_id) for tx_id in radio_ids for rx_id in radio_ids
            if tx_id != rx_id}


def configured_radios(config):
    """Resolve physical devices without conflating a fixed anchor with a peer.

    Legacy Garage/Campus files keep the original base/three-Scout contract.
    An explicit fixed_radio_ids list opts into a different fixed installation.
    Coordinates are an infrastructure-only input, never link metadata.
    """
    radios = config.get("radios", {})
    fixed_ids = config.get("fixed_radio_ids", ["base"])
    mobile_ids = config.get("active_robot_ids", list(RADIO_IDS[1:]))
    if "fixed_radio_ids" not in config and set(radios) != set(RADIO_IDS):
        raise ContractError("legacy config must define base and three Scouts")
    # Robot1..RobotN without a gap, or one robot alone (SKID_SOLO single-robot runs). Every one of them needs its radio
    # in the configuration (checked below), so the installation decides how many there are.
    if (not isinstance(mobile_ids, list) or not 1 <= len(mobile_ids) <= 9
            or (mobile_ids != ["robot%d" % (n + 1) for n in range(len(mobile_ids))]
                and not (len(mobile_ids) == 1 and mobile_ids[0] in ["robot%d" % n for n in range(1, 10)]))):
        raise ContractError("active_robot_ids must select Robot1 to RobotN without a gap or one robot alone")
    if (not isinstance(fixed_ids, list) or not fixed_ids
            or not all(isinstance(value, str) and value for value in fixed_ids)
            or len(set(fixed_ids + mobile_ids)) != len(fixed_ids + mobile_ids)):
        raise ContractError("fixed_radio_ids must be unique non-mobile identifiers")
    radio_ids = tuple(fixed_ids + mobile_ids)
    if not set(radio_ids).issubset(radios):
        raise ContractError("every selected physical radio must be configured")
    source_types = {}
    for radio_id in radio_ids:
        radio = radios[radio_id]
        source_type = (RADIO_SOURCE_FIXED_ANCHOR if radio_id in fixed_ids
                       else RADIO_SOURCE_MOVING_PEER)
        if radio.get("source_type", source_type) != source_type:
            raise ContractError("radio source_type disagrees with its installation")
        source_types[radio_id] = source_type
        _finite_number(radio.get("tx_power_dbm"), radio_id + ".tx_power_dbm")
        if radio_id in fixed_ids:
            position = _vector(radio.get("fixed_position"), 3,
                               radio_id + ".fixed_position")
            _vector(radio.get("fixed_orientation_sionna"), 3,
                    radio_id + ".fixed_orientation_sionna")
            if radio.get("model_name"):
                raise ContractError("fixed anchors must not follow a Gazebo model")
            if "verify_gazebo_model_name" in radio and (
                    not isinstance(radio["verify_gazebo_model_name"], str)
                    or not radio["verify_gazebo_model_name"]):
                raise ContractError("fixed model verification requires an explicit model name")
            installation = radio.get("installation", {})
            floor_z = _finite_number(installation.get("floor_world_z_m"),
                                     radio_id + ".floor_world_z_m")
            height = _finite_number(installation.get("height_above_floor_m"),
                                    radio_id + ".height_above_floor_m")
            if height <= 0.0 or abs(position[2] - floor_z - height) > 1e-6:
                raise ContractError("fixed radio world-z/floor-height mismatch")
        else:
            if not isinstance(radio.get("model_name"), str) or not radio["model_name"]:
                raise ContractError("mobile radio requires a Gazebo model_name")
            if "fixed_position" in radio:
                raise ContractError("mobile radio must use its live Gazebo pose")
            _vector(radio.get("base_to_antenna_xyz"), 3,
                    radio_id + ".base_to_antenna_xyz")
            _vector(radio.get("base_to_antenna_rpy"), 3,
                    radio_id + ".base_to_antenna_rpy")
    return radio_ids, tuple(fixed_ids), tuple(mobile_ids), source_types


def verify_fixed_models(config, fixed_radio_ids, message):
    """Compare actual fixed model state to config; never substitute model truth.

    Legacy fixed bases have no Gazebo model and retain their old behavior.
    Explicit verification uses a tight numerical tolerance, not a mobility
    estimate, and checks full orientation (including yaw) modulo quaternion sign.
    """
    for radio_id in fixed_radio_ids:
        radio = config['radios'][radio_id]
        model_name = radio.get('verify_gazebo_model_name')
        if not model_name:
            continue
        matches = [i for i, name in enumerate(message.name) if name == model_name]
        if not matches:
            raise FixedModelMissingError('fixed model missing: ' + model_name)
        if len(matches) != 1 or matches[0] >= len(message.pose):
            raise ContractError('fixed model is duplicated or has no pose: ' + model_name)
        pose = message.pose[matches[0]]
        xyz = _vector([pose.position.x, pose.position.y, pose.position.z], 3, 'fixed model position')
        q = normalize_quaternion([pose.orientation.x, pose.orientation.y,
                                  pose.orientation.z, pose.orientation.w])
        yaw, pitch, roll = radio['fixed_orientation_sionna']
        expected_q = quaternion_from_rpy(roll, pitch, yaw)
        cosine = min(1., abs(sum(a * b for a, b in zip(q, expected_q))))
        if (any(abs(a - b) > 1e-4 for a, b in zip(xyz, radio['fixed_position']))
                or 2. * math.acos(cosine) > 1e-4):
            raise ContractError('fixed model pose differs from installation: ' + model_name)
    return True


class FixedSourceModelGuard(object):
    """Sticky runtime source contract; loss after first verification is fatal."""
    def __init__(self, config, fixed_radio_ids):
        self.config, self.fixed_radio_ids = config, fixed_radio_ids
        self.verified = not any(config['radios'][key].get('verify_gazebo_model_name')
                                for key in fixed_radio_ids)
        self.failed = False
        self.detail = ''

    def observe(self, message):
        if self.failed:
            return False
        try:
            verify_fixed_models(self.config, self.fixed_radio_ids, message)
        except ContractError as error:
            self.detail = str(error)
            if not isinstance(error, FixedModelMissingError) or self.verified:
                self.failed = True
            return False
        self.verified = True
        self.detail = ''
        return True

    @property
    def status(self):
        if self.failed:
            return 'FIXED_SOURCE_CONTRACT_FAILED'
        return 'VERIFIED' if self.verified else 'WAITING_FOR_FIXED_SOURCE_MODEL'


def radios_from_model_states(config, radio_ids, fixed_radio_ids, message):
    """Take both mobile endpoints from the same actual ModelStates callback.

    This function also permits explicitly labeled synthetic fixtures in unit
    tests; production never substitutes configured spawn coordinates for poses.
    """
    verify_fixed_models(config, fixed_radio_ids, message)
    indices = {name: index for index, name in enumerate(message.name)}
    missing = [config["radios"][radio_id]["model_name"]
               for radio_id in radio_ids if radio_id not in fixed_radio_ids
               and config["radios"][radio_id]["model_name"] not in indices]
    if missing:
        raise ContractError("missing Gazebo models: " + ",".join(missing))
    result = []
    for radio_id in radio_ids:
        radio = config["radios"][radio_id]
        if radio_id in fixed_radio_ids:
            position = list(radio["fixed_position"])
            orientation = list(radio["fixed_orientation_sionna"])
        else:
            pose = message.pose[indices[radio["model_name"]]]
            position, orientation = antenna_pose(
                [pose.position.x, pose.position.y, pose.position.z],
                [pose.orientation.x, pose.orientation.y,
                 pose.orientation.z, pose.orientation.w],
                radio["base_to_antenna_xyz"], radio["base_to_antenna_rpy"])
        result.append({"id": radio_id, "position": position,
                       "orientation": orientation,
                       "tx_power_dbm": float(radio["tx_power_dbm"])})
    return result


def validate_snapshot(snapshot, radio_ids=RADIO_IDS, bounds=None,
                      margin=0.0, max_ipc_bytes=None):
    if not isinstance(snapshot, dict):
        raise ContractError("snapshot must be an object")
    if snapshot.get("type") != "snapshot":
        raise ContractError("snapshot type is invalid")
    if snapshot.get("protocol_version") != PROTOCOL_VERSION:
        raise ContractError("snapshot protocol version is invalid")
    _positive_integer(snapshot.get("run_id"), "run_id")
    _positive_integer(snapshot.get("snapshot_id"), "snapshot_id")
    _positive_integer(snapshot.get("capture_wall_monotonic_ns"),
                      "capture_wall_monotonic_ns")
    source_stamp = _finite_number(snapshot.get("source_stamp_sec"),
                                  "source_stamp_sec")
    if source_stamp < 0.0:
        raise ContractError("source_stamp_sec must not be negative")
    radios = snapshot.get("radios")
    if not isinstance(radios, list) or len(radios) != len(radio_ids):
        raise ContractError("snapshot must contain every radio exactly once")
    found = set()
    minimum = maximum = None
    if bounds is not None:
        minimum = _vector(list(bounds[0]), 3, "bounds.minimum")
        maximum = _vector(list(bounds[1]), 3, "bounds.maximum")
        margin = _finite_number(margin, "bounds.margin")
        if margin < 0.0:
            raise ContractError("bounds margin must not be negative")
    for index, radio in enumerate(radios):
        if not isinstance(radio, dict):
            raise ContractError("radio[{}] must be an object".format(index))
        radio_id = radio.get("id")
        if radio_id not in radio_ids or radio_id in found:
            raise ContractError("radio identifiers are missing or duplicated")
        found.add(radio_id)
        position = _vector(radio.get("position"), 3,
                           "radio.{}.position".format(radio_id))
        _vector(radio.get("orientation"), 3,
                "radio.{}.orientation".format(radio_id))
        _finite_number(radio.get("tx_power_dbm"),
                       "radio.{}.tx_power_dbm".format(radio_id))
        if minimum is not None and any(
                position[axis] < minimum[axis] - margin
                or position[axis] > maximum[axis] + margin
                for axis in range(3)):
            raise ContractError("radio {} is outside scene bounds".format(
                radio_id))
    if found != set(radio_ids):
        raise ContractError("snapshot radio identifiers do not match config")
    if max_ipc_bytes is not None and encoded_size(snapshot) > max_ipc_bytes:
        raise ContractError("snapshot exceeds maximum IPC size")
    return snapshot


class LatestSnapshotBuffer(object):
    """One-slot, thread-safe latest-value buffer with overwrite accounting."""

    def __init__(self):
        self._lock = threading.Lock()
        self._value = None

    def put(self, value):
        with self._lock:
            replaced = self._value is not None
            self._value = value
            return replaced

    def pop(self):
        with self._lock:
            value = self._value
            self._value = None
            return value

    def clear(self):
        with self._lock:
            had_value = self._value is not None
            self._value = None
            return had_value

    def has_value(self):
        with self._lock:
            return self._value is not None


class SimulationClockGuard(object):
    """Detect advancing, paused/repeated, and reset simulation timestamps."""

    def __init__(self):
        self.run_id = 1
        self.last_stamp_ns = None

    def observe(self, stamp_ns):
        stamp_ns = _positive_integer(stamp_ns, "stamp_ns", allow_zero=True)
        if self.last_stamp_ns is None:
            self.last_stamp_ns = stamp_ns
            return "FIRST", self.run_id
        if stamp_ns == self.last_stamp_ns:
            return "REPEAT", self.run_id
        if stamp_ns < self.last_stamp_ns:
            self.run_id += 1
            self.last_stamp_ns = stamp_ns
            return "RESET", self.run_id
        self.last_stamp_ns = stamp_ns
        return "ADVANCE", self.run_id
