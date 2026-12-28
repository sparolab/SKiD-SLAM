#!/usr/bin/env python3
"""Distance-only/Sionna RT worker with bounded newline JSON on stdin/stdout.

The distance-only branch uses the standard library and never loads RF geometry.
Legacy standalone RT validation requests retain their original default.
"""

import argparse
import importlib.metadata
import json
import math
import os
from pathlib import Path
import resource
import sys
import time
import traceback


def emit(value, maximum_bytes):
    payload = json.dumps(value, allow_nan=False, separators=(",", ":"),
                         sort_keys=True) + "\n"
    if len(payload.encode("utf-8")) > maximum_bytes:
        raise RuntimeError("worker response exceeds maximum IPC size")
    sys.stdout.write(payload)
    sys.stdout.flush()


def read_object(maximum_bytes):
    line = sys.stdin.buffer.readline(maximum_bytes + 1)
    if not line:
        return None
    if len(line) > maximum_bytes or not line.endswith(b"\n"):
        raise ValueError("input line exceeds maximum IPC size")
    value = json.loads(line.decode("utf-8"))
    if not isinstance(value, dict):
        raise ValueError("IPC message must be an object")
    return value


def finite_vector(value, count, name):
    if not isinstance(value, list) or len(value) != count:
        raise ValueError("{} must contain {} values".format(name, count))
    result = [float(item) for item in value]
    if not all(math.isfinite(item) for item in result):
        raise ValueError("{} must be finite".format(name))
    return result


def validate_init(value):
    if value.get("type") != "init" or value.get("protocol_version") != 1:
        raise ValueError("invalid init message")
    model = value.setdefault("propagation_model", "sionna_rt")
    if model not in ("distance_only", "sionna_rt"):
        raise ValueError("unsupported propagation_model")
    required_strings = ("scene_id", "config_id", "backend")
    if model == "sionna_rt":
        required_strings += ("scene_path", "antenna_pattern", "polarization")
    for key in required_strings:
        if not isinstance(value.get(key), str) or not value[key]:
            raise ValueError("{} is required".format(key))
    radios = value.get("radio_ids")
    if not isinstance(radios, list) or len(radios) < 2 \
            or len(set(radios)) != len(radios) \
            or not all(isinstance(item, str) and item for item in radios):
        raise ValueError("radio_ids are invalid")
    explicit_source_types = "radio_source_types" in value
    source_types = value.get("radio_source_types", {
        radio_id: "fixed_anchor" if radio_id == "base" else "moving_peer"
        for radio_id in radios})
    if (not isinstance(source_types, dict) or set(source_types) != set(radios)
            or any(kind not in ("fixed_anchor", "moving_peer")
                   for kind in source_types.values())):
        raise ValueError("radio_source_types are invalid")
    value["radio_source_types"] = source_types
    fixed_radios = value.get("fixed_radios", {})
    if not isinstance(fixed_radios, dict) or not set(fixed_radios).issubset(radios):
        raise ValueError("fixed_radios are invalid")
    if explicit_source_types and set(fixed_radios) != {
            radio_id for radio_id, kind in source_types.items() if kind == "fixed_anchor"}:
        raise ValueError("every explicitly fixed transmitter requires a fixed installation")
    for radio_id, radio in fixed_radios.items():
        if source_types[radio_id] != "fixed_anchor":
            raise ValueError("fixed installation must declare fixed_anchor")
        finite_vector(radio.get("position"), 3, "fixed position")
        finite_vector(radio.get("orientation"), 3, "fixed orientation")
        if not math.isfinite(float(radio.get("tx_power_dbm", float("nan")))):
            raise ValueError("fixed tx power is not finite")
    value["fixed_radios"] = fixed_radios
    frequency_hz = float(value.get("frequency_hz", 0.0))
    if not math.isfinite(frequency_hz) or frequency_hz <= 0.0:
        raise ValueError("frequency_hz must be positive")
    if model == "distance_only":
        if value["backend"] != "distance_only":
            raise ValueError("distance-only backend must be labeled distance_only")
        minimum = float(value.setdefault("distance_min_m", 1.0))
        if not math.isfinite(minimum) or minimum <= 0.0:
            raise ValueError("distance_min_m must be positive")
    else:
        if not Path(value["scene_path"]).is_file():
            raise ValueError("scene file does not exist")
        if not isinstance(value.get("solver"), dict):
            raise ValueError("solver config is required")
    return value


def versions():
    return {
        "sionna_version": importlib.metadata.version("sionna-rt"),
        "mitsuba_version": importlib.metadata.version("mitsuba"),
        "drjit_version": importlib.metadata.version("drjit"),
    }


def error_links(radio_ids, status, detail):
    return [{
        "tx_id": tx_id,
        "rx_id": rx_id,
        "path_count": 0,
        "path_gain_linear": None,
        "path_gain_db": None,
        "simulated_rx_power_dbm": None,
        "status": status,
        "detail": detail,
    } for tx_id in radio_ids for rx_id in radio_ids if tx_id != rx_id]


def distance_only_links(radio_ids, by_id, frequency_hz, minimum_distance_m):
    """Isotropic free-space gain at the 3D antenna distance, capped near zero.

    d_eff = max(distance, minimum_distance_m), default minimum 1 metre.
    Gain = min(1, (c / (4*pi*f*d_eff))**2). No mesh, orientation, polarization,
    shadowing, reflection, transmission, random fading or receiver cutoff.
    path_count=1 denotes one analytic link, not a ray-traced visible path.
    """
    reference_db = 20.0 * (math.log10(299792458.0)
                           - math.log10(4.0 * math.pi)
                           - math.log10(float(frequency_hz)))
    links = []
    for tx_id in radio_ids:
        for rx_id in radio_ids:
            if tx_id == rx_id:
                continue
            tx, rx = by_id[tx_id], by_id[rx_id]
            distance = math.hypot(*(float(a) - float(b) for a, b in
                                    zip(tx["position"], rx["position"])))
            gain_db = min(0.0, reference_db - 20.0 * math.log10(
                max(distance, float(minimum_distance_m))))
            links.append({
                "tx_id": tx_id, "rx_id": rx_id, "path_count": 1,
                "path_gain_linear": 10.0 ** (gain_db / 10.0),
                "path_gain_db": gain_db,
                "simulated_rx_power_dbm": float(tx["tx_power_dbm"]) + gain_db,
                "status": "VALID", "detail": "distance_only_fspl",
            })
    return links


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--max-ipc-bytes", type=int, default=65536)
    args = parser.parse_args()
    if args.max_ipc_bytes < 1024:
        parser.error("--max-ipc-bytes is too small")
    try:
        init = validate_init(read_object(args.max_ipc_bytes))
        distance_only = init["propagation_model"] == "distance_only"
        load_start_ns = time.monotonic_ns()
        radio_ids = list(init["radio_ids"])
        if distance_only:
            version_fields = {"sionna_version": "", "mitsuba_version": "",
                              "drjit_version": ""}
        else:
            import mitsuba as mi
            mi.set_variant(init["backend"])
            if os.environ.get("SKID_SIONNA_THREADS"):
                import drjit as dr
                dr.set_thread_count(int(os.environ["SKID_SIONNA_THREADS"]))
            import numpy as np
            from sionna.rt import (PathSolver, PlanarArray, Receiver,
                                   Transmitter, load_scene)

            scene = load_scene(init["scene_path"])
            scene.frequency = float(init["frequency_hz"])
            scene.tx_array = PlanarArray(
                num_rows=1, num_cols=1, pattern=init["antenna_pattern"],
                polarization=init["polarization"])
            scene.rx_array = PlanarArray(
                num_rows=1, num_cols=1, pattern=init["antenna_pattern"],
                polarization=init["polarization"])
            for radio_id in radio_ids:
                installation = init["fixed_radios"].get(radio_id, {})
                position = installation.get("position", [0.0, 0.0, 1.0])
                orientation = installation.get("orientation", [0.0, 0.0, 0.0])
                scene.add(Transmitter(name="tx-" + radio_id,
                                      position=position, orientation=orientation,
                                      power_dbm=installation.get("tx_power_dbm", 0.0)))
                scene.add(Receiver(name="rx-" + radio_id,
                                   position=position, orientation=orientation))
            solver_config = init["solver"]
            solver = PathSolver(deterministic=bool(
                solver_config.get("deterministic", True)))
            version_fields = versions()
        ready = {
            "type": "ready",
            "protocol_version": 1,
            "backend": init["backend"],
            "propagation_model": init["propagation_model"],
            "frequency_hz": float(init["frequency_hz"]),
            "distance_min_m": float(init["distance_min_m"]) if distance_only else None,
            "scene_id": init["scene_id"],
            "config_id": init["config_id"],
            # Infrastructure diagnostics prove actual instantiated devices;
            # physical positions remain private init/snapshot inputs.
            "scene_transmitter_names": [] if distance_only else list(scene.transmitters),
            "scene_receiver_names": [] if distance_only else list(scene.receivers),
            "radio_source_types": dict(init["radio_source_types"]),
            "scene_load_duration_s": (
                time.monotonic_ns() - load_start_ns) / 1e9,
            "worker_pid": os.getpid(),
            "worker_max_rss_bytes": resource.getrusage(
                resource.RUSAGE_SELF).ru_maxrss * 1024,
        }
        ready.update(version_fields)
        emit(ready, args.max_ipc_bytes)
    except Exception as error:
        emit({"type": "init_error", "detail": str(error)},
             args.max_ipc_bytes)
        traceback.print_exc(file=sys.stderr)
        return 2

    while True:
        request = None
        try:
            request = read_object(args.max_ipc_bytes)
            if request is None or request.get("type") == "shutdown":
                return 0
            if request.get("type") != "snapshot" \
                    or request.get("protocol_version") != 1:
                raise ValueError("invalid snapshot message")
            run_id = int(request["run_id"])
            snapshot_id = int(request["snapshot_id"])
            source_stamp_sec = float(request["source_stamp_sec"])
            capture_ns = int(request["capture_wall_monotonic_ns"])
            radios = request.get("radios")
            if not isinstance(radios, list) or len(radios) != len(radio_ids):
                raise ValueError("snapshot radio count is invalid")
            by_id = {radio["id"]: radio for radio in radios}
            if set(by_id) != set(radio_ids):
                raise ValueError("snapshot radio identifiers are invalid")
            start_ns = time.monotonic_ns()
            age_at_start = (start_ns - capture_ns) / 1e9
            max_snapshot_age_s = float(init["max_snapshot_age_s"])
            if age_at_start > max_snapshot_age_s:
                links = error_links(radio_ids, "STALE_INPUT",
                                    "snapshot exceeded worker age limit")
            else:
                for radio_id in radio_ids:
                    radio = by_id[radio_id]
                    position = finite_vector(radio["position"], 3, "position")
                    orientation = finite_vector(
                        radio["orientation"], 3, "orientation")
                    power = float(radio["tx_power_dbm"])
                    if not math.isfinite(power):
                        raise ValueError("tx power is not finite")
                    fixed = init["fixed_radios"].get(radio_id)
                    if fixed and (position != fixed["position"]
                                  or orientation != fixed["orientation"]
                                  or power != float(fixed["tx_power_dbm"])):
                        raise ValueError("fixed radio installation changed: " + radio_id)
                    if not distance_only:
                        scene.get("tx-" + radio_id).position = position
                        scene.get("tx-" + radio_id).orientation = orientation
                        scene.get("tx-" + radio_id).power_dbm = power
                        scene.get("rx-" + radio_id).position = position
                        scene.get("rx-" + radio_id).orientation = orientation
                test_delay = float(request.get("test_delay_s", 0.0))
                if test_delay:
                    if not init.get("enable_test_controls", False):
                        raise ValueError("test controls are disabled")
                    if test_delay < 0.0 or test_delay > 10.0:
                        raise ValueError("test delay is out of range")
                    time.sleep(test_delay)
                if distance_only:
                    links = distance_only_links(radio_ids, by_id,
                                                init["frequency_hz"],
                                                init["distance_min_m"])
                else:
                    paths = solver(
                        scene,
                        max_depth=int(solver_config["max_depth"]),
                        max_num_paths_per_src=int(
                            solver_config["max_num_paths_per_src"]),
                        samples_per_src=int(solver_config["samples_per_src"]),
                        synthetic_array=bool(solver_config["synthetic_array"]),
                        los=bool(solver_config["los"]),
                        specular_reflection=bool(
                            solver_config["specular_reflection"]),
                        diffuse_reflection=bool(
                            solver_config["diffuse_reflection"]),
                        refraction=bool(solver_config["refraction"]),
                        diffraction=bool(solver_config["diffraction"]),
                        edge_diffraction=bool(solver_config["edge_diffraction"]),
                        seed=42,
                    )
                    mi.Thread.wait_for_tasks()
                    coefficient_real = np.asarray(paths.a[0])
                    coefficient_imag = np.asarray(paths.a[1])
                    valid = np.asarray(paths.valid, dtype=bool).reshape(
                        len(radio_ids), len(radio_ids), -1)
                    coefficient_real = coefficient_real.reshape(
                        len(radio_ids), 1, len(radio_ids), 1, -1)
                    coefficient_imag = coefficient_imag.reshape(
                        len(radio_ids), 1, len(radio_ids), 1, -1)
                    links = []
                    for tx_index, tx_id in enumerate(radio_ids):
                        for rx_index, rx_id in enumerate(radio_ids):
                            if tx_id == rx_id:
                                continue
                            mask = valid[rx_index, tx_index, :]
                            path_count = int(np.count_nonzero(mask))
                            if path_count == 0:
                                links.append({
                                    "tx_id": tx_id, "rx_id": rx_id,
                                    "path_count": 0,
                                    "path_gain_linear": None,
                                    "path_gain_db": None,
                                    "simulated_rx_power_dbm": None,
                                    "status": "NO_PATH",
                                    "detail": "Sionna returned no valid path",
                                })
                                continue
                            real = coefficient_real[
                                rx_index, 0, tx_index, 0, :][mask]
                            imag = coefficient_imag[
                                rx_index, 0, tx_index, 0, :][mask]
                            # Sionna's unitless absolute channel coefficients are
                            # deliberately not normalized to unit energy.
                            path_gain = float(np.sum(real * real + imag * imag))
                            if not math.isfinite(path_gain) or path_gain <= 0.0:
                                links.append({
                                    "tx_id": tx_id, "rx_id": rx_id,
                                    "path_count": path_count,
                                    "path_gain_linear": None,
                                    "path_gain_db": None,
                                    "simulated_rx_power_dbm": None,
                                    "status": "COMPUTE_ERROR",
                                    "detail": "path gain is non-finite or non-positive",
                                })
                                continue
                            gain_db = 10.0 * math.log10(path_gain)
                            links.append({
                                "tx_id": tx_id, "rx_id": rx_id,
                                "path_count": path_count,
                                "path_gain_linear": path_gain,
                                "path_gain_db": gain_db,
                                "simulated_rx_power_dbm": (
                                    float(by_id[tx_id]["tx_power_dbm"]) + gain_db),
                                "status": "VALID", "detail": "",
                            })
            for link in links:
                link["tx_source_type"] = init["radio_source_types"][link["tx_id"]]
            end_ns = time.monotonic_ns()
            result = {
                "type": "result", "protocol_version": 1,
                "run_id": run_id, "snapshot_id": snapshot_id,
                "source_stamp_sec": source_stamp_sec,
                "capture_wall_monotonic_ns": capture_ns,
                "compute_start_monotonic_ns": start_ns,
                "compute_end_monotonic_ns": end_ns,
                "compute_duration_s": (end_ns - start_ns) / 1e9,
                "observation_age_s": (end_ns - capture_ns) / 1e9,
                "links": links,
                "backend": init["backend"],
                "scene_id": init["scene_id"],
                "config_id": init["config_id"],
                "worker_max_rss_bytes": resource.getrusage(
                    resource.RUSAGE_SELF).ru_maxrss * 1024,
            }
            result.update(version_fields)
            emit(result, args.max_ipc_bytes)
        except KeyboardInterrupt:
            return 0
        except Exception as error:
            traceback.print_exc(file=sys.stderr)
            response = {
                "type": "snapshot_error",
                "run_id": request.get("run_id", 0) if request else 0,
                "snapshot_id": request.get("snapshot_id", 0) if request else 0,
                "detail": str(error),
            }
            try:
                emit(response, args.max_ipc_bytes)
            except Exception:
                return 3


if __name__ == "__main__":
    sys.exit(main())
