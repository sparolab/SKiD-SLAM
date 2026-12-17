#!/usr/bin/env python3
"""Heading/start/stop regression in Gazebo using the actual merged drone inertia.

This is an actuator component test. Sensor elements are omitted to isolate
physics and control; their fixed-link mass/inertia/collisions are retained.
ModelStates is recorded for evaluation only, never used to command the robot.
Only processes carrying this unique output directory's marker are stopped.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rospkg
import rospy
from gazebo_msgs.msg import ModelStates
from hexplore_aerial_control.msg import BodyCommand

REPO = Path(__file__).resolve().parents[4]  # ros1/
sys.path.insert(0, str(REPO / "tools/scene_runs"))
import runtime_guard


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--ros-port", type=int, default=15431)
    parser.add_argument("--display", default=":98")
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_MASTER_URI=f"http://127.0.0.1:{args.ros_port}",
                      GAZEBO_MASTER_URI=f"http://127.0.0.1:{args.ros_port+1}",
                      ROS_IP="127.0.0.1", DISPLAY=args.display,
                      ROS_LOG_DIR=str(out/"ros_logs"))
    runtime_guard.check_ports([args.ros_port, args.ros_port+1])
    assert runtime_guard.display_ready(), "Existing display required"
    urdf = subprocess.check_output([
        "rosrun", "xacro", "xacro", str(REPO/"robot/hexplore_hardware/urdf/drone.urdf.xacro"),
        "sensor_namespace:=robot3", "scout_wheels:=false", "lidar_type:=mid360",
        "aerial_mode:=true", "enable_lio_imu:=true"], text=True)
    (out/"drone.urdf").write_text(urdf)
    model = ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", str(out/"drone.urdf")], text=True)).find("model")
    packages = rospkg.RosPack()
    for parent in list(model.iter()):
        for child in list(parent):
            if child.tag == "sensor" or (child.tag == "plugin" and "hexplore_aerial_actuator" not in child.get("filename", "")):
                parent.remove(child)
    for element in model.iter():
        if element.text and element.text.strip().startswith("package://"):
            package, suffix = element.text.strip()[10:].split("/", 1)
            element.text = str(Path(packages.get_path(package))/suffix)
    sdf = ET.fromstring('<sdf version="1.6"><world name="attitude_regression"><gravity>0 0 -9.81</gravity><physics name="ode" type="ode"><max_step_size>0.002</max_step_size><real_time_update_rate>500</real_time_update_rate><ode><solver><iters>60</iters></solver></ode></physics></world></sdf>')
    headings = [0, 90, -90, 180, -161.87]
    names = [f"attitude{i}" for i in range(len(headings))]
    for i, (name, heading) in enumerate(zip(names, headings)):
        robot = copy.deepcopy(model)
        robot.set("name", name)
        pose = robot.find("pose")
        if pose is None:
            pose = ET.SubElement(robot, "pose")
        pose.text = f"{i*10} 0 2 .06 -.04 {math.radians(heading)}"
        actuator = next(p for p in robot.findall("plugin") if "hexplore_aerial_actuator" in p.get("filename", ""))
        actuator.find("robotNamespace").text = name
        actuator.find("bodyFrame").text = name+"/drone_body"
        sdf.find("world").append(robot)
    ET.ElementTree(sdf).write(out/"fixture.world", encoding="unicode")
    processes, logs, records, phases = [], [], {name: [] for name in names}, []

    def start(command, name):
        log = (out/(name+".log")).open("w")
        logs.append(log)
        process = subprocess.Popen(command, env=dict(os.environ, HEX_SCENE_RUN_ID=str(out)),
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def receive(msg):
        for name in names:
            if name not in msg.name:
                continue
            i = msg.name.index(name)
            p, t = msg.pose[i], msg.twist[i]
            records[name].append([rospy.Time.now().to_sec(), p.position.x, p.position.y, p.position.z,
                                  t.linear.x, t.linear.y, t.linear.z, p.orientation.x, p.orientation.y,
                                  p.orientation.z, p.orientation.w, t.angular.x, t.angular.y, t.angular.z])

    def save():
        for name, data in records.items():
            np.savetxt(out/(name+".csv"), np.asarray(data), delimiter=",",
                       header="time,x,y,z,vx,vy,vz,qx,qy,qz,qw,wx,wy,wz", comments="")
        (out/"phases.json").write_text(json.dumps(phases, indent=2)+"\n")

    try:
        master = start(["roscore", "-p", str(args.ros_port)], "roscore")
        deadline = time.monotonic()+20
        while not runtime_guard.master_ready(os.environ["ROS_MASTER_URI"]):
            assert master.poll() is None and time.monotonic() < deadline
            time.sleep(.1)
        rospy.set_param("/use_sim_time", True)
        rospy.init_node("attitude_regression", disable_signals=True)
        rospy.Subscriber("/gazebo/model_states", ModelStates, receive, queue_size=100)
        publishers = [rospy.Publisher(f"/{name}/aerial/body_command", BodyCommand, queue_size=1) for name in names]
        gz = start(["/opt/ros/noetic/lib/gazebo_ros/gzserver", "--verbose", str(out/"fixture.world")], "gazebo")
        deadline = time.monotonic()+45
        while any(not records[n] for n in names) or any(not p.get_num_connections() for p in publishers):
            assert gz.poll() is None and time.monotonic() < deadline, "Actuator startup timeout"
            time.sleep(.05)
        for phase, duration in [("initial_hover", 2), ("forward", 4), ("stop", 2),
                                ("turn_and_translate", 6), ("stop_after_turn", 2),
                                ("reverse", 4), ("stale_hover", 3)]:
            stamp = rospy.Time.now().to_sec()
            phases.append(dict(name=phase, start=stamp, duration=duration))
            deadline = time.monotonic()+45
            while rospy.Time.now().to_sec()-stamp < duration:
                assert gz.poll() is None and time.monotonic() < deadline, "Simulation stalled"
                t = rospy.Time.now().to_sec()-stamp
                if phase not in ("initial_hover", "stale_hover"):
                    speed, accel, rate, yaw_accel = 0., 0., 0., 0.
                    if phase in ("forward", "reverse", "turn_and_translate"):
                        sign = -1 if phase == "reverse" else 1
                        speed = sign*.3*math.sin(math.pi*t/duration)**2
                        accel = sign*.3*math.pi/duration*math.sin(2*math.pi*t/duration)
                    if phase == "turn_and_translate":
                        rate = .4*math.sin(math.pi*t/duration)**2
                        yaw_accel = .4*math.pi/duration*math.sin(2*math.pi*t/duration)
                    for name, publisher in zip(names, publishers):
                        command = BodyCommand()
                        command.header.stamp = rospy.Time.now()
                        command.header.frame_id = name+"/drone_body"
                        command.velocity.x, command.acceleration.x = speed, accel
                        command.yaw_rate, command.yaw_acceleration = rate, yaw_accel
                        publisher.publish(command)
                time.sleep(.005)
        save()
        result = dict(component_test=True, sensors_disabled_for_component_test=True, headings=[])
        for name, heading in zip(names, headings):
            a = np.asarray(records[name])
            a = a[a[:, 0] > phases[0]["start"]+1.5]
            x, y, z, w = a[:, 7:11].T
            roll = np.degrees(np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
            pitch = np.degrees(np.arcsin(np.clip(2*(w*y-z*x), -1, 1)))
            settled = a[a[:, 0] > phases[-1]["start"]+1.5]
            item = dict(initial_heading_deg=heading, max_roll_deg=float(np.max(np.abs(roll))),
                        max_pitch_deg=float(np.max(np.abs(pitch))),
                        max_height_error_m=float(np.max(np.abs(a[:, 3]-2))),
                        settled_speed_mps=float(np.max(np.linalg.norm(settled[:, 4:7], axis=1))),
                        settled_drift_m=float(np.linalg.norm(np.ptp(settled[:, 1:4], axis=0))))
            item["passed"] = (max(item["max_roll_deg"], item["max_pitch_deg"]) < 2 and
                              item["max_height_error_m"] < .08 and item["settled_speed_mps"] < .03 and
                              item["settled_drift_m"] < .03)
            result["headings"].append(item)
        result["status"] = "PASS" if all(x["passed"] for x in result["headings"]) else "FAIL"
        (out/"result.json").write_text(json.dumps(result, indent=2)+"\n")
        print(json.dumps(result, indent=2), flush=True)
        assert result["status"] == "PASS"
    finally:
        save()
        rospy.signal_shutdown("component test finished")
        for process in reversed(processes):
            runtime_guard.stop_run(str(out), process.pid, grace=5)
            process.wait(timeout=5)
        for log in logs:
            log.close()


if __name__ == "__main__":
    main()
