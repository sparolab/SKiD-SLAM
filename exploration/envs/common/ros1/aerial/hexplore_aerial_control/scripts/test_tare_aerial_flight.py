#!/usr/bin/env python3
"""Run one real single-drone TARE exploration flight with LiDAR-observed maps.

The launcher never publishes a waypoint. User-selected GT odometry is explicit;
ground and occupancy always come from actual LiDAR measurements, never world
geometry. The separate Gazebo recorder is for offline evaluation. Starts private
ROS/Gazebo masters and stops only processes bearing its unique run ID.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool, String, Int8
from trajectory_msgs.msg import MultiDOFJointTrajectory
from hexplore_aerial_navigation.msg import AerialStatus
from hexplore_aerial_control.msg import BodyCommand

REPO = Path(__file__).resolve().parents[4]  # ros1/
MIN_AGL = float(os.environ.get("HEX_DRONE_MIN_AGL", "0.8"))
MAX_AGL = float(os.environ.get("HEX_DRONE_MAX_AGL", "5.0"))
sys.path.insert(0, str(REPO / "tools/scene_runs"))
import runtime_guard


def data(message):
    if isinstance(message, (rospy.Time, rospy.Duration)):
        return message.to_sec()
    if isinstance(message, float):
        return message if math.isfinite(message) else None
    if isinstance(message, (str, int, bool)) or message is None:
        return message
    if isinstance(message, (list, tuple)):
        return [data(item) for item in message]
    if hasattr(message, "__slots__"):
        return {key: data(getattr(message,key)) for key in message.__slots__}
    return str(message)


def offline_world_to_map(records):
    """Initial pose alignment for evaluation only, including nonzero spawn yaw."""
    body=next(r for r in records if r["topic"]=="body_odometry")
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    nearest=min(truth,key=lambda r:abs(r["stamp"]-body["stamp"]))
    def rotation(q):
        q=np.asarray(q,dtype=float);q/=np.linalg.norm(q);x,y,z,w=q
        return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                         [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                         [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    pose=body["data"]["pose"]["pose"]
    r=rotation([pose["orientation"][k] for k in ("x","y","z","w")]) @ rotation(nearest["data"]["quaternion"]).T
    t=np.array([v["stamp"] for v in truth]);p=np.array([v["data"]["position"] for v in truth])
    world=np.array([np.interp(body["stamp"],t,p[:,i]) for i in range(3)])
    offset=np.array([pose["position"][k] for k in ("x","y","z")])-r@world
    return r,offset


def make_plots(output, records, clouds, fixture="room", lio_backend="gt"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # registers projection on Noetic's matplotlib
    def position(d):
        p=d["pose"]["pose"]["position"]
        return [p["x"],p["y"],p["z"]]
    body=np.array([position(r["data"]) for r in records if r["topic"]=="body_odometry"])
    if not len(body):
        return
    fig=plt.figure(figsize=(11,7)); axis=fig.add_subplot(111,projection="3d")
    occupied=clouds.get("occupied",np.empty((0,3)))
    if len(occupied):
        step=max(1,len(occupied)//12000)
        axis.scatter(*occupied[::step,:3].T,c=occupied[::step,2],cmap="Greys",s=1,alpha=.15,label="Observed occupied voxels")
    ground_cloud=clouds.get("ground",np.empty((0,3)))
    if len(ground_cloud):
        step=max(1,len(ground_cloud)//5000)
        axis.scatter(*ground_cloud[::step,:3].T,c="seagreen",s=5,alpha=.5,label="LiDAR-derived ground patches")
    plans=[r for r in records if r["topic"]=="planned_trajectory"]
    for i,record in enumerate(plans[::max(1,len(plans)//12)]):
        points=np.array([[p["pose"]["position"][k] for k in ("x","y","z")] for p in record["data"]["poses"]])
        if len(points):
            axis.plot(*points.T,c="darkorange",alpha=.45,label="FUEL trajectory" if i==0 else None)
    pose_label="GT-derived body trajectory" if lio_backend=="gt" else "KISS estimated body trajectory"
    axis.plot(*body.T,c="royalblue",linewidth=2,label=pose_label)
    gt=np.array([r["data"]["position"] for r in records if r["topic"]=="gazebo_evaluation_only"])
    if len(gt):
        # Offline display alignment only. Never supplied to mapper/controller.
        rotation,translation=offline_world_to_map(records)
        gt=gt@rotation.T+translation
        axis.plot(*gt.T,c="black",linewidth=1,linestyle="--",label="Gazebo trajectory (offline alignment)")
    goals=np.array([[r["data"]["point"][k] for k in ("x","y","z")] for r in records if r["topic"]=="tare_waypoint"])
    if len(goals):
        goals=np.unique(np.round(goals,2),axis=0)
        axis.scatter(*goals.T,c="crimson",s=20,label="TARE selected goals")
    axis.set(xlabel="local x [m]",ylabel="local y [m]",zlabel="local z [m]",title="Sensor-observed map, TARE goals and real flight")
    axis.legend(loc="upper left",fontsize=8);fig.tight_layout();fig.savefig(output/"flight_3d.png",dpi=170);plt.close(fig)
    statuses=[r for r in records if r["topic"]=="status"]
    if statuses:
        start=statuses[0]["stamp"]
        t=np.array([r["stamp"]-start for r in statuses])
        fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True)
        for key,label in [("ground_height","Observed ground"),("reference_height","Planning reference: ground / current height")]:
            axes[0].plot(t,[r["data"][key] if key=="reference_height" or r["data"]["ground_known"] else np.nan for r in statuses],label=label)
        axes[0].plot(t,[r["data"]["body_position"]["z"] for r in statuses],label="Pose-source body z ("+lio_backend.upper()+")")
        axes[1].plot(t,[r["data"]["agl"] if r["data"]["ground_known"] else np.nan for r in statuses],label="Measured AGL")
        axes[1].plot(t,[r["data"]["nominal_agl"] for r in statuses],"--",label="Nominal AGL")
        axes[1].axhline(1,color="gray",linestyle=":");axes[1].axhline(3,color="gray",linestyle=":")
        first_arrival=True
        for record in records:
            if record["topic"]=="events" and isinstance(record["data"],dict) and record["data"].get("event")=="arrival":
                for axis in axes:
                    axis.axvline(record["stamp"]-start,color="green",alpha=.3,
                        label="Measured arrival" if first_arrival else None)
                first_arrival=False
        unknown=[not r["data"]["ground_known"] for r in statuses]
        first_unknown=True
        for i,is_unknown in enumerate(unknown):
            if is_unknown:
                left=t[i];right=t[i+1] if i+1<len(t) else t[i]+.5
                for axis in axes:
                    axis.axvspan(left,right,color="gray",alpha=.18,label="Ground UNKNOWN" if first_unknown else None)
                first_unknown=False
        axes[0].set_ylabel("local height [m]");axes[1].set(xlabel="simulation seconds",ylabel="AGL [m]")
        for axis in axes:
            axis.legend();axis.grid(alpha=.2)
        fig.tight_layout();fig.savefig(output/"flight_agl.png",dpi=170);plt.close(fig)
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    if truth and fixture!="campus":
        raw=np.array([r["data"]["position"] for r in truth]);t=np.array([r["stamp"] for r in truth])
        start=t[0];t-=start;ramp_start=2. if fixture=="room" else 0.
        ground=np.where(raw[:,0]<=ramp_start,0.,np.where(raw[:,0]>=ramp_start+6.,1.,
            (raw[:,0]-ramp_start-3.)/6.+.4013606+.1/math.cos(math.atan(1./6.))))
        fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True)
        axes[0].plot(t,raw[:,2],label="Gazebo body altitude (offline)")
        axes[0].plot(t,ground,label="Physical fixture ground (offline)")
        axes[0].plot(t,ground+2.,"--",label="Physical ground + nominal 2 m")
        axes[1].plot(t,raw[:,2]-ground,label="Actual AGL, including HOLD / UNKNOWN")
        if statuses:
            axes[1].plot([r["stamp"]-start for r in statuses],
                [r["data"]["agl"] if r["data"]["ground_known"] else np.nan for r in statuses],
                alpha=.65,label="Online estimated AGL")
        axes[1].axhline(MIN_AGL,color="red",linestyle=":",label="Hard AGL bounds %.2f–%.2f m" % (MIN_AGL, MAX_AGL))
        axes[1].axhline(MAX_AGL,color="red",linestyle=":")
        axes[0].set(title="Offline geometry evaluation; online localization: "+lio_backend.upper()+"; ground from measured LiDAR",ylabel="World height [m]")
        axes[1].set(xlabel="Simulation seconds since first pose",ylabel="AGL [m]")
        for axis in axes:axis.legend(fontsize=8);axis.grid(alpha=.2)
        fig.tight_layout();fig.savefig(output/"flight_offline_agl.png",dpi=170);plt.close(fig)
        if fixture in ("slope","barrier","lower_barrier"):
            from matplotlib.patches import Rectangle
            halfwidth=.3 if fixture=="slope" else 2.1
            wall_top=1.75 if fixture=="lower_barrier" else 2.45
            fig,axes=plt.subplots(2,1,figsize=(11,7))
            axes[0].add_patch(Rectangle((3.45,-halfwidth),.3,2*halfwidth,
                color="firebrick",alpha=.3,label="Physical wall (offline geometry)"))
            axes[0].plot(raw[:,0],raw[:,1],color="royalblue",label="Actual body path")
            axes[0].set(xlabel="World x [m]",ylabel="World y [m]",title="Actual passage around / above the physical barrier")
            axes[0].set_aspect("equal",adjustable="datalim")
            axes[1].add_patch(Rectangle((3.45,0),.3,wall_top,color="firebrick",alpha=.3,label="Wall top %.2f m"%wall_top))
            axes[1].plot(raw[:,0],raw[:,2],color="royalblue",label="Actual body altitude")
            axes[1].plot(raw[:,0],raw[:,2]-.27,color="darkorange",label="Conservative body lower envelope")
            axes[1].plot(raw[:,0],ground,color="seagreen",label="Physical ground (offline)")
            axes[1].set(xlabel="World x [m]",ylabel="World z [m]")
            arrival_times=[r["stamp"]-start for r in records if r["topic"]=="events" and
                isinstance(r["data"],dict) and r["data"].get("event")=="arrival"]
            if arrival_times:
                arrival_xyz=np.column_stack([np.interp(arrival_times,t,raw[:,i]) for i in range(3)])
                axes[0].scatter(arrival_xyz[:,0],arrival_xyz[:,1],marker="*",s=55,color="green",label="Measured arrivals")
                axes[1].scatter(arrival_xyz[:,0],arrival_xyz[:,2],marker="*",s=55,color="green",label="Measured arrivals")
            for axis in axes:axis.legend(fontsize=8);axis.grid(alpha=.2)
            fig.tight_layout();fig.savefig(output/"flight_wall_passage.png",dpi=170);plt.close(fig)


def slope_evidence(records,fixture):
    """Offline-only comparison with the physical fixture; never an online input."""
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    body=[r for r in records if r["topic"]=="body_odometry"]
    statuses=[r for r in records if r["topic"]=="status"]
    result={"verified":False,"geometry_used_only_offline":True,"samples":0}
    if fixture=="campus":
        result["reason"]="Campus terrain has no analytic offline ground model in this runner."
        return result
    if not truth or not body:return result
    gt_time=np.array([r["stamp"] for r in truth]);gt=np.array([r["data"]["position"] for r in truth])
    first_body=body[0]["data"]["pose"]["pose"]["position"]["z"]
    z_offset=float(np.interp(body[0]["stamp"],gt_time,gt[:,2])-first_body)
    ramp_start=2. if fixture=="room" else 0.
    samples=[]
    for record in statuses:
        stamp=record["stamp"];s=record["data"]
        if stamp<gt_time[0] or stamp>gt_time[-1]:continue
        actual=np.array([np.interp(stamp,gt_time,gt[:,i]) for i in range(3)])
        # Keep away from the tiny bevel/seam at either end of the finite box.
        if not ramp_start+.15<actual[0]<ramp_start+5.8 or not s["ground_known"]:continue
        physical_ground=(actual[0]-ramp_start-3.)/6.+.4013606+.1/math.cos(math.atan(1./6.))
        measured_ground=s["ground_height"]+z_offset
        samples.append([stamp,actual[0],physical_ground,measured_ground,actual[2]-physical_ground,s["nominal_agl"],s["agl"]])
    if not samples:return result
    a=np.array(samples);ground_error=np.abs(a[:,3]-a[:,2]);agl_error=np.abs(a[:,4]-a[:,5])
    result.update(samples=len(a),begin_stamp=float(a[0,0]),end_stamp=float(a[-1,0]),
        actual_x_range_m=float(np.ptp(a[:,1])),actual_ground_rise_m=float(np.ptp(a[:,2])),
        measured_ground_range_m=float(np.ptp(a[:,3])),ground_error_p95_m=float(np.quantile(ground_error,.95)),
        actual_agl_min_m=float(a[:,4].min()),actual_agl_max_m=float(a[:,4].max()),
        nominal_agl_error_p95_m=float(np.quantile(agl_error,.95)),map_to_world_z_offset_m=z_offset)
    # A fixed initial frame alignment includes later estimator datum drift in
    # absolute ground error. Same-time relative AGL separates that effect.
    result["same_time_agl_error_median_m"]=float(np.median(np.abs(a[:,6]-a[:,4])))
    result["same_time_agl_error_p95_m"]=float(np.quantile(np.abs(a[:,6]-a[:,4]),.95))
    result["nominal_agl_is_preference"]=True
    result["acceptance_metric"]="actual ground rise > 0.25 m, same-time AGL error p95 < 0.20 m, hard actual AGL %.2f..%.2f m" % (MIN_AGL, MAX_AGL)
    result["verified"]=bool(len(a)>=10 and result["actual_ground_rise_m"]>.25 and
        result["same_time_agl_error_p95_m"]<.20 and
        result["actual_agl_min_m"]>=MIN_AGL and result["actual_agl_max_m"]<=MAX_AGL)
    return result


def estimator_and_hold_evidence(records):
    """Offline diagnostic; compares equal measurement times, never controls ROS."""
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    body=[r for r in records if r["topic"]=="body_odometry"]
    if not truth or not body:return {}
    times=np.array([r["stamp"] for r in truth]);actual=np.array([r["data"]["position"] for r in truth])
    actual_velocity=np.array([r["data"]["velocity"] for r in truth]);stamps=np.array([r["stamp"] for r in body])
    measured=np.array([[r["data"]["pose"]["pose"]["position"][k] for k in ("x","y","z")] for r in body])
    velocity=np.array([[r["data"]["twist"]["twist"]["linear"][k] for k in ("x","y","z")] for r in body])
    aligned=np.column_stack([np.interp(stamps,times,actual[:,i]) for i in range(3)])
    aligned_velocity=np.column_stack([np.interp(stamps,times,actual_velocity[:,i]) for i in range(3)])
    rotation,offset=offline_world_to_map(records)
    error=measured-(aligned@rotation.T+offset);velocity_error=velocity-aligned_velocity@rotation.T
    result=dict(evaluation_scope="This block compares recorded Gazebo poses offline; online odometry mode is specified by top-level odometry_backend.",
        geometry_used_only_for_this_offline_audit=True,world_to_map_translation=offset.tolist(),
        world_to_map_rotation=rotation.tolist(),
        pose_error_norm_p95_m=float(np.quantile(np.linalg.norm(error,axis=1),.95)),
        pose_error_z_p95_m=float(np.quantile(np.abs(error[:,2]),.95)),
        velocity_error_norm_p95_mps=float(np.quantile(np.linalg.norm(velocity_error,axis=1),.95)),
        actual_max_speed_mps=float(np.linalg.norm(actual_velocity,axis=1).max()),
        estimated_max_speed_mps=float(np.linalg.norm(velocity,axis=1).max()))
    segments=[];start=None
    for r in (r for r in records if r["topic"]=="status"):
        if r["data"]["state"]=="HOLD":
            if start is None:start=r["stamp"]
            end=r["stamp"]
        elif start is not None:segments.append((start,end));start=None
    if start is not None:segments.append((start,end))
    if segments:
        start,end=max(segments,key=lambda pair:pair[1]-pair[0]);points=actual[(times>=start)&(times<=end)]
        commands=np.array([[r["data"]["points"][0]["transforms"][0]["translation"][k] for k in ("x","y","z")]
            for r in records if r["topic"]=="setpoint" and start<=r["stamp"]<=end])
        if len(points) and len(commands):
            result["longest_continuous_hold"]=dict(begin_stamp=start,end_stamp=end,duration_s=end-start,
                physical_net_displacement=(points[-1]-points[0]).tolist(),physical_xyz_range_m=np.ptp(points,axis=0).tolist(),
                setpoint_xyz_range_m=np.ptp(commands,axis=0).tolist())
    return result


def partial_wall_evidence(records,fixture,goal_chains=()):
    """Test actual wall crossings against physical geometry, offline only.

    A side crossing alone does not prove a blocked straight segment was routed
    around. Keep that stronger claim separate from observed safe bypasses.
    """
    result=dict(geometry_used_only_offline=True,actual_crossings=[],completed_goal_routes=[],
                safe_bypass_verified=False,blocked_straight_segment_detour_verified=False)
    if fixture not in ("slope","barrier","lower_barrier"):return result
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    if not truth:return result
    t=np.array([r["stamp"] for r in truth]);p=np.array([r["data"]["position"] for r in truth])
    radius=.55;halfheight=.27;xmin=3.45;xmax=3.75;top=1.75 if fixture=="lower_barrier" else 2.45
    ymin,ymax=(-.3,.3) if fixture=="slope" else (-2.1,2.1)
    result.update(wall_bounds_world=[xmin,xmax,ymin,ymax,0.,top],
                  conservative_body_radius_m=radius,conservative_body_halfheight_m=halfheight)
    def clearance(points):
        dx=np.maximum(np.maximum(xmin-points[:,0],points[:,0]-xmax),0.)
        dy=np.maximum(np.maximum(ymin-points[:,1],points[:,1]-ymax),0.)
        return np.hypot(dx,dy)-radius,points[:,2]-halfheight-top
    def blocked(points):
        side,above=clearance(points)
        return (side<=0.)&(above<=0.)&(points[:,2]+halfheight>=0.)
    events=[r for r in records if r["topic"]=="events" and isinstance(r["data"],dict)]
    starts=[r for r in events if r["data"].get("event")=="trajectory_command_started"]
    entry=None;entry_side=None
    for i in range(len(p)):
        side=-1 if p[i,0]<xmin-radius else (1 if p[i,0]>xmax+radius else 0)
        if entry is None:
            if side:entry=i;entry_side=side
            continue
        if side==entry_side:
            entry=i
        elif side==-entry_side:
            points=p[entry:i+1];lateral,vertical=clearance(points)
            chord=np.linspace(points[0],points[-1],301)
            safe=not bool(blocked(points).any())
            crossing=dict(begin_stamp=float(t[entry]),end_stamp=float(t[i]),
                actual_start=points[0].tolist(),actual_end=points[-1].tolist(),
                samples=len(points),safe_conservative_envelope=safe,
                minimum_lateral_clearance_m=float(lateral.min()),
                minimum_above_clearance_m=float(vertical.min()),
                route="side" if bool((lateral>0).all()) else ("above" if bool((vertical>0).all()) else "mixed"),
                direct_actual_endpoint_segment_blocked=bool(blocked(chord).any()),
                active_goal_ids=sorted(set(r["data"]["goal_id"] for r in starts
                    if t[entry]<=r["stamp"]<=t[i])))
            previous=[r for r in starts if r["stamp"]<t[entry]]
            if previous:crossing["active_goal_ids"]=sorted(set(crossing["active_goal_ids"]+[previous[-1]["data"]["goal_id"]]))
            result["actual_crossings"].append(crossing)
            result["safe_bypass_verified"]|=safe
            entry=i;entry_side=side
    for chain in goal_chains:
        if not (chain.get("ordered_backend_events") and chain.get("matches_tare_selected_goal") and
                chain.get("matching_planned_trajectory") and chain.get("new_original_scan_verified")):continue
        start=chain["command_started_stamp"];end=chain["arrival_event_stamp"]
        points=p[(t>=start)&(t<=end)]
        if len(points)<2:continue
        endpoint_crosses=bool((points[0,0]<xmin-radius and points[-1,0]>xmax+radius) or
                              (points[-1,0]<xmin-radius and points[0,0]>xmax+radius))
        # A completed trajectory can start inside the inflated boundary, move
        # briefly outside it, then cross the entire obstacle band. Associate
        # the measured full crossing with this exact command/arrival interval
        # and goal ID instead of requiring its first sample to be outside.
        contained_crossings=[c for c in result["actual_crossings"]
            if start<=c["begin_stamp"] and c["end_stamp"]<=end and
            c["active_goal_ids"]==[chain["goal_id"]]]
        crosses=endpoint_crosses or bool(contained_crossings)
        chord=np.linspace(points[0],points[-1],501)
        safe=not bool(blocked(points).any());direct_blocked=bool(blocked(chord).any())
        # XY projection intersects the obstacle even when a 3-D straight line
        # clears it: this separately demonstrates a ground-blocked overflight.
        xy_gap,_=clearance(chord);ground_projection_blocked=bool((xy_gap<=0.).any())
        route=dict(goal_id=chain["goal_id"],begin_stamp=start,end_stamp=end,
            full_wall_crossing=crosses,safe_conservative_envelope=safe,
            endpoint_full_wall_crossing=endpoint_crosses,
            same_goal_contained_crossings=contained_crossings,
            direct_actual_endpoint_segment_blocked=direct_blocked,
            direct_xy_ground_projection_blocked=ground_projection_blocked)
        result["completed_goal_routes"].append(route)
        result["blocked_straight_segment_detour_verified"]|=crosses and safe and direct_blocked
    result["ground_blocked_overflight_verified"]=any(r["full_wall_crossing"] and
        r["safe_conservative_envelope"] and r["direct_xy_ground_projection_blocked"]
        for r in result["completed_goal_routes"])
    result["full_run_conservative_wall_overlap_samples"]=int(blocked(p).sum())
    return result


def summarize(records,fixture="room",lio_backend="gt"):
    def seconds(value):
        if isinstance(value,dict):return value.get("secs",0)+value.get("nsecs",0)*1e-9
        return float(value or 0)
    def xyz(point):return np.array([point[k] for k in ("x","y","z")],dtype=float)
    def body_position(record):return xyz(record["data"]["pose"]["pose"]["position"])
    body=[r for r in records if r["topic"]=="body_odometry"]
    truth=[r for r in records if r["topic"]=="gazebo_evaluation_only"]
    status=[r["data"] for r in records if r["topic"]=="status"]
    events=[r["data"] for r in records if r["topic"]=="events" and isinstance(r["data"],dict)]
    observations=[e for e in events if e.get("event")=="observation_acquired"]
    arrivals=[e for e in events if e.get("event")=="arrival"]
    body_z=[r["data"]["pose"]["pose"]["position"]["z"] for r in body]
    gt_z=[r["data"]["position"][2] for r in truth]
    grounded=[s for s in status if s["ground_known"] and s["agl"] is not None]
    result=dict(tare_goals_published=sum(r["topic"]=="tare_waypoint" for r in records),
                setpoints_published=sum(r["topic"]=="setpoint" for r in records),
                body_odometry_messages=len(body),arrivals=len(arrivals),new_observations=len(observations),
                estimator_z_range_m=float(np.ptp(body_z)) if body_z else 0.,
                gazebo_z_range_m=float(np.ptp(gt_z)) if gt_z else 0.,
                observed_ground_range_m=float(np.ptp([s["ground_height"] for s in grounded])) if grounded else 0.,
                status_reasons=sorted(set(s["reason"] for s in status)),
                no_manual_goals=True,planner_uses_gazebo_ground_truth=lio_backend=="gt",
                odometry_backend=lio_backend,ground_and_occupancy_from_actual_lidar=True,
                planner_uses_world_height_or_mesh=False)
    if grounded:
        agl=np.array([s["agl"] for s in grounded]);error=np.abs(agl-np.array([s["nominal_agl"] for s in grounded]))
        result.update(agl_min_m=float(agl.min()),agl_max_m=float(agl.max()),nominal_agl_error_median_m=float(np.median(error)),
                      nominal_agl_error_p95_m=float(np.quantile(error,.95)))
    # Require the complete chain for one goal ID. Unrelated hover oscillation or
    # a different goal's arrival must never qualify as a vertical flight.
    chains=[]
    event_records=[r for r in records if r["topic"]=="events" and isinstance(r["data"],dict)]
    for received in event_records:
        if received["data"].get("event")!="goal_received":continue
        goal_id=received["data"].get("goal_id")
        chain={"goal_id":goal_id,"received_stamp":received["stamp"]}
        same=[r for r in event_records if r["data"].get("goal_id")==goal_id and r["stamp"]>=received["stamp"]]
        started=next((r for r in same if r["data"].get("event")=="trajectory_command_started"),None)
        arrived=next((r for r in same if r["data"].get("event")=="arrival" and started and r["stamp"]>=started["stamp"]),None)
        observed=next((r for r in same if r["data"].get("event")=="observation_acquired" and arrived and r["stamp"]>=arrived["stamp"]),None)
        chain["ordered_backend_events"]=bool(started and arrived and observed)
        if started:
            chain["command_started_stamp"]=started["stamp"]
            goal_status=[r for r in records if r["topic"]=="status" and r["data"]["goal_id"]==goal_id]
            # Path headers carry the latest estimator measurement stamp, not
            # receipt time. Associate via authoritative status goal ID/target,
            # then require its matching endpoint within bounded odometry age.
            plans=[r for r in records if r["topic"]=="planned_trajectory" and received["stamp"]-.30<=r["stamp"]<=started["stamp"]+.05 and r["data"]["poses"]]
            if goal_status:
                target=xyz(min(goal_status,key=lambda r:abs(r["stamp"]-started["stamp"]))["data"]["selected_goal"])
                plans=[r for r in plans if np.linalg.norm(xyz(r["data"]["poses"][-1]["pose"]["position"])-target)<.01]
                raw=[r for r in records if r["topic"]=="tare_waypoint" and r["stamp"]<=started["stamp"]+.05 and
                     np.linalg.norm(xyz(r["data"]["point"])-target)<.01]
                chain.update(target=target.tolist(),matches_tare_selected_goal=bool(raw),matching_planned_trajectory=bool(plans))
                if arrived and body and truth:
                    before=min(body,key=lambda r:abs(r["stamp"]-started["stamp"]))
                    after=min(body,key=lambda r:abs(r["stamp"]-arrived["stamp"]))
                    gt_before=min(truth,key=lambda r:abs(r["stamp"]-started["stamp"]))
                    gt_after=min(truth,key=lambda r:abs(r["stamp"]-arrived["stamp"]))
                    estimated_delta=body_position(after)-body_position(before)
                    actual_delta=np.array(gt_after["data"]["position"])-np.array(gt_before["data"]["position"])
                    target_delta=target-body_position(before)
                    chain.update(arrival_event_stamp=arrived["stamp"],estimated_displacement=estimated_delta.tolist(),
                        gazebo_displacement=actual_delta.tolist(),target_displacement=target_delta.tolist(),
                        measured_arrival_distance_m=float(np.linalg.norm(body_position(after)-target)),
                        endpoint_sample_age_max_s=max(abs(before["stamp"]-started["stamp"]),abs(after["stamp"]-arrived["stamp"]),
                            abs(gt_before["stamp"]-started["stamp"]),abs(gt_after["stamp"]-arrived["stamp"])))
                    nearby_status=min(goal_status,key=lambda r:abs(r["stamp"]-arrived["stamp"]))
                    if nearby_status["data"]["ground_known"] and abs(nearby_status["stamp"]-arrived["stamp"])<.6:
                        # Arrival-local observed ground lets intentional higher
                        # or lower coverage layers be separated from the 2 m
                        # nominal preference. Hard actual bounds remain exact.
                        local_ground=nearby_status["data"]["ground_height"]
                        chain["target_agl_against_arrival_observed_ground_m"]=float(target[2]-local_ground)
                        chain["arrival_estimated_agl_m"]=nearby_status["data"]["agl"]
                        chain["nominal_agl_preference_m"]=nearby_status["data"]["nominal_agl"]
                    actual_x,_,actual_z=gt_after["data"]["position"]
                    ramp_start=2. if fixture=="room" else 0.
                    physical_ground=0. if actual_x<=ramp_start else (1. if actual_x>=ramp_start+6. else
                        (actual_x-ramp_start-3.)/6.+.4013606+.1/math.cos(math.atan(1./6.)))
                    if fixture!="campus":chain["arrival_actual_agl_offline_m"]=actual_z-physical_ground
                    arrival_status=[r["data"] for r in records if r["topic"]=="status" and r["data"]["goal_id"]==goal_id and
                                    seconds(r["data"].get("arrival_stamp"))>0]
                    arrival_stamp=seconds(arrival_status[0]["arrival_stamp"]) if arrival_status else arrived["stamp"]
                    scans=[r for r in records if r["topic"]=="tare_input" and observed and arrival_stamp<r["stamp"]<=observed["stamp"]]
                    both_observed={source for r in scans for source in r["data"]["lidar_ids"]}=={0,1}
                    if not both_observed:scans=[]
                    chain.update(arrival_measurement_stamp=arrival_stamp,new_original_scan_verified=bool(scans))
                    chain["both_lidars_observed_after_arrival"]=both_observed
                    commands=[r for r in records if r["topic"]=="body_command" and
                              started["stamp"]<=r["stamp"]<=arrived["stamp"] and abs(r["data"]["velocity"]["z"])>.02]
                    chain["vertical_actuator_command_messages"]=len(commands)
                    if observed:chain["observation_event_stamp"]=observed["stamp"]
                    chain["verified_vertical_flight"]=bool(chain["ordered_backend_events"] and bool(raw) and bool(plans) and bool(scans) and bool(commands) and
                        abs(target_delta[2])>.25 and abs(estimated_delta[2])>.25 and abs(actual_delta[2])>.25 and
                        target_delta[2]*actual_delta[2]>0 and estimated_delta[2]*actual_delta[2]>0 and
                        chain["measured_arrival_distance_m"]<.30 and chain["endpoint_sample_age_max_s"]<.30)
        chains.append(chain)
    result["goal_chains"]=chains
    grouped=[]
    for index,chain in enumerate(chains):
        if not chain.get("ordered_backend_events") or not chain.get("target"):continue
        target=np.array(chain["target"]);members=[chain]
        for prior in reversed(chains[:index]):
            if "command_started_stamp" not in prior:continue
            if "target" not in prior or np.linalg.norm(np.array(prior["target"])-target)>.01:break
            intervening=[r for r in records if r["topic"]=="tare_waypoint" and
                prior["command_started_stamp"]<=r["stamp"]<=chain["arrival_event_stamp"]]
            if any(np.linalg.norm(xyz(r["data"]["point"])-target)>.01 for r in intervening):break
            members.insert(0,prior)
        if len(members)<2:continue
        start=members[0]["command_started_stamp"];end=chain["arrival_event_stamp"]
        first_body=min(body,key=lambda r:abs(r["stamp"]-start));last_body=min(body,key=lambda r:abs(r["stamp"]-end))
        first_truth=min(truth,key=lambda r:abs(r["stamp"]-start));last_truth=min(truth,key=lambda r:abs(r["stamp"]-end))
        actual_delta=np.array(last_truth["data"]["position"])-np.array(first_truth["data"]["position"])
        estimated_delta=body_position(last_body)-body_position(first_body);target_delta=target-body_position(first_body)
        verified=bool(chain.get("new_original_scan_verified") and chain.get("vertical_actuator_command_messages",0)>0 and
            all(c.get("matches_tare_selected_goal") and c.get("matching_planned_trajectory") for c in members) and
            abs(target_delta[2])>.25 and abs(estimated_delta[2])>.25 and abs(actual_delta[2])>.25 and
            target_delta[2]*actual_delta[2]>0 and estimated_delta[2]*actual_delta[2]>0 and
            chain.get("measured_arrival_distance_m",math.inf)<.30 and
            max(abs(first_body["stamp"]-start),abs(first_truth["stamp"]-start),chain.get("endpoint_sample_age_max_s",math.inf))<.30)
        grouped.append(dict(goal_ids=[c["goal_id"] for c in members],target=target.tolist(),begin_stamp=start,
            arrival_event_stamp=end,observation_event_stamp=chain["observation_event_stamp"],
            gazebo_displacement=actual_delta.tolist(),estimated_displacement=estimated_delta.tolist(),
            target_displacement=target_delta.tolist(),verified_vertical_flight=verified,
            exact_same_selected_viewpoint_through_replans=True))
    result["same_viewpoint_replan_chains"]=grouped
    result["vertical_tare_flight_and_new_observation"]=any(c.get("verified_vertical_flight",False) for c in chains)
    result["vertical_tare_flight_and_new_observation"]|=any(c["verified_vertical_flight"] for c in grouped)
    result["slope_evidence"]=slope_evidence(records,fixture)
    result["estimator_and_hold_evidence"]=estimator_and_hold_evidence(records)
    result["partial_wall_evidence"]=partial_wall_evidence(records,fixture,chains)
    if lio_backend=="gt":
        source=[r for r in records if r["topic"]=="gt_pose_source"]
        source_times=np.unique([r["stamp"] for r in source]);gaps=[];outside=0
        for r in body:
            index=np.searchsorted(source_times,r["stamp"])
            if index<len(source_times) and abs(source_times[index]-r["stamp"])<1e-9:gaps.append(0.)
            elif index==0 or index==len(source_times):outside+=1
            else:gaps.append(float(source_times[index]-source_times[index-1]))
        original_times={r["stamp"] for r in records if r["topic"]=="original_scan"}
        result["gt_source_timestamp_evidence"]=dict(source_messages=len(source),
            source_parent_frames=sorted(set(r["data"]["frame"] for r in source)),
            source_child_frames=sorted(set(r["data"]["child_frame"] for r in source)),
            body_stamps_outside_recorded_source_brackets=outside,
            maximum_recorded_bracketing_gap_s=max(gaps) if gaps else None,
            body_stamps_matching_original_scan=sum(r["stamp"] in original_times for r in body),
            body_messages=len(body))
    result["slope_agl_verified"]=result["slope_evidence"]["verified"]
    if truth and fixture!="campus":
        physical_agl=[]
        ramp_start=2. if fixture=="room" else 0.
        for r in truth:
            x,_,z=r["data"]["position"]
            ground=0. if x<=ramp_start else (1. if x>=ramp_start+6 else
                (x-ramp_start-3.)/6.+.4013606+.1/math.cos(math.atan(1./6.)))
            physical_agl.append(z-ground)
        result["offline_actual_agl_min_m"]=float(min(physical_agl))
        result["offline_actual_agl_max_m"]=float(max(physical_agl))
        result["offline_actual_agl_bounds_verified"]=(min(physical_agl)>=MIN_AGL and max(physical_agl)<=MAX_AGL)
    else:result["offline_actual_agl_bounds_verified"]=False
    result["validation_scope"]="vertical_flight_and_agl" if fixture=="room" else "vertical_flight_and_agl_and_slope"
    complete=result["vertical_tare_flight_and_new_observation"] and result["offline_actual_agl_bounds_verified"]
    if fixture!="room":complete=complete and result["slope_agl_verified"]
    if fixture in ("barrier","lower_barrier"):
        result["validation_scope"]="vertical_flight_and_agl_and_slope_and_ground_blocked_overflight"
        complete=complete and result["partial_wall_evidence"]["ground_blocked_overflight_verified"]
    if fixture=="campus":
        result["validation_scope"]="campus_tare_motion_and_lidar_observed_agl; independent_physical_ground_bounds_not_evaluated"
        result["offline_actual_agl_bounds_verified"]=None
        result["observed_agl_bounds_verified"]=bool(grounded and result["agl_min_m"]>=MIN_AGL and result["agl_max_m"]<=MAX_AGL)
        actual=np.array([r["data"]["position"] for r in truth])
        result["actual_displacement_from_spawn_max_m"]=float(np.linalg.norm(actual-actual[0],axis=1).max()) if len(actual) else 0.
        complete=bool(result["actual_displacement_from_spawn_max_m"]>1. and result["observed_agl_bounds_verified"] and
            any(c.get("ordered_backend_events") and c.get("matches_tare_selected_goal") and
                c.get("matching_planned_trajectory") and c.get("new_original_scan_verified") for c in chains))
    result["status"]="PASS" if complete else "INCOMPLETE"
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--ros-port",type=int,default=15301)
    parser.add_argument("--display",default=":98")
    parser.add_argument("--duration",type=float,default=90.,help="simulation seconds after explicit TARE start")
    parser.add_argument("--wall-timeout",type=float,default=600.)
    parser.add_argument("--mapping-only",action="store_true",help="Component diagnostic: hover with real estimator/map, excluding TARE and all goal publishers")
    parser.add_argument("--fixture",choices=("room","slope","barrier","lower_barrier","campus"),default="room",help="Physical world variant; changes no navigation inputs or TARE selection rules")
    parser.add_argument("--lio-backend",choices=("gt",),default="gt",help="Online pose source: Gazebo GT. Ground and occupancy remain real LiDAR observations.")
    args=parser.parse_args();output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=False)
    os.environ.update(ROS_MASTER_URI=f"http://127.0.0.1:{args.ros_port}",GAZEBO_MASTER_URI=f"http://127.0.0.1:{args.ros_port+1}",
                      ROS_IP="127.0.0.1",DISPLAY=args.display,ROS_LOG_DIR=str(output/"ros_logs"),HEX_DRONE_MODE="aerial",
                      HEX_LIO_BACKEND=args.lio_backend,HEX_OS1_GPU="true",OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",HEX_KISS_THREADS="2")
    runtime_guard.check_ports([args.ros_port,args.ros_port+1]);assert runtime_guard.display_ready(),"Existing X display required"
    renderer=subprocess.check_output(["/opt/VirtualGL/bin/vglrun","-d","egl","glxinfo","-B"],text=True)
    (output/"renderer.txt").write_text(renderer);assert "NVIDIA" in renderer and "llvmpipe" not in renderer
    launch_command=["roslaunch","hexplore_server_bringup","aerial_fixture.launch","log_dir:="+str(output)]
    world_name={"room":"aerial_fixture.world","slope":"aerial_slope_fixture.world","barrier":"aerial_barrier_fixture.world","lower_barrier":"aerial_lower_barrier_fixture.world","campus":"campus_fixed_anchor_three.world"}[args.fixture]
    world_path=REPO/("server/hexplore_server_bringup/worlds" if args.fixture=="campus" else "robot/aerial/hexplore_aerial_control/worlds")/world_name
    if args.fixture=="campus":
        model_root=REPO/"assets/aede_models"
        assert (model_root/"campus/meshes/campus.dae").is_file(),"Campus AEDE mesh is missing"
        os.environ["GAZEBO_MODEL_PATH"]=str(model_root)+os.pathsep+os.environ.get("GAZEBO_MODEL_PATH","")
    spawn=[0,0,2] if args.fixture=="room" else [.5,0,2.+.5/6.]
    spawn_yaw=0.
    if args.fixture=="campus":spawn=[5.756645,-1.666221,3.683664];spawn_yaw=-2.825170
    if args.mapping_only:
        common=ET.parse(REPO/"server/hexplore_server_bringup/launch/include/robot.launch")
        for parent in common.iter():
            for child in list(parent):
                if child.tag=="node" and child.get("pkg")=="tare_planner":parent.remove(child)
        common_file=output/"robot_mapping_only.launch";common.write(common_file,encoding="unicode")
        fixture=ET.parse(REPO/"server/hexplore_server_bringup/launch/aerial_fixture.launch")
        for include in fixture.findall("include"):
            if include.get("file","").endswith("/include/robot.launch"):include.set("file",str(common_file))
        fixture_file=output/"mapping_only.launch";fixture.write(fixture_file,encoding="unicode")
        launch_command=["roslaunch",str(fixture_file),"log_dir:="+str(output)]
    launch_command += ["spawn_x:="+str(spawn[0]),"spawn_y:="+str(spawn[1]),"spawn_z:="+str(spawn[2])]
    launch_command += ["spawn_yaw:="+str(spawn_yaw)]
    (output/"fixture.json").write_text(json.dumps(dict(fixture=args.fixture,world=world_name,spawn=spawn,
        spawn_yaw=spawn_yaw,sensor_configuration="dual_mid360_lower_mapping_both_tare",conservative_body_radius_m=.55,conservative_body_halfheight_m=.27,
        mid360_body_xyz=[0.,0.,-.20],mid360_body_rpy=[math.pi,0.,0.],
        upper_mid360_body_xyz=[0.,0.,.20],upper_mid360_body_rpy=[0.,0.,0.],
        odometry_backend=args.lio_backend,online_gt_pose_explicitly_selected=args.lio_backend=="gt",
        geometry_used_only_for_offline_evaluation=True,ground_and_occupancy_from_actual_lidar=True,
        physical_barrier_height_m=None if args.fixture=="campus" else (1.75 if args.fixture=="lower_barrier" else (2.45 if args.fixture in ("slope","barrier") else 2.1666)),
        physical_barrier_width_m=None if args.fixture=="campus" else (4.2 if args.fixture in ("barrier","lower_barrier") else (.6 if args.fixture=="slope" else 2.))),indent=2)+"\n")
    processes=[];logs=[];records=[];latest_clouds={};raw_history={};unknown_captures=[]
    subscriptions=[];lock=threading.Lock();last_gt=-1.;last_body=-1.;mapping_begin=None;previous_unknown=False
    trace=(output/"telemetry.jsonl").open("w",buffering=1)
    def start(command,name):
        log=(output/(name+".log")).open("w");logs.append(log)
        marker=str(output/name)
        process=subprocess.Popen(command,env=dict(os.environ,HEX_SCENE_RUN_ID=marker),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((process,marker));return process
    def write(topic,payload,stamp=None):
        record=dict(topic=topic,stamp=rospy.Time.now().to_sec() if stamp is None else stamp,data=payload)
        with lock:
            records.append(record);trace.write(json.dumps(record,allow_nan=False)+"\n")
    def receive(topic,message):
        nonlocal last_body,previous_unknown
        stamp=message.header.stamp.to_sec() if hasattr(message,"header") else rospy.Time.now().to_sec()
        if topic=="body_odometry":last_body=stamp
        write(topic,data(message),stamp)
        if topic=="status":
            unknown=message.body_state!=1
            with lock:
                if mapping_begin is not None and unknown and not previous_unknown and len(unknown_captures)<3:
                    unknown_captures.append(dict(stamp=stamp,end_stamp=stamp+2.,status=data(message),
                        histories={name:list(history) for name,history in raw_history.items()},
                        voxel_clouds={name:latest_clouds[name] for name in ("free","occupied","ground") if name in latest_clouds}))
                previous_unknown=unknown
    def remember_raw_cloud(name,message):
        with lock:
            latest_clouds[name]=message
            history=raw_history.setdefault(name,deque(maxlen=64));history.append(message)
            cutoff=message.header.stamp.to_sec()-4.
            while history and history[0].header.stamp.to_sec()<cutoff:history.popleft()
            # Preserve up to three transitions, four seconds before and two
            # seconds after UNKNOWN. These are received sensor observations,
            # not an assertion about the mapper's coalesced integration order.
            for capture in unknown_captures:
                if message.header.stamp.to_sec()<=capture["end_stamp"]:
                    saved=capture["histories"].setdefault(name,[])
                    if not saved or message.header.stamp>saved[-1].header.stamp:saved.append(message)
    def record_mapping_memory():
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit():continue
            try:
                if b"aerial_navigation_node" not in (proc/"cmdline").read_bytes():continue
                if str(output).encode() not in (proc/"environ").read_bytes():continue
                status=dict(line.split(":",1) for line in (proc/"status").read_text().splitlines() if ":" in line)
                write("mapping_process_memory",dict(pid=int(proc.name),rss_kib=int(status["VmRSS"].split()[0])))
            except (OSError,KeyError):pass
    def ground_truth(message):
        nonlocal last_gt
        now=rospy.Time.now().to_sec()
        if "robot3" not in message.name or now-last_gt<.05:return
        last_gt=now;index=message.name.index("robot3");p=message.pose[index];v=message.twist[index]
        write("gazebo_evaluation_only",dict(position=[p.position.x,p.position.y,p.position.z],
              quaternion=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w],
              velocity=[v.linear.x,v.linear.y,v.linear.z]),now)
    try:
        master=start(["roscore","-p",str(args.ros_port)],"roscore");deadline=time.monotonic()+20
        while not runtime_guard.master_ready(os.environ["ROS_MASTER_URI"]):
            assert master.poll() is None and time.monotonic()<deadline,"ROS master startup failure";time.sleep(.1)
        rospy.set_param("/use_sim_time",True);rospy.init_node("tare_aerial_flight_recorder",disable_signals=True)
        subscriptions.append(rospy.Subscriber("/gazebo/model_states",ModelStates,ground_truth,queue_size=100))
        if args.lio_backend=="gt":
            def gt_source(message):
                p=message.pose.pose.position;q=message.pose.pose.orientation
                write("gt_pose_source",dict(frame=message.header.frame_id,child_frame=message.child_frame_id,
                    position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w]),message.header.stamp.to_sec())
            subscriptions.append(rospy.Subscriber("/robot3/aerial/ground_truth/body_odometry",Odometry,
                gt_source,queue_size=100))
        for name,topic,kind in [("body_odometry","aerial/body_odometry",Odometry),("status","aerial/status",AerialStatus),
                               ("setpoint","aerial/setpoint",MultiDOFJointTrajectory),("tare_waypoint","way_point_raw",PointStamped),
                               ("selected_waypoint","way_point",PointStamped),("planned_path","aerial/planned_path",RosPath),
                               ("planned_trajectory","aerial/planned_trajectory",RosPath),("tracker_status","aerial/tracker_status",String),
                               ("body_command","aerial/body_command",BodyCommand),("actuator_status","aerial/actuator_status",String),
                               ("final_stop","final_stop",Int8)]:
            subscriptions.append(rospy.Subscriber("/robot3/"+topic,kind,lambda msg,n=name:receive(n,msg),queue_size=20))
        def event(msg):
            try:payload=json.loads(msg.data)
            except ValueError:payload=msg.data
            write("events",payload)
        subscriptions.append(rospy.Subscriber("/robot3/aerial/events",String,event,queue_size=100))
        subscriptions.append(rospy.Subscriber("/robot3/registered_scan",PointCloud2,
            lambda msg:(write("original_scan",dict(frame=msg.header.frame_id,points=msg.width*msg.height),msg.header.stamp.to_sec()),remember_raw_cloud("registered_scan_raw",msg)),queue_size=5))
        def tare_input(message):
            ids=sorted({int(p[0]) for p in point_cloud2.read_points(message,field_names=("lidar_id",))})
            write("tare_input",dict(frame=message.header.frame_id,points=message.width*message.height,lidar_ids=ids),message.header.stamp.to_sec())
            remember_raw_cloud("tare_input_raw",message)
        subscriptions.append(rospy.Subscriber("/robot3/registered_scan_tare",PointCloud2,tare_input,queue_size=5))
        for name,topic in [("mid360_raw","velodyne_points"),("mid360_top_raw","mid360_top/points")]:
            subscriptions.append(rospy.Subscriber("/robot3/"+topic,PointCloud2,
                lambda msg,n=name:(write(n,dict(frame=msg.header.frame_id,points=msg.width*msg.height,fields=[f.name for f in msg.fields]),msg.header.stamp.to_sec()),remember_raw_cloud(n,msg)),queue_size=1,buff_size=8*1024*1024))
        for name in ["occupied","free","ground"]:
            subscriptions.append(rospy.Subscriber("/robot3/aerial/"+name+"_cloud",PointCloud2,
                lambda msg,n=name:latest_clouds.update({n:msg}),queue_size=1,buff_size=8*1024*1024))
        gazebo=start(["/opt/VirtualGL/bin/vglrun","-d","egl","/opt/ros/noetic/lib/gazebo_ros/gzserver","--verbose",
                      str(world_path)],"gazebo")
        launch=start(launch_command,"launch")
        deadline=time.monotonic()+120
        while last_gt<0:
            assert launch.poll() is None and gazebo.poll() is None and time.monotonic()<deadline,"Drone spawn failed";time.sleep(.1)
        rospy.set_param("/sequential_scout_spawner/robot3_ready",True)
        rospy.set_param("/hexplore_server_bringup/spawn_ready",True)
        print("SPAWN_READY; waiting for estimator body odometry",flush=True)
        while last_body<0:
            assert launch.poll() is None and gazebo.poll() is None and time.monotonic()<deadline,"Estimator/body startup failed";time.sleep(.1)
        # Let genuine sensor observations accumulate; never insert synthetic free cells.
        warmup=rospy.Time.now().to_sec()
        while rospy.Time.now().to_sec()-warmup<4:
            assert time.monotonic()<deadline;time.sleep(.1)
        (output/"navigation_runtime_params.json").write_text(json.dumps(rospy.get_param("/robot3/aerial_navigation"),indent=2)+"\n")
        if not args.mapping_only:
            start_pub=rospy.Publisher("/robot3/start_exploration",Bool,queue_size=1,latch=True)
            start_pub.publish(Bool(data=True))
        begin=rospy.Time.now().to_sec();write("runner",dict(event="MAPPING_ONLY_HOVER" if args.mapping_only else "TARE_START"),begin)
        mapping_begin=begin
        record_mapping_memory()
        deadline=time.monotonic()+args.wall_timeout;progress=time.monotonic()
        while rospy.Time.now().to_sec()-begin<args.duration:
            assert launch.poll() is None and gazebo.poll() is None,"Required integration node/server exited"
            assert time.monotonic()<deadline,"Flight wall timeout"
            if time.monotonic()-progress>15:
                progress=time.monotonic();current=[r for r in records if r["topic"]=="status"]
                print("PROGRESS sim=%.1f status=%s"%(rospy.Time.now().to_sec()-begin,
                    json.dumps(current[-1]["data"] if current else {})),flush=True)
                record_mapping_memory()
            time.sleep(.1)
        # Stop through the existing operator arbiter while keeping hover control alive.
        stop_pub=rospy.Publisher("/robot3/operator_stop_request",Int8,queue_size=1,latch=True)
        stop_pub.publish(Int8(data=2));time.sleep(.5)
    except Exception as error:
        write("runner",dict(error=str(error)));raise
    finally:
        # Even an incomplete attempt stops through its own operator arbiter
        # before offline plotting; the Gazebo actuator continues hover control.
        if rospy.core.is_initialized() and not rospy.is_shutdown():
            final_hold=rospy.Publisher("/robot3/operator_stop_request",Int8,queue_size=1,latch=True)
            final_hold.publish(Int8(data=2));time.sleep(.25)
            record_mapping_memory()
        for subscription in subscriptions:subscription.unregister()
        result={"status":"INCOMPLETE"}
        try:
            with lock:
                captured=list(records);histories={name:list(history) for name,history in raw_history.items()}
                diagnostic_captures=[dict(stamp=c["stamp"],end_stamp=c["end_stamp"],status=c["status"],
                    histories={name:list(history) for name,history in c["histories"].items()},
                    voxel_clouds=dict(c["voxel_clouds"])) for c in unknown_captures]
            # Raw received sensor history, not the mapper's coalesced integration
            # sequence. Retain four seconds for reproducible observation audits.
            def save_received_history(destination,history):
                arrays=[];offsets=[0];stamps=[];frames=[];beam=[]
                for message in history:
                    status_field=any(f.name=="beam_status" for f in message.fields)
                    fields=("x","y","z","beam_status") if status_field else ("x","y","z")
                    points=np.asarray(list(point_cloud2.read_points(message,field_names=fields,skip_nans=False)))
                    arrays.append(points[:,:3].astype(np.float32) if len(points) else np.empty((0,3),np.float32))
                    beam.append(points[:,3].astype(np.uint8) if status_field and len(points) else np.ones(len(points),np.uint8))
                    offsets.append(offsets[-1]+len(points));stamps.append(message.header.stamp.to_sec());frames.append(message.header.frame_id)
                if arrays:
                    np.savez_compressed(destination,xyz=np.concatenate(arrays),
                        beam_status=np.concatenate(beam),offsets=np.asarray(offsets),stamps=np.asarray(stamps),frames=np.asarray(frames))
            for name,history in histories.items():save_received_history(output/(name+"_received_history.npz"),history)
            for index,capture in enumerate(diagnostic_captures,1):
                directory=output/("unknown_transition_%02d"%index);directory.mkdir()
                metadata={k:v for k,v in capture.items() if k not in ("histories","voxel_clouds")}
                metadata["latest_published_voxel_cloud_stamps"]={name:cloud.header.stamp.to_sec() for name,cloud in capture["voxel_clouds"].items()}
                metadata["voxel_cloud_scope"]="Latest received map publications at the status callback; source stamps may precede the UNKNOWN status."
                (directory/"status.json").write_text(json.dumps(metadata,indent=2)+"\n")
                for name,history in capture["histories"].items():save_received_history(directory/(name+"_received_history.npz"),history)
                for name,cloud in capture["voxel_clouds"].items():
                    xyz=np.asarray(list(point_cloud2.read_points(cloud,field_names=("x","y","z"),skip_nans=True)))
                    np.savez_compressed(directory/(name+"_latest_published.npz"),xyz=xyz,
                        stamp=cloud.header.stamp.to_sec(),frame=cloud.header.frame_id)
            clouds={};sensor_evidence={}
            for name,message in latest_clouds.items():
                fields=("x","y","z","beam_status") if any(f.name=="beam_status" for f in message.fields) else ("x","y","z")
                points=np.array(list(point_cloud2.read_points(message,field_names=fields,skip_nans=True)))
                xyz=points[:,:3] if len(points) else np.empty((0,3));clouds[name]=xyz
                extra={"beam_status":points[:,3].astype(np.uint8)} if len(points) and len(fields)==4 else {}
                if "beam_status" in extra:
                    sensor_evidence[name]=dict(total_rays=message.width*message.height,
                        finite_hit_rays=int(np.sum(extra["beam_status"]==1)),
                        explicit_miss_rays=int(np.sum(extra["beam_status"]==2)),
                        invalid_rays=int(message.width*message.height-len(points)+np.sum(extra["beam_status"]==0)),
                        miss_range_median_m=float(np.median(np.linalg.norm(xyz[extra["beam_status"]==2],axis=1))) if np.any(extra["beam_status"]==2) else None)
                np.savez_compressed(output/(name+"_observed.npz"),xyz=xyz,stamp=message.header.stamp.to_sec(),frame=message.header.frame_id,**extra)
            result=summarize(captured,args.fixture,args.lio_backend);result["mapping_only_component"]=args.mapping_only
            result["lidar_sensor_evidence"]=sensor_evidence
            result["tare_input_lidar_ids"]=sorted({source for r in captured if r["topic"]=="tare_input" for source in r["data"]["lidar_ids"]})
            result["tare_input_count_by_lidar"]={str(source):sum(r["topic"]=="tare_input" and source in r["data"]["lidar_ids"] for r in captured) for source in (0,1)}
            if result["tare_input_lidar_ids"]!=[0,1]:result["status"]="INCOMPLETE"
            result["mapping_memory_samples"]=[r for r in captured if r["topic"]=="mapping_process_memory"]
            if args.mapping_only:
                statuses=[r for r in captured if r["topic"]=="status"]
                recent=[r for r in statuses if r["stamp"]>=statuses[-1]["stamp"]-2] if statuses else []
                original_count=sum(r["topic"]=="original_scan" for r in captured)
                raw_count=sum(r["topic"]=="mid360_raw" for r in captured)
                upper_count=sum(r["topic"]=="mid360_top_raw" for r in captured)
                checks=dict(original_scan_messages=original_count,raw_scan_messages=raw_count,
                    map_revision_delta=int(statuses[-1]["data"]["map_revision"]-statuses[0]["data"]["map_revision"]) if statuses else 0,
                    recent_ground_known=bool(recent and all(r["data"]["ground_known"] for r in recent)),
                    recent_body_free=bool(recent and all(r["data"]["body_state"]==1 for r in recent)),
                    recent_map_ready=bool(recent and all(r["data"]["map_ready"] for r in recent)))
                result["mapping_component_evidence"]=checks
                postwarmup=[r for r in statuses if mapping_begin is not None and r["stamp"]>=mapping_begin]
                ground_unknown=sum(not r["data"]["ground_known"] for r in postwarmup)
                body_unknown=sum(r["data"]["body_state"]!=1 for r in postwarmup)
                result["sustained_mapping_evidence"]=dict(postwarmup_statuses=len(postwarmup),
                    ground_unknown_statuses=ground_unknown,body_not_free_statuses=body_unknown,
                    current_height_statuses=sum(r["data"].get("height_mode")==2 for r in postwarmup),
                    sustained_acceptance=bool(postwarmup and body_unknown==0),
                    raw_unknown_transition_captures=len(diagnostic_captures))
                result["validation_scope"]="dual_mid360_actual_scans_and_planning_occupancy_while_hovering; no_exploration_or_independent_ground_bounds_claim"
                result["status"]="PASS" if original_count>10 and raw_count>10 and upper_count>10 and result["tare_input_lidar_ids"]==[0,1] and checks["map_revision_delta"]>10 and all(checks[k] for k in ("recent_body_free","recent_map_ready")) else "INCOMPLETE"
            (output/"result.json").write_text(json.dumps(result,indent=2)+"\n")
            try:make_plots(output,captured,clouds,args.fixture,args.lio_backend)
            except Exception as error:(output/"plot_error.txt").write_text(str(error))
            summary_keys=("status","validation_scope","arrivals","new_observations",
                "odometry_backend","planner_uses_gazebo_ground_truth","ground_and_occupancy_from_actual_lidar",
                "vertical_tare_flight_and_new_observation","slope_evidence","slope_agl_verified",
                "offline_actual_agl_min_m","offline_actual_agl_max_m","offline_actual_agl_bounds_verified",
                "estimator_and_hold_evidence","partial_wall_evidence","gt_source_timestamp_evidence")
            print(json.dumps({key:result[key] for key in summary_keys if key in result},indent=2),flush=True)
        finally:
            trace.close()
            rospy.signal_shutdown("Aerial fixture recording complete")
            for process,marker in reversed(processes):
                runtime_guard.stop_run(marker,process.pid,grace=5);process.wait(timeout=5)
            for log in logs:log.close()
    return 0 if result["status"]=="PASS" else 2


if __name__=="__main__":
    sys.exit(main())
