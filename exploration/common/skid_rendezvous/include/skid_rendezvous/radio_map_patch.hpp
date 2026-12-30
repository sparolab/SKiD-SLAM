#pragma once

// Prior RF-map input, deliberately NOT a collection of received RSSI samples.
// The sampler belongs to simulated sensor infrastructure. Only Patch JSON is
// allowed across the controller boundary; world poses/anchor coordinates stay
// in the sampler. Pure C++ math is shared by live code and offline replay.
#include <Eigen/Core>
#include <json/json.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace skid_rendezvous { namespace radio_map {
constexpr double kPatchLifetimeS = .5;
inline bool numeric(const Json::Value& v) { return v.isNumeric() && std::isfinite(v.asDouble()); }
inline Json::Value vector(const Eigen::Vector2d& p) {
  Json::Value v(Json::arrayValue); v.append(p.x()); v.append(p.y()); return v;
}
inline Json::Value read(const std::string& path) {
  std::ifstream stream(path); Json::Value v; Json::CharReaderBuilder b; std::string error;
  if (!stream || !Json::parseFromStream(b, stream, &v, &error))
    throw std::runtime_error("Cannot read RF-map JSON: " + path + " " + error);
  return v;
}
struct Map {
  std::string id, source_id;
  int width = 0, height = 0;
  double resolution = 0, x0 = 0, y0 = 0, plane_z = 0;
  std::vector<double> values;
  explicit Map(const Json::Value& j) {
    if (j["schema"].asString() != "sionna_prior_radio_map_v1" ||
        !j["width"].isInt() || !j["height"].isInt() ||
        !numeric(j["resolution_m"]) || !numeric(j["first_cell_world_xy"][0]) ||
        !numeric(j["first_cell_world_xy"][1]) || !numeric(j["plane_world_z_m"]))
      throw std::invalid_argument("Invalid RF-map header");
    id=j["map_id"].asString(); source_id=j["rf_source_id"].asString();
    width=j["width"].asInt(); height=j["height"].asInt(); resolution=j["resolution_m"].asDouble();
    x0=j["first_cell_world_xy"][0].asDouble(); y0=j["first_cell_world_xy"][1].asDouble();
    plane_z=j["plane_world_z_m"].asDouble();
    if (id.empty() || source_id.empty() || width<3 || height<3 || width>4096 || height>4096 ||
        resolution<=0 || !j["rss_dbm"].isArray() || j["rss_dbm"].size()!=unsigned(width*height))
      throw std::invalid_argument("Invalid RF-map dimensions/data");
    for (const auto& v:j["rss_dbm"]) {
      if (!v.isNull() && !numeric(v)) throw std::invalid_argument("Nonfinite RF-map cell");
      values.push_back(v.isNull()?std::numeric_limits<double>::quiet_NaN():v.asDouble());
    }
  }
  double sample(double x, double y) const {
    const double u=(x-x0)/resolution, v=(y-y0)/resolution;
    if (!std::isfinite(u) || !std::isfinite(v) || u<0 || v<0 || u>width-1 || v>height-1) return NAN;
    const int ix=std::min(width-2,int(std::floor(u))), iy=std::min(height-2,int(std::floor(v)));
    const double fx=u-ix, fy=v-iy;
    const double weights[4]={(1-fx)*(1-fy),fx*(1-fy),(1-fx)*fy,fx*fy};
    const int offsets[4]={iy*width+ix,iy*width+ix+1,(iy+1)*width+ix,(iy+1)*width+ix+1};
    double sum=0;
    for (int k=0;k<4;++k) if (weights[k]>1e-12) {
      if (!std::isfinite(values[offsets[k]])) return NAN; // Never bridge missing cells.
      sum+=weights[k]*values[offsets[k]];
    }
    return sum;
  }
};
struct Context {
  std::string robot, frame;
  std::uint64_t epoch=0;
  double origin_stamp=0, stamp=0, now=0;
  Eigen::Vector2d local_xy=Eigen::Vector2d::Zero();
  bool fresh=false;
};
// world_xy is the simulated antenna position; yaw maps local axes to world
// axes. Neither is serialized into a Patch.
inline Json::Value samplePatch(const Map& map, const Context& ctx,
                              const Eigen::Vector2d& world_xy, double yaw,
                              double radius=5., double cell=.5) {
  if (!world_xy.allFinite() || !ctx.local_xy.allFinite() || !std::isfinite(yaw) ||
      !std::isfinite(radius) || !std::isfinite(cell) || cell<=0 || radius<cell || radius/cell>32)
    throw std::invalid_argument("Invalid RF patch sampling geometry");
  const int half=int(std::ceil(radius/cell)), size=2*half+1;
  Json::Value p; p["schema"]="local_prior_radio_map_patch_v1";
  p["input_semantics"]="simulated_prior_map_not_measured_RF";
  p["map_id"]=map.id; p["rf_source_id"]=map.source_id; p["tx_source_type"]="fixed_anchor";
  p["robot_id"]=ctx.robot; p["frame_id"]=ctx.frame;
  p["origin_epoch"]=Json::UInt64(ctx.epoch); p["origin_source_stamp_s"]=ctx.origin_stamp;
  p["source_stamp_s"]=ctx.stamp; p["own_pose_source_stamp_s"]=ctx.stamp;
  p["center_local_xy"]=vector(ctx.local_xy); p["resolution_m"]=cell; p["radius_m"]=radius;
  p["width"]=size; p["height"]=size;
  p["sampling"]="bilinear_dBm_resampling_all_contributing_cells_required";
  p["rss_dbm"]=Json::Value(Json::arrayValue);
  int finite_count=0;
  for (int y=-half;y<=half;++y) for (int x=-half;x<=half;++x) {
    const double dx=x*cell,dy=y*cell;
    const double r=std::hypot(dx,dy)<=radius+1e-9?
      map.sample(world_xy.x()+std::cos(yaw)*dx-std::sin(yaw)*dy,
                 world_xy.y()+std::sin(yaw)*dx+std::cos(yaw)*dy):NAN;
    p["rss_dbm"].append(std::isfinite(r)?Json::Value(r):Json::Value());
    if (std::isfinite(r)) ++finite_count;
  }
  p["finite_cell_count"]=finite_count;
  return p;
}
struct Estimate {
  bool valid_patch=false, usable=false;
  std::string reason="patch_unavailable";
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  int stencil_count=0, finite_count=0;
  Json::Value cells=Json::Value(Json::arrayValue);
};
inline Estimate estimate(const Json::Value& p, const Context& ctx, const std::string& source_id,
                         double aggregation_radius=2.5) {
  Estimate e;
  const std::set<std::string> allowed={"schema","input_semantics","map_id","rf_source_id","tx_source_type",
    "robot_id","frame_id","origin_epoch","origin_source_stamp_s","source_stamp_s","own_pose_source_stamp_s",
    "center_local_xy","resolution_m","radius_m","width","height","sampling","rss_dbm","finite_cell_count"};
  if (!p.isObject()) return e;
  for (const auto& key:p.getMemberNames()) if (!allowed.count(key)) {e.reason="unexpected_patch_field";return e;}
  if (p["schema"].asString()!="local_prior_radio_map_patch_v1" ||
      p["input_semantics"].asString()!="simulated_prior_map_not_measured_RF" ||
      p["tx_source_type"].asString()!="fixed_anchor" || p["rf_source_id"].asString()!=source_id ||
      p["map_id"].asString().empty() || p["robot_id"].asString()!=ctx.robot || p["frame_id"].asString()!=ctx.frame ||
      !p["origin_epoch"].isUInt64() || p["origin_epoch"].asUInt64()!=ctx.epoch || !ctx.epoch ||
      !numeric(p["origin_source_stamp_s"]) || p["origin_source_stamp_s"].asDouble()!=ctx.origin_stamp) {
    e.reason="patch_source_or_origin_mismatch"; return e;
  }
  if (!ctx.fresh || !std::isfinite(ctx.now) || !std::isfinite(ctx.stamp) || !ctx.local_xy.allFinite() ||
      ctx.stamp>ctx.now || ctx.now-ctx.stamp>kPatchLifetimeS || !numeric(p["source_stamp_s"]) ||
      !numeric(p["own_pose_source_stamp_s"]) || p["source_stamp_s"]!=p["own_pose_source_stamp_s"] ||
      p["source_stamp_s"].asDouble()<ctx.origin_stamp || p["source_stamp_s"].asDouble()>ctx.now ||
      ctx.now-p["source_stamp_s"].asDouble()>kPatchLifetimeS) {
    e.reason="patch_or_pose_stale_noncausal"; return e;
  }
  if (!p["center_local_xy"].isArray() || p["center_local_xy"].size()!=2 ||
      !numeric(p["center_local_xy"][0]) || !numeric(p["center_local_xy"][1]) ||
      !p["width"].isInt() || !p["height"].isInt() || !numeric(p["resolution_m"]) ||
      !numeric(p["radius_m"]) || !std::isfinite(aggregation_radius) || aggregation_radius<=0) {
    e.reason="invalid_patch_geometry"; return e;
  }
  const Eigen::Vector2d center(p["center_local_xy"][0].asDouble(),p["center_local_xy"][1].asDouble());
  const int n=p["width"].asInt(); const double h=p["resolution_m"].asDouble(), radius=p["radius_m"].asDouble();
  if (n<3 || n>65 || n%2!=1 || p["height"].asInt()!=n || h<=0 || radius<h ||
      radius>(n/2)*h+1e-9 || aggregation_radius>radius || (center-ctx.local_xy).norm()>1. ||
      !p["rss_dbm"].isArray() || p["rss_dbm"].size()!=unsigned(n*n)) {
    e.reason="invalid_patch_dimensions_or_locality"; return e;
  }
  std::vector<double> values;
  for (const auto& v:p["rss_dbm"]) {
    if (!v.isNull() && !numeric(v)) {e.reason="nonfinite_patch_value"; return e;}
    values.push_back(v.isNull()?NAN:v.asDouble()); if (!v.isNull()) ++e.finite_count;
  }
  e.valid_patch=true;
  for (int y=0;y<n;++y) for (int x=0;x<n;++x) {
    const int k=y*n+x; if (!std::isfinite(values[k])) continue;
    const Eigen::Vector2d position=center+Eigen::Vector2d((x-n/2)*h,(y-n/2)*h);
    if ((position-center).norm()>radius+1e-9) continue;
    Json::Value c; c["center_xy"]=vector(position);c["rssi_dbm"]=values[k];c["support"]=1.;
    c["gradient_valid"]=false;c["in_aggregation_window"]=(position-ctx.local_xy).norm()<=aggregation_radius+1e-9;
    if (x>0 && y>0 && x<n-1 && y<n-1 && std::isfinite(values[k-1]) && std::isfinite(values[k+1]) &&
        std::isfinite(values[k-n]) && std::isfinite(values[k+n])) {
      Eigen::Vector2d g((values[k+1]-values[k-1])/(2*h),(values[k+n]-values[k-n])/(2*h));
      if (!g.allFinite()) {e.valid_patch=false;e.reason="nonfinite_gradient";return e;}
      c["gradient_valid"]=true;c["gradient_xy"]=vector(g);
      if(c["in_aggregation_window"].asBool()) {e.sum+=g;++e.stencil_count;}
    }
    e.cells.append(c);
  }
  e.usable=e.stencil_count>0 && e.sum.allFinite() && std::isfinite(e.sum.norm()) && e.sum.norm()>1e-12;
  e.reason=e.usable?"prior_map_central_difference_sum":e.stencil_count?"zero_gradient_local_planner_fallback":"no_complete_stencil_local_planner_fallback";
  return e;
}
inline Json::Value cue(const Json::Value& p, const Context& ctx, const std::string& source_id, const Estimate& e) {
  Json::Value c;
  c["schema"]="rssi_viewpoint_cue_v1";c["robot_id"]=ctx.robot;c["frame_id"]=ctx.frame;
  c["origin_epoch"]=Json::UInt64(ctx.epoch);c["origin_source_stamp_s"]=ctx.origin_stamp;
  c["rf_source_mode"]="fixed_anchor";c["rf_source_id"]=source_id;c["tx_source_type"]="fixed_anchor";
  c["input_semantics"]="simulated_prior_map_not_measured_RF";c["raw_source"]="radio_map_patch";
  c["map_id"]=p["map_id"];c["source_stamp_s"]=p["source_stamp_s"];c["stamp_s"]=ctx.now;
  c["own_pose_source_stamp_s"]=ctx.stamp;c["peer_pose_source_stamp_s"]=Json::Value();
  c["source_timestamp_semantics"]="local_patch_pose_timestamp_not_new_RF_measurement";
  c["usable"]=e.usable;c["reason"]=e.reason;c["vector_xy"]=e.usable?vector(e.sum):Json::Value();
  c["gradient_stencil_count"]=e.stencil_count;c["finite_cell_count"]=e.finite_count;
  // The 10 s validity is that of the TARE wire contract. The producer independently
  // invalidates stale spatial patches at 0.5s; it never holds them for 10s.
  c["validity_s"]=10.;c["patch_pose_validity_s"]=kPatchLifetimeS;
  c["lambda_rf"]=.5;c["effective_lambda"]=e.usable?.5:0.;
  c["statistical_gates_used"]=false;c["gradient_covariance"]=Json::Value();
  c["semantics"]="prior_field_ascent_not_guaranteed_anchor_bearing";
  return c;
}
}} // namespace
