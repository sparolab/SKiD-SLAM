// From sparolab/Hexplore fed155c, ros1/server/merge/hexplore_commerge/include/hexplore_commerge/inlierpp_uplink.hpp
// (hogyun2, 3b828b0); only the namespace changed. Needs InLiER (SKID_WITH_INLIER) and zlib.
#pragma once
// Robot side of Commerge++'s InLiER uplink (sparolab/Commerge, branch commergepp: commergepp.inlier): one keyframe as
// an InLiER++ PROTOCOL v1 payload, written to the format commergepp.inlier.protocol.parse reads, for a
// non-incremental stream (uplink: {incremental: false, residual_bits: bits}):
//
//   ULEB128 keyframe id | pose: rotation vector + translation, 6 float32 LE | ground plane (gz, gx, gy), 3 float32 LE
//   | raw-deflated LEB128 gaps of the sorted token ids | residual codes: 3 per token (range, azimuth, height), `bits`
//   bits each, MSB first, zero padded to a byte
//
// A residual code places a keypoint inside its token's bin in 2^bits steps, so the server rebuilds the keypoints
// from the tokens. No ROS. The same bytes as tools/uplink_v1.py of the hand-in (checked against InLiER++'s fixture).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <stdexcept>
#include <vector>
#include <Eigen/Geometry>
#include <zlib.h>
#include <inlier_core/config.hpp>
#include <inlier_core/token.hpp>
#include <inlier_core/types.hpp>

namespace skid_slam {
namespace replay {
namespace uplink {
using Bytes=std::vector<std::uint8_t>;
inline constexpr int kVersion=1;
inline void uleb(Bytes& out,std::uint64_t v) {
  do {std::uint8_t b=v&0x7F;v>>=7;out.push_back(b|(v?0x80:0));} while(v);
}
inline void f32(Bytes& out,double v) {
  const float f=float(v);std::uint8_t b[4];std::memcpy(b,&f,4);out.insert(out.end(),b,b+4);   // little-endian hosts
}
inline void pose(Bytes& out,const Eigen::Matrix4d& T) {
  const Eigen::AngleAxisd a(Eigen::Matrix3d(T.topLeftCorner<3,3>()));
  const Eigen::Vector3d r=a.angle()*a.axis();
  for(int i=0;i<3;++i)f32(out,r[i]);
  for(int i=0;i<3;++i)f32(out,T(i,3));
}
// (gz, gx, gy) of the plane z = gz + gx x + gy y (sensor frame) that InLiER's T_ground levels.
inline std::array<double,3> plane(const Eigen::Matrix4d& T_ground) {
  const double nx=T_ground(2,0),ny=T_ground(2,1),nz=T_ground(2,2),d=T_ground(2,3);
  if(!(std::abs(nz)>1e-9))throw std::runtime_error("uplink: vertical ground plane");
  return {{-d/nz,-nx/nz,-ny/nz}};
}
inline Bytes deflateRaw(const Bytes& raw) {
  z_stream s{};
  if(deflateInit2(&s,9,Z_DEFLATED,-15,8,Z_DEFAULT_STRATEGY)!=Z_OK)throw std::runtime_error("uplink: deflateInit2");
  Bytes out(deflateBound(&s,raw.size())+16);
  s.next_in=const_cast<Bytef*>(raw.data());s.avail_in=uInt(raw.size());s.next_out=out.data();s.avail_out=uInt(out.size());
  const int rc=deflate(&s,Z_FINISH);const std::size_t n=s.total_out;deflateEnd(&s);
  if(rc!=Z_STREAM_END)throw std::runtime_error("uplink: deflate");
  out.resize(n);return out;
}
// CRC-32 of what a server must share with the robot to decode its stream ("stream key").
inline std::uint32_t streamKey(int bits,bool incremental,const inlier::InLiERConfig& g) {
  Bytes b{std::uint8_t(kVersion),std::uint8_t(bits),std::uint8_t(incremental)};
  for(int v:{g.N_h,g.N_r,g.N_s,g.N_a}){const std::uint16_t u=std::uint16_t(v);std::uint8_t x[2];std::memcpy(x,&u,2);b.insert(b.end(),x,x+2);}
  for(double v:{g.z_min,g.z_max,g.r_max,g.xy_max}){std::uint8_t x[8];std::memcpy(x,&v,8);b.insert(b.end(),x,x+8);}
  return std::uint32_t(crc32(0L,b.data(),uInt(b.size())));
}
// One keyframe: id k, sensor pose in the robot's own map, InLiER's keypoints (sensor frame, with T_ground) and their
// tokens in the encoder's order. bits: residual bits per coordinate, 0-8.
inline Bytes payload(std::uint64_t k,const Eigen::Matrix4d& T_ws,const inlier::Keypoints& kp,
                     const std::vector<std::uint64_t>& tokens,int bits,const inlier::InLiERConfig& g) {
  if(bits<0||bits>8)throw std::runtime_error("uplink: residual bits are 0-8");
  if(kp.p.rows()!=long(tokens.size()))throw std::runtime_error("uplink: keypoints and tokens differ in number");
  Bytes out;uleb(out,k);pose(out,T_ws);
  for(double v:plane(kp.T_ground))f32(out,v);
  std::vector<std::size_t> order(tokens.size());std::iota(order.begin(),order.end(),std::size_t{0});
  std::stable_sort(order.begin(),order.end(),[&](std::size_t a,std::size_t b){return tokens[a]<tokens[b];});
  Bytes gaps;std::uint64_t last=0;
  for(std::size_t i:order){uleb(gaps,tokens[i]-last);last=tokens[i];}
  const Bytes packed=deflateRaw(gaps);out.insert(out.end(),packed.begin(),packed.end());
  if(!bits||tokens.empty())return out;
  const int Nr=g.N_r,Ns=std::max(1,g.N_s),Na=std::max(1,g.N_a);
  const double rw=std::min(g.r_max,g.xy_max)/Nr,aw=inlier::kTwoPi/Na,zw=(g.z_max-g.z_min)/g.N_h;
  const Eigen::Matrix3d R=kp.T_ground.topLeftCorner<3,3>();const Eigen::Vector3d t=kp.T_ground.topRightCorner<3,1>();
  const int steps=1<<bits;std::uint32_t acc=0;int filled=0;
  const auto put=[&](double fraction) {
    const int code=int(std::clamp(std::floor(fraction*steps),0.,double(steps-1)));
    acc=(acc<<bits)|std::uint32_t(code);filled+=bits;
    while(filled>=8){out.push_back(std::uint8_t(acc>>(filled-8)));filled-=8;acc&=(1u<<filled)-1u;}
  };
  for(std::size_t i:order) {
    const inlier::TokenBins b=inlier::UnpackToken(std::int64_t(tokens[i]),Nr,Ns,Na);
    const Eigen::Vector3d a=R*kp.p.row(long(i)).transpose()+t;
    const double r=double(float(std::sqrt(a.x()*a.x()+a.y()*a.y())));
    const double az=inlier::NumpyMod(inlier::NumpyMod(std::atan2(a.y(),a.x())+M_PI,inlier::kTwoPi)+aw/2,inlier::kTwoPi);
    const double z=std::clamp(a.z(),g.z_min,g.z_max);
    put(r/rw-double(b.rb));put(az/aw-double(b.ab));put((z-g.z_min)/zw-double(b.hb));
  }
  if(filled)out.push_back(std::uint8_t(acc<<(8-filled)));
  return out;
}
}  // namespace uplink
}  // namespace replay
}  // namespace skid_slam
