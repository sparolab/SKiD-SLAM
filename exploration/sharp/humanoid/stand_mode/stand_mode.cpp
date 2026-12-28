#include "stand_mode.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

struct V3 { double x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(double s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(V3 a) { return std::sqrt(dot(a, a)); }

struct M3 { double m[9]; };
inline V3 operator*(const M3& A, V3 v) { const double* m = A.m; return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z}; }
inline M3 operator*(const M3& A, const M3& B) {
  M3 C;
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) { C.m[3 * i + j] = 0; for (int k = 0; k < 3; ++k) C.m[3 * i + j] += A.m[3 * i + k] * B.m[3 * k + j]; }
  return C;
}
inline V3 col(const M3& A, int j) { return {A.m[j], A.m[3 + j], A.m[6 + j]}; }
inline M3 fromQuat(const double* q) {
  const double n = 1 / std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), w = q[0] * n, x = q[1] * n, y = q[2] * n, z = q[3] * n;
  return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
}
inline M3 fromAxis(const double* a, double t) { const double s = std::sin(t / 2), q[4] = {std::cos(t / 2), s * a[0], s * a[1], s * a[2]}; return fromQuat(q); }

struct Link { int parent, joint; double pos[3], quat[4], axis[3], mass, com[3]; };
#include "h1_model.inc"
constexpr int kN = sizeof(kLinks) / sizeof(kLinks[0]);
constexpr int kLegs[10] = {0, 1, 3, 4, 7, 8, 11, 12, 15, 16};
constexpr int kUpper[9] = {2, 5, 6, 9, 10, 13, 14, 17, 18};
constexpr double kDefault[19] = {0, 0, 0, 0, 0, 0.28, 0.28, -0.28, -0.28, 0, 0, 0.79, 0.79, 0, 0, -0.52, -0.52, 0.52, 0.52};
constexpr V3 kSole{0.06, 0, -0.065};                 // middle of the sole in the ankle link
constexpr double kPi = 3.14159265358979323846;

// Settings, as tested
constexpr double kHeight = 0.93;                     // pelvis over the lower ankle [m]; lower bends the ankle to its stop on 15 deg uphill
constexpr double kHeel = -0.095, kToe = 0.08, kWide = 0.03;    // where the foot touches the ground, from the middle of the sole [m]: one point at the heel, a bar at the toe
constexpr double kAft = 0.105, kFore = 0.075;        // how far each foot may shift its force, heel and toe [m]; the ankle's friction and damping take about 1 cm of the heel side
constexpr double kInside = 0.0;                      // the rest point must lie so far inside the soles' area at the hand-over [m]: the policy may stand with its weight at the heels
constexpr double kStance = 0.02;                     // feet that moved so far [m] get a new stance when the rest point is as far inside and both carry
constexpr double kTilt = 20;                         // deg; the trunk leans back while a weight at the heels is brought forward
constexpr double kBlend = 0.8;                       // s, up to 0.8 s more when a leaning trunk has to be raised
constexpr double kC = 1.2, kI = 0.6, kO = 40, kZ = 30;  // centre of mass (times g / height), its integral, trunk, height
constexpr double kSoft = 0.3;                        // the legs follow the stance with this share of the joint gains: the feedback leads
constexpr double kLight = 0.05;                      // under this share of the weight a foot counts as in the air
constexpr double kSettle = 1.0, kLand = 2.5;         // s after the hand-over in which such a foot is set down, kLand if it has not touched the ground yet; later (a push) the robot has to step
constexpr double kSet = 50;                          // N at least, with which it is set down: a tenth of the weight is too little on Mars
constexpr double kAlone = 0.8;                       // s of waiting for a moment in which both feet carry; then one is enough
constexpr double kStop = 0.02, kGo = 0.05;           // raw command: stand at or under, walk at or over [m/s, rad/s]

bool solve(double* A, double* b, int n) {            // Gauss with pivots, A row-major n x n, result in b
  for (int c = 0; c < n; ++c) {
    int p = c;
    for (int r = c + 1; r < n; ++r) if (std::fabs(A[r * n + c]) > std::fabs(A[p * n + c])) p = r;
    if (std::fabs(A[p * n + c]) < 1e-12) return false;
    if (p != c) { for (int k = 0; k < n; ++k) std::swap(A[p * n + k], A[c * n + k]); std::swap(b[p], b[c]); }
    for (int r = c + 1; r < n; ++r) {
      const double f = A[r * n + c] / A[c * n + c];
      for (int k = c; k < n; ++k) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  for (int r = n - 1; r >= 0; --r) { for (int k = r + 1; k < n; ++k) b[r] -= A[r * n + k] * b[k]; b[r] /= A[r * n + r]; }
  return true;
}

struct Body {                                        // the robot's own model at one posture, world directions, origin at the pelvis (or `at`)
  V3 o[kN], axis[kN], c[kN], com, sole[2];
  M3 R[kN];
  double mass = 0;
  void set(const M3& base, const double* q, V3 at = {}) {
    V3 s;
    mass = 0;
    for (int i = 0; i < kN; ++i) {
      const Link& L = kLinks[i];
      if (L.parent < 0) { o[i] = at; R[i] = base; }
      else {
        const M3 A = R[L.parent] * fromQuat(L.quat);
        o[i] = o[L.parent] + R[L.parent] * V3{L.pos[0], L.pos[1], L.pos[2]};
        axis[i] = A * V3{L.axis[0], L.axis[1], L.axis[2]};
        R[i] = A * fromAxis(L.axis, q[L.joint]);
      }
      c[i] = o[i] + R[i] * V3{L.com[0], L.com[1], L.com[2]};
      s = s + L.mass * c[i];
      mass += L.mass;
    }
    com = (1 / mass) * s;
    for (int k = 0; k < 2; ++k) sole[k] = o[kFeet[k]] + R[kFeet[k]] * kSole;
  }
  void jacobian(int link, V3 p, V3* lin, V3* rot) const {   // columns of the 19 joints
    for (int j = 0; j < 19; ++j) lin[j] = rot[j] = {};
    for (int i = link; kLinks[i].parent >= 0; i = kLinks[i].parent) { rot[kLinks[i].joint] = axis[i]; lin[kLinks[i].joint] = cross(axis[i], p - o[i]); }
  }
  void comJacobian(V3* J) const {
    V3 s[kN];
    double m[kN];
    for (int i = 0; i < kN; ++i) { s[i] = kLinks[i].mass * c[i]; m[i] = kLinks[i].mass; }
    for (int i = kN - 1; i > 0; --i) { s[kLinks[i].parent] = s[kLinks[i].parent] + s[i]; m[kLinks[i].parent] += m[i]; }
    for (int i = 1; i < kN; ++i) J[kLinks[i].joint] = (1 / mass) * cross(axis[i], s[i] - m[i] * o[i]);
  }
};

}  // namespace

struct H1Stand {
  double g, t = 0, T = kBlend, asked = 0, rest = 9, z0 = 0;
  bool on = false, landed[2] = {};                  // landed: the foot has carried since the hand-over
  int outs = 0, firm = 0;                            // firm: steps in a row on the ground, not in a hop
  double q1[19], q2[19], sum[2] = {0, 0};
  V3 c0, lean0, gap0;

  struct State { Body b; M3 R; V3 off, v, mid; };

  double weight() const {
    double m = 0;
    for (const Link& l : kLinks) m += l.mass;
    return m * g;
  }

  State state(const double* quat, const double* gyro, const double* q, const double* qd, const double* load) const {
    State s;
    s.R = fromQuat(quat);
    s.b.set(s.R, q);
    const V3 w = s.R * V3{gyro[0], gyro[1], gyro[2]};
    V3 J[19], r[19], v = cross(w, s.b.com), vf;
    double carry = 0;
    s.b.comJacobian(J);
    for (int j = 0; j < 19; ++j) v = v + qd[j] * J[j];
    for (int k = 0; k < 2; ++k) {
      s.b.jacobian(kFeet[k], s.b.sole[k], J, r);
      V3 u = cross(w, s.b.sole[k]);
      for (int j = 0; j < 19; ++j) u = u + qd[j] * J[j];
      const double c = std::min(load[k], 0.25 * weight()) + 1e-3;    // against the feet that carry, a hanging one says nothing
      vf = vf + c * u;
      carry += c;
    }
    vf = (1 / carry) * vf;
    s.v = v - vf;
    s.mid = 0.5 * (s.b.sole[0] + s.b.sole[1]);
    s.off = s.b.com - s.mid;
    return s;
  }

  static V3 leanOf(const M3& R) { return cross(col(R, 2), V3{0, 0, 1}); }

  /** Joint angles with the feet as they stand, the trunk upright, the centre of mass over the middle of the soles. */
  static void stance(const State& s, const double* q, double* out) {
    const M3 F0[2] = {s.b.R[kFeet[0]], s.b.R[kFeet[1]]};
    const V3 p0[2] = {s.b.sole[0], s.b.sole[1]}, f = col(F0[0], 0) + col(F0[1], 0);
    const double yaw = std::atan2(f.y, f.x), qy[4] = {std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)}, z = std::min(p0[0].z, p0[1].z) + 0.065 + kHeight;
    const M3 B = fromQuat(qy);
    V3 at{s.mid.x, s.mid.y, z};
    std::memcpy(out, q, 19 * sizeof(double));
    for (int j : kUpper) out[j] = kDefault[j];
    Body b;
    constexpr int N = 13, K = 15;                    // unknown: pelvis position, 10 leg joints
    for (int it = 0; it < 40; ++it) {
      b.set(B, out, at);
      double A[K][N] = {}, e[K] = {};
      V3 J[19], r[19];
      int row = 0;
      auto line = [&](double w, V3 dir, const V3* Jc, V3 err, bool base) {
        if (base) { A[row][0] = w * dir.x; A[row][1] = w * dir.y; A[row][2] = w * dir.z; }
        for (int j = 0; j < 10; ++j) A[row][3 + j] = w * dot(dir, Jc[kLegs[j]]);
        e[row++] = w * dot(dir, err);
      };
      const V3 X[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
      for (int k = 0; k < 2; ++k) {
        b.jacobian(kFeet[k], b.sole[k], J, r);
        const M3& Rk = b.R[kFeet[k]];
        const V3 turn = 0.5 * (cross(col(Rk, 0), col(F0[k], 0)) + cross(col(Rk, 1), col(F0[k], 1)) + cross(col(Rk, 2), col(F0[k], 2)));
        for (V3 d : X) line(20, d, J, p0[k] - b.sole[k], true);
        for (V3 d : X) line(4, d, r, turn, false);
      }
      b.comJacobian(J);
      for (int i = 0; i < 2; ++i) line(10, X[i], J, s.mid - b.com, true);
      A[row][2] = 5; e[row++] = 5 * (z - at.z);
      double H[N * N] = {}, x[N] = {};
      for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) for (int k = 0; k < row; ++k) H[i * N + j] += A[k][i] * A[k][j];
        H[i * N + i] += 1e-3;
        for (int k = 0; k < row; ++k) x[i] += A[k][i] * e[k];
      }
      if (!solve(H, x, N)) break;
      at = at + V3{x[0], x[1], x[2]};
      double most = 0;
      for (int j = 0; j < 10; ++j) { const int l = kLegs[j]; out[l] = std::min(std::max(out[l] + x[3 + j], kLow[l] + 0.03), kHigh[l] - 0.03); }
      for (double v : x) most = std::max(most, std::fabs(v));
      if (most < 1e-5) break;
    }
  }

  void start(const State& s, const double* q) {
    t = 0;
    sum[0] = sum[1] = 0;
    landed[0] = landed[1] = false;
    std::memcpy(q1, q, sizeof(q1));
    c0 = s.off;
    lean0 = leanOf(s.R);
    T = kBlend + 0.8 * std::min(norm(lean0) / 0.5, 1.0);
    stance(s, q, q2);
    Body b;
    const double one[4] = {1, 0, 0, 0};
    b.set(fromQuat(one), q2);
    z0 = b.com.z - 0.5 * (b.sole[0].z + b.sole[1].z);
  }

  double blend() const { const double s = std::min(t / T, 1.0); return s * s * (3 - 2 * s); }

  /** How far inside the area of both soles the point lies where the robot would come to rest [m]; negative: outside. */
  double inside(const State& s) const {
    const double w = std::sqrt(g / std::max(s.off.z, 0.5)), x = s.b.com.x + s.v.x / w, y = s.b.com.y + s.v.y / w;
    struct P { double x, y; } p[6], h[13];
    int n = 0;
    for (int k = 0; k < 2; ++k) for (V3 a : {V3{kHeel, 0, 0}, V3{kToe, -kWide, 0}, V3{kToe, kWide, 0}}) { const V3 u = s.b.sole[k] + s.b.R[kFeet[k]] * a; p[n++] = {u.x, u.y}; }
    std::sort(p, p + 6, [](const P& a, const P& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    auto turn = [](const P& a, const P& b, const P& c) { return (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x); };
    n = 0;
    for (int i = 0; i < 6; ++i) { while (n > 1 && turn(h[n - 2], h[n - 1], p[i]) <= 0) --n; h[n++] = p[i]; }
    for (int i = 4, low = n + 1; i >= 0; --i) { while (n >= low && turn(h[n - 2], h[n - 1], p[i]) <= 0) --n; h[n++] = p[i]; }
    double d = 1e9;
    for (int i = 0; i + 1 < n; ++i) {
      const double ex = h[i + 1].x - h[i].x, ey = h[i + 1].y - h[i].y, l = std::hypot(ex, ey);
      if (l > 1e-9) d = std::min(d, (ex * (y - h[i].y) - ey * (x - h[i].x)) / l);
    }
    return d;
  }

  void hold(const State& s, const double* gyro, const double* q, const double* qd, const double* load, double dt, double* target) {
    t += dt;
    const double a = blend(), w2 = g / std::max(s.off.z, 0.5), k = kC * w2, M = s.b.mass;
    const double from = std::max(1 - t / 0.3, 0.0);          // quickly to the middle: on an uphill stand it begins over the heels
    const double off[2] = {s.off.x - from * c0.x, s.off.y - from * c0.y}, v[2] = {s.v.x, s.v.y};
    double F[6], acc[2];
    for (int i = 0; i < 2; ++i) {
      sum[i] = std::min(std::max(sum[i] + off[i] * dt, -0.05), 0.05);
      acc[i] = -k * off[i] - kI * k * sum[i] - 1.8 * std::sqrt(k + w2) * v[i];
      F[i] = M * std::min(std::max(acc[i], -0.25 * g), 0.25 * g);
    }
    const double up = kZ * ((1 - a) * c0.z + a * z0 - s.off.z) - 1.6 * std::sqrt(kZ) * s.v.z;
    F[2] = M * g + M * std::min(std::max(up, -0.3 * g), 0.3 * g);
    const V3 tilt = leanOf(s.R) - (1 - a) * lean0, w = s.R * V3{gyro[0], gyro[1], gyro[2]}, mo = 6.0 * (kO * tilt - 1.6 * std::sqrt(kO) * w);
    F[3] = mo.x; F[4] = mo.y; F[5] = 0;
    // the feet's forces (3 + 3) and a moment about each ankle's axis that give F and the moment about the centre of mass
    const V3 y[2] = {col(s.b.R[kFeet[0]], 1), col(s.b.R[kFeet[1]], 1)};
    double A[6][8] = {};
    for (int f = 0; f < 2; ++f) {
      const V3 r = s.b.sole[f] - s.b.com;
      const double S[9] = {0, -r.z, r.y, r.z, 0, -r.x, -r.y, r.x, 0}, yy[3] = {y[f].x, y[f].y, y[f].z};
      for (int i = 0; i < 3; ++i) { A[i][3 * f + i] = 1; for (int j = 0; j < 3; ++j) A[3 + i][3 * f + j] = S[3 * i + j]; A[3 + i][6 + f] = yy[i]; }
    }
    const double W[6] = {1, 1, 1, 3, 3, 1}, light = kLight * M * g, set = std::max(0.1 * M * g, kSet);
    double reg[8] = {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 3e-2, 3e-2}, x0[8] = {0, 0, F[2] / 2, 0, 0, F[2] / 2, 0, 0};
    for (int f = 0; f < 2; ++f) landed[f] = landed[f] || load[f] >= light;
    for (int f = 0; f < 2; ++f)
      if ((t < kSettle || (!landed[f] && t < kLand)) && load[f] < light && load[1 - f] >= light) {   // a foot in the air is only set down; the other one carries
        x0[3 * f + 2] = set;
        x0[5 - 3 * f] = F[2] - set;
        reg[3 * f] = reg[3 * f + 1] = reg[3 * f + 2] = reg[6 + f] = 1e3;
      }
    double H[64] = {}, x[8] = {};
    for (int i = 0; i < 6; ++i) {
      double e = F[i];
      for (int j = 0; j < 8; ++j) e -= A[i][j] * x0[j];
      for (int j = 0; j < 8; ++j) { x[j] += W[i] * W[i] * A[i][j] * e; for (int l = 0; l < 8; ++l) H[8 * j + l] += W[i] * W[i] * A[i][j] * A[i][l]; }
    }
    for (int j = 0; j < 8; ++j) H[9 * j] += reg[j];
    if (!solve(H, x, 8)) std::fill(x, x + 8, 0.0);
    for (int j = 0; j < 8; ++j) x[j] += x0[j];
    for (int f = 0; f < 2; ++f) { const double n = std::max(x[3 * f + 2], 0.0); x[6 + f] = std::min(std::max(x[6 + f], -kFore * n), kAft * n); }
    // joint torques: the links' weight less what the ground gives; then as targets of the joint PD
    V3 J[19], r[19];
    double tau[19];
    s.b.comJacobian(J);
    for (int j = 0; j < 19; ++j) tau[j] = M * g * J[j].z;
    for (int f = 0; f < 2; ++f) {
      s.b.jacobian(kFeet[f], s.b.sole[f], J, r);
      const V3 fo{x[3 * f], x[3 * f + 1], x[3 * f + 2]};
      for (int j = 0; j < 19; ++j) tau[j] -= dot(J[j], fo) + dot(r[j], y[f]) * x[6 + f];
    }
    bool leg[19] = {};
    for (int j : kLegs) leg[j] = true;
    for (int j = 0; j < 19; ++j) {
      const double ref = q1[j] + a * (q2[j] - q1[j]);
      const double total = std::min(std::max((leg[j] ? kSoft : 1.0) * kKp[j] * (ref - q[j]) + tau[j] - kKd[j] * qd[j], -kLimit[j]), kLimit[j]);
      target[j] = q[j] + (total + kKd[j] * qd[j]) / kKp[j];
    }
  }

  int step(double dt, double v, double w, const double* quat, const double* gyro, const double* q, const double* qd, const double* load, double* target) {
    const double c = std::max(std::fabs(v), std::fabs(w));
    asked = c <= kStop ? asked + dt : 0.0;
    rest += dt;
    const double carried = (load[0] + load[1]) / weight();
    const bool both = std::min(load[0], load[1]) >= kLight * weight();
    firm = carried > 0.5 && carried < 1.6 && (both || std::min(asked, rest - 1.0) >= kAlone) ? firm + 1 : 0;
    if (!on && !(asked >= 0.2 && rest >= 1.0 && firm >= 2)) return 0;
    const State s = state(quat, gyro, q, qd, load);
    const double in = inside(s), tilt = std::acos(std::min(std::max(s.R.m[8], -1.0), 1.0));
    const V3 gap = s.b.sole[0] - s.b.sole[1];
    if (on) {
      if (t < T && norm(gap - gap0) <= 0.10) gap0 = gap;         // the feet may still settle
      const double moved = norm(gap - gap0);
      double still = 0;
      for (int j = 0; j < 19; ++j) still += std::fabs(qd[j]) / 19;
      const bool crept = moved > 0.02 && moved < 0.04 && still < 0.1, turned = moved > kStance && moved < 0.10 && in > kStance && both;
      const bool again = t > T && (crept || turned);               // feet that crept apart or turned on the heels: a new stance without a step
      if (again) { gap0 = gap; start(s, q); }
      const double limit = kTilt * kPi / 180 + (1 - blend()) * (std::asin(std::min(norm(lean0), 1.0)) + 0.2);
      const bool out = tilt > limit || in < (t < 0.3 ? -0.10 : t < 1.0 ? -0.05 : -0.02) || (moved > 0.04 && !again && (both || t >= kLand));
      if (out || c >= kGo) { on = false; rest = out ? 0.0 : 9.0; outs += out; return 2; }
    } else {
      const double twist = std::acos(std::min(std::max(dot(col(s.b.R[kFeet[0]], 2), col(s.b.R[kFeet[1]], 2)), -1.0), 1.0));
      const double late = std::min(asked, rest - 1.0) - kAlone;    // the longer the policy offers no good moment, the less is asked for: no state may keep the mode out for good
      const double least = late < 0 ? kInside : std::max(kInside - 0.01 * late, -0.03), most = late < 0 ? 10.0 : std::min(25.0 + 10.0 * late, 45.0);
      if (!(tilt < 38 * kPi / 180 && in > least && twist < most * kPi / 180)) return 0;
      on = true;
      gap0 = gap;
      start(s, q);
    }
    hold(s, gyro, q, qd, load, dt, target);
    return 1;
  }
};

extern "C" {
H1Stand* h1_stand_new(double gravity) { H1Stand* s = new H1Stand; s->g = gravity; return s; }
void h1_stand_delete(H1Stand* s) { delete s; }
void h1_stand_reset(H1Stand* s) { const double g = s->g; *s = H1Stand(); s->g = g; }
int h1_stand_step(H1Stand* s, double dt, double v, double w, const double quat[4], const double gyro[3], const double q[19], const double qd[19], const double load[2], double target[19]) {
  return s->step(dt, v, w, quat, gyro, q, qd, load, target);
}
void h1_stand_action(const double target[19], const double d[19], double action[19]) { for (int j = 0; j < 19; ++j) action[j] = std::min(std::max((target[j] - d[j]) / 0.5, -5.0), 5.0); }
void h1_stand_info(const H1Stand* s, double* seconds, int* ways_out) { *seconds = s->on ? s->t : 0.0; *ways_out = s->outs; }
}
