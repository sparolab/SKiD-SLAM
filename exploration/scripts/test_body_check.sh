#!/usr/bin/env bash
# The calculation of the local planner's body check (body_check.h, which patches/aede.patch adds) with the bodies of the robots that drive the
# local planner's path: Scout and Husky, from skid_hardware/config/navigation/<platform>.yaml. Margin 0.10 m, room 0.3 m, 4 s ahead, as in configs/flow.env.
#   bash exploration/scripts/test_body_check.sh          (g++, no ROS)
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT
sed -n '/^+++ b\/src\/local_planner\/include\/body_check.h/,/^diff /p' "$here/../patches/aede.patch" | sed -n 's/^+//p' | sed 1d > "$t/body_check.h"
grep -q 'inline bool MeetsMate' "$t/body_check.h" || { echo 'FAIL: body_check.h is not in patches/aede.patch' >&2; exit 1; }
cat > "$t/test.cpp" <<'CPP'
#include "body_check.h"
#include <cstdio>
#include <cstdlib>
#include <string>
using namespace body_check;
int fail = 0;
void expect(bool ok, const std::string& what) { std::printf("%s: %s\n", ok ? "ok" : "FAIL", what.c_str()); if (!ok) fail = 1; }
std::vector<Point> line(double x0, double y0, double x1, double y1) {        // a wall or a way, a point every 2 cm
  std::vector<Point> out; const int n = int(std::hypot(x1 - x0, y1 - y0) / 0.02) + 1;
  for (int i = 0; i <= n; ++i) out.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n});
  return out;
}
std::vector<Pose> drive(double deg, double m = 1.0) {                       // straight on in this direction, along the first metre
  const double r = deg * M_PI / 180; return Motion(line(0, 0, 3 * std::cos(r), 3 * std::sin(r)), true, m);
}
int main(int argc, char** argv) {
  const std::string name = argv[1]; const double a = std::atof(argv[2]) / 2, b = std::atof(argv[3]) / 2, margin = 0.10, room = 0.3;
  auto clear = [&](const std::vector<Point>& seen, double deg) { return Clear(seen, drive(deg), a, b, margin); };
  auto gap = [&](const std::vector<Point>& seen, double deg) { return Gap(seen, drive(deg), a, b); };
  expect(clear({}, 0) && clear({}, 70), name + ": nothing in view, every way is clear");
  // a wall ahead: the front ends 1 m on, or one step of the motion (0.1 m) further. This is where the length of the body counts
  expect(clear(line(1 + a + 0.23, -1, 1 + a + 0.23, 1), 0) && !clear(line(1 + a + 0.07, -1, 1 + a + 0.07, 1), 0), name + ": a wall where the first metre ends: clear with 23 cm to spare, not with 7");
  // a wall beside it: the width counts
  expect(clear(line(0.5 + a, b + 0.13, 3, b + 0.13), 0) && !clear(line(0.5 + a, b + 0.07, 3, b + 0.07), 0), name + ": a wall that begins further on, 13 cm beside the way: clear; 7 cm: not");
  // a robot stands 0.15 m beside it: straight on is clear, a turn in place would bring the corner to it
  const Point beside{0, b + 0.15};
  expect(clear({beside}, 0) && !clear({beside}, 90), name + ": beside a standing robot it may go straight on, not turn to it");
  const Point behind{-a * 0.8, -(b + 0.12)};                                 // the corner behind swings out to the other side
  expect(clear({behind}, 0) && !clear({behind}, 60) && gap({behind}, 60) < 0.05, name + ": the corner behind counts when it turns away");
  // already nearer than 10 cm: along the wall or away from it, not nearer
  const std::vector<Point> close = line(-2, b + 0.05, 4, b + 0.05);
  expect(clear(close, 0) && !clear(close, 20), name + ": 5 cm from a wall it may drive along it, not toward it");
  // its own returns, more than 10 cm inside the body, are no obstacle
  expect(clear({{0, b - 0.15}}, 90), name + ": points well inside the body are its own");
  // room: a path that leaves less counts less, down to a fifth; speed only below half the room, down to 40 %
  expect(RoomWeight(room, room) == 1 && std::fabs(RoomWeight(0.15, room) - 0.6) < 1e-9 && std::fabs(RoomWeight(0, room) - 0.2) < 1e-9 && SpeedFactor(0.15, room) == 1 &&
         std::fabs(SpeedFactor(0.10, room) - 2.0 / 3) < 1e-9 && SpeedFactor(0, room) == 0.4, name + ": weight and speed by the room that is left");
  // a teammate that walks: 0.5 m/s across the way, 2 m ahead. Both would be there at the same time; one that goes away or comes later is no reason
  auto meets = [&](Mate m, double ahead) { return MeetsMate({m}, drive(0, 0.5 * ahead), a, b, margin, 0.5, 0.35, ahead); };
  expect(meets({2.0, -1.0, 0, 0.5, 0.6}, 4), name + ": it does not drive into the way of a teammate that crosses");
  expect(!meets({2.0, -1.0, 0, -0.5, 0.6}, 4) && !meets({2.0, -3.5, 0, 0.5, 0.6}, 4) && !meets({2.0, -1.0, 0, 0.5, 0.6}, 0.5), name + ": one that walks away, or that comes later than the time looked ahead, does not stop it");
  return fail;
}
CPP
g++ -std=c++11 -O1 -Wall -I "$t" "$t/test.cpp" -o "$t/test"
size() { sed -n "s/^  vehicle$2: *\([0-9.]*\).*/\1/p" "$here/../envs/common/ros1/skid_hardware/config/navigation/$1.yaml" | head -1; }
fail=0
for p in scout hercules_husky; do "$t/test" "$p $(size $p Length) x $(size $p Width) m" "$(size $p Length)" "$(size $p Width)" || fail=1; done
exit $fail
