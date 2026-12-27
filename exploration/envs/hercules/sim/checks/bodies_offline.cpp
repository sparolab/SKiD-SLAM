// bodies_offline.cpp: reads "cyl hx hy hz px py pz qw qx qy qz" twice per line, prints the gap (HerculesBodies.h)
#include "HerculesBodies.h"
#include <cstdio>
using namespace hercules_bodies;
int main()
{
    double v[22];
    while (true) {
        for (double& x : v) if (scanf("%lf", &x) != 1) return 0;
        Body b[2];
        for (int i = 0; i < 2; ++i) { const double* q = v + 11 * i; b[i].cylinder = q[0] != 0; b[i].half = { q[1], q[2], q[3] }; b[i].pose({ q[4], q[5], q[6] }, q[7], q[8], q[9], q[10]); }
        printf("%.12g\n", gap(b[0], b[1]));
    }
}
