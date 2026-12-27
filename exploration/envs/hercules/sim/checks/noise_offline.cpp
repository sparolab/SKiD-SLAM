// noise_offline.cpp: offline test of HerculesNoise.h. g++ -O2 -std=c++14; prints lines "name value ..." read by noise_test_offline.py
#include "HerculesNoise.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
using namespace hercules_noise;
int main(int argc, char** argv)
{
    const double dt = 0.005;
    if (argc > 1) { // start bias of robot argv[2] for seed argv[1] with std argv[3] argv[4]
        ImuParams p; p.enabled = true; p.gyro_bias_std = atof(argv[3]); p.acc_bias_std = atof(argv[4]);
        ImuNoise n; n.init(p, strtoull(argv[1], 0, 10), atoi(argv[2]));
        for (double b : n.bias()) printf("%.17g ", b);
        printf("\n"); return 0;
    }
    { // NZ1
        ImuParams p; p.enabled = true; p.gyro_density = 1; p.acc_density = 2;
        ImuNoise n; n.init(p, 5, 1);
        const int N = 1000000; double s2[6] = {}, c1[6] = {}, prev[6] = {};
        for (int k = 0; k < N; ++k) { std::array<double, 6> v{}; n.apply(v, dt); for (int i = 0; i < 6; ++i) { s2[i] += v[i] * v[i]; c1[i] += v[i] * prev[i]; prev[i] = v[i]; } }
        for (int i = 0; i < 6; ++i) printf("white %d ratio %.6f lag1 %.6f\n", i, std::sqrt(s2[i] / N) / ((i < 3 ? 1 : 2) / std::sqrt(dt)), c1[i] / s2[i]);
    }
    { // NZ2: 2000 seeds, 600 s
        const int S = 2000, T[4] = { 200, 2000, 20000, 120000 }; double s2[2][4] = {}, m[2][4] = {};
        for (int s = 0; s < S; ++s) {
            ImuParams p; p.enabled = true; p.gyro_bias_walk = 1; p.acc_bias_walk = 3;
            ImuNoise n; n.init(p, 1000 + s, 1 + s % 3); int j = 0;
            for (int k = 1; k <= T[3]; ++k) { std::array<double, 6> v{}; n.apply(v, dt); if (k == T[j]) { for (int i = 0; i < 6; ++i) { const double b = n.bias()[i]; s2[i / 3][j] += b * b; m[i / 3][j] += b; } ++j; } }
        }
        for (int g = 0; g < 2; ++g) for (int j = 0; j < 4; ++j) { const double t = T[j] * dt, sd = std::sqrt(s2[g][j] / (3 * S)); printf("walk %d t %.0f ratio %.5f mean_se %.3f\n", g, t, sd / ((g ? 3 : 1) * std::sqrt(t)), m[g][j] / (3 * S) / (sd / std::sqrt(3.0 * S))); }
    }
    { // NZ3: 10000 seeds
        const int S = 10000; double s2[6] = {}, m[6] = {};
        for (int s = 0; s < S; ++s) { ImuParams p; p.enabled = true; p.gyro_bias_std = 1; p.acc_bias_std = 2; ImuNoise n; n.init(p, s, 2); for (int i = 0; i < 6; ++i) { m[i] += n.bias()[i]; s2[i] += n.bias()[i] * n.bias()[i]; } }
        for (int i = 0; i < 6; ++i) { const double sd = std::sqrt(s2[i] / S); printf("start %d ratio %.5f mean_se %.3f\n", i, sd / (i < 3 ? 1 : 2), m[i] / S / (sd / std::sqrt(double(S)))); }
        ImuParams p; p.enabled = true; p.gyro_bias = { { .1, .2, .3 } }; p.acc_bias = { { 1, 2, 3 } }; ImuNoise n; n.init(p, 1, 1);
        printf("constant %d\n", n.bias() == std::array<double, 6>{ { .1, .2, .3, 1, 2, 3 } });
    }
}
