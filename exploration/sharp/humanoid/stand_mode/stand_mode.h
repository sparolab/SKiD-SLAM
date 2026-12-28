// Stand mode for the Unitree H1, without learning, for MARE's plugin (compiled in) and MarsLab's humanoid.py (through stand_mode.py).
// On a zero raw command the walking policy finishes its step; then this controller raises the trunk, brings the centre of mass over the feet and holds it there.
// It uses what the robot measures: attitude and rates of the pelvis, joint angles and speeds, the size of gravity, whether each foot carries load.
#pragma once
#ifdef __cplusplus
extern "C" {
#endif

typedef struct H1Stand H1Stand;

H1Stand* h1_stand_new(double gravity);     // m/s^2
void h1_stand_delete(H1Stand*);
void h1_stand_reset(H1Stand*);             // after the robot was placed anew

// Call at every control step (0.02 s) before the policy.
//   v, w       raw command [m/s, rad/s], before ramps, speed and heading corrections; 0 after the command timeout
//   quat       pelvis attitude, w x y z;  gyro: its rates in its own frame [rad/s]
//   q, qd      joint angles and speeds in the policy's order [rad, rad/s]
//   load       contact force of the left and right foot [N]
//   target     out: targets of the joint PD (kp, kd of h1.xml), only when the return value is 1
// Returns 1: hold with `target`, do not run the policy.  0: run the policy.
//         2: run the policy, and start its command handling anew first (ramp, speed correction, heading = present heading).
int h1_stand_step(H1Stand*, double dt, double v, double w, const double quat[4], const double gyro[3], const double q[19], const double qd[19], const double load[2],
                  double target[19]);

// What the policy must see as its last action after `target` was applied: (target - default) / 0.5, within +-5.
void h1_stand_action(const double target[19], const double default_pose[19], double action[19]);

// For logs: seconds in the present mode, ways out so far (a limit was passed and the policy had to catch the robot).
void h1_stand_info(const H1Stand*, double* seconds, int* ways_out);

#ifdef __cplusplus
}
#endif
