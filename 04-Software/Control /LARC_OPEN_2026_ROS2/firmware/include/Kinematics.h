// X-drive omni kinematics: the same maths as ros2_ws/src/larc_core/larc_core/kinematics.py.
// Wheel order 0 UL, 1 UR, 2 LL, 3 LR; angles 135, 45, -135, -45 deg; rows A_i = [cos a, sin a, -R].
// test/test_native checks a vector table produced by kinematics.py.
//
// Two rpm units exist on this robot (docs/HARDWARE_MAP.md "ppr mismatch"):
//   physical rpm   = counts / odomPpr           (odomPpr 475/482/495/475: one wheel turn, quadrature edges)
//   controller rpm = counts / (4 * pidPpr)      (pidPpr 190/188/188/189: the units every wheel gain was tuned in)
// The wheel PID keeps controller units so the tuned gains carry over unchanged.
#pragma once
#include <math.h>
#include <stdint.h>

namespace kin {

constexpr float kPi = 3.14159265358979f;

struct Geometry {
    float angleDeg[4] = {135.0f, 45.0f, -135.0f, -45.0f};
    float wheelDiameter = 0.109f;
    float rotRadius = 0.2121f;   // 0.15 * sqrt(2)
};

inline void rows(const Geometry &g, float A[4][3]) {
    for (int i = 0; i < 4; i++) {
        const float a = g.angleDeg[i] * kPi / 180.0f;
        A[i][0] = cosf(a);
        A[i][1] = sinf(a);
        A[i][2] = -g.rotRadius;
    }
}

// Body twist (m/s, m/s, rad/s, ROS convention: x forward, y left, z CCW) -> physical wheel rpm (unclamped).
inline void inverseRpm(const Geometry &g, float vx, float vy, float wz, float rpm[4]) {
    float A[4][3];
    rows(g, A);
    for (int i = 0; i < 4; i++) {
        const float v = A[i][0] * vx + A[i][1] * vy + A[i][2] * wz;
        rpm[i] = v / (kPi * g.wheelDiameter) * 60.0f;
    }
}

// Scale all four together so the largest magnitude is <= maxAbs (keeps the direction of motion).
inline float scaleToMax(float v[4], float maxAbs) {
    float m = 0.0f;
    for (int i = 0; i < 4; i++) m = fmaxf(m, fabsf(v[i]));
    if (m > maxAbs && m > 0.0f) {
        const float k = maxAbs / m;
        for (int i = 0; i < 4; i++) v[i] *= k;
        return k;
    }
    return 1.0f;
}

inline float physToCtrl(float rpmPhys, float odomPpr, float pidPpr) { return rpmPhys * odomPpr / (4.0f * pidPpr); }
inline float ctrlToPhys(float rpmCtrl, float odomPpr, float pidPpr) { return rpmCtrl * 4.0f * pidPpr / odomPpr; }

// Wheel surface displacements (m) -> body displacement (dx, dy, dtheta): exact pseudo-inverse of the rows.
inline void forward(const Geometry &g, const float d[4], float out[3]) {
    float A[4][3];
    rows(g, A);
    // normal equations: (A^T A) b = A^T d
    float M[3][3] = {{0}}, r[3] = {0};
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) {
            r[j] += A[i][j] * d[i];
            for (int k = 0; k < 3; k++) M[j][k] += A[i][j] * A[i][k];
        }
    const float det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) -
                      M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
                      M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    float inv[3][3];
    inv[0][0] = (M[1][1] * M[2][2] - M[1][2] * M[2][1]) / det;
    inv[0][1] = (M[0][2] * M[2][1] - M[0][1] * M[2][2]) / det;
    inv[0][2] = (M[0][1] * M[1][2] - M[0][2] * M[1][1]) / det;
    inv[1][0] = (M[1][2] * M[2][0] - M[1][0] * M[2][2]) / det;
    inv[1][1] = (M[0][0] * M[2][2] - M[0][2] * M[2][0]) / det;
    inv[1][2] = (M[0][2] * M[1][0] - M[0][0] * M[1][2]) / det;
    inv[2][0] = (M[1][0] * M[2][1] - M[1][1] * M[2][0]) / det;
    inv[2][1] = (M[0][1] * M[2][0] - M[0][0] * M[2][1]) / det;
    inv[2][2] = (M[0][0] * M[1][1] - M[0][1] * M[1][0]) / det;
    for (int j = 0; j < 3; j++) out[j] = inv[j][0] * r[0] + inv[j][1] * r[1] + inv[j][2] * r[2];
}

}  // namespace kin
