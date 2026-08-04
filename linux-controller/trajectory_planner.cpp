// trajectory_planner.cpp
#include "trajectory_planner.h"
#include <cmath>
const double EPS = 1e-6;
/**
 * 五次多项式轨迹规划公式：
 * 设起点状态为 (p0, v0, a0)，终点状态为 (pf, vf, af)，总时长 T
 * 则轨迹为：
 *   θ(t)   = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5
 *   θ'(t)  = a1 + 2*a2*t + 3*a3*t^2 + 4*a4*t^3 + 5*a5*t^4
 *   θ''(t) = 2*a2 + 6*a3*t + 12*a4*t^2 + 20*a5*t^3
 *
 * 系数计算如下：
 *   a0 = p0
 *   a1 = v0
 *   a2 = a0 / 2
 *   通过约束条件可以得求解得到方程
 *   a3 = (20*pf - 20*p0 - (8*vf + 12*v0)*T - (3*a0 - af)*T^2) / (2*T^3)
 *   a4 = (30*p0 - 30*pf + (14*vf + 16*v0)*T + (3*a0 - 2*af)*T^2) / (2*T^4)
 *   a5 = (12*pf - 12*p0 - (6*vf + 6*v0)*T - (a0 - af)*T^2) / (2*T^5)
 */

void TrajectoryPlanner::plan(const std::vector<JointState>& start,
                             const std::vector<double>& target,
                             double duration_ms) {
    duration_ms_ = duration_ms;
    double T = duration_ms / 1000.0;
    coeffs_.clear();
    for (size_t i = 0; i < start.size(); ++i) {
        double p0 = start[i].pos;
        double v0 = start[i].vel;
        double a0 = start[i].acc;
        double pf = target[i];
        double vf = 0;
        double af = 0;
        double T2 = T * T;
        double T3 = T2 * T;
        double T4 = T3 * T;
        double T5 = T4 * T;
        if (std::abs(pf - p0) < EPS) {
            // 不变，输出恒定角度
            coeffs_.push_back({p0, 0, 0, 0, 0, 0});
            continue;
        }
        // 五次多项式系数
        double c0 = p0;
        double c1 = v0;
        double c2 = a0 / 2.0;
        double c3 = (20*pf - 20*p0 - (8*vf + 12*v0)*T - (3*a0 - af)*T2) / (2*T3);
        double c4 = (30*p0 - 30*pf + (14*vf + 16*v0)*T + (3*a0 - 2*af)*T2) / (2*T4);
        double c5 = (12*pf - 12*p0 - (6*vf + 6*v0)*T - (a0 - af)*T2) / (2*T5);

        coeffs_.push_back({c0, c1, c2, c3, c4, c5});
    }
}

/**
 * 插值公式：
 *   θ(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5
 */
std::vector<double> TrajectoryPlanner::interpolate(double elapsed_ms) const {
    double t = std::min(elapsed_ms / 1000.0, duration_ms_ / 1000.0);
    std::vector<double> result;
    for (const auto& c : coeffs_) {
        double pos = c[0] + c[1]*t + c[2]*t*t + c[3]*t*t*t + c[4]*t*t*t*t + c[5]*t*t*t*t*t;
        result.push_back(pos);
    }
    return result;
}