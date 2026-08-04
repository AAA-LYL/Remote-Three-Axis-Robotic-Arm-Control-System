#pragma once
#include <vector>
#include <array>

/**
 * @brief 单个关节的状态
 * pos: 当前位置（角度，度）
 * vel: 当前速度（度/秒）
 * acc: 当前加速度（度/秒^2）
 */
struct JointState {
    double pos;
    double vel;
    double acc;
};

/**
 * @brief 五次多项式轨迹规划器
 * 用于多关节机械臂的轨迹生成与插值
 */
class TrajectoryPlanner {
public:
    /**
     * @brief 规划一条新的五次多项式轨迹
     * @param start   起点状态（每个关节的角度、速度、加速度）
     * @param target  目标角度（每个关节）
     * @param duration_ms  轨迹时长（毫秒）
     */
    void plan(const std::vector<JointState>& start,
              const std::vector<double>& target,
              double duration_ms);

    /**
     * @brief 轨迹插值，返回每个关节在当前时刻的目标角度
     * @param elapsed_ms 距离轨迹开始已过的时间（毫秒）
     * @return 每个关节的插值角度
     */
    std::vector<double> interpolate(double elapsed_ms) const;

    /**
     * @brief 获取轨迹总时长
     */
    double getDuration() const { return duration_ms_; }

private:
    std::vector<std::array<double, 6>> coeffs_; // 每个关节的6个多项式系数
    double duration_ms_; // 轨迹时长
};