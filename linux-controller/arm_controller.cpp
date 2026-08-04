/**
 * @file    arm_controller.cpp
 * @brief   机械臂控制器实现
 */

#include "arm_controller.h"
#include "Inverse_motion_alg.h"
#include <cmath>
#include <sstream>
#include <iostream>
#include <vector>

static const double PI = 3.141592653589793;

// -------------------- 局部辅助函数 --------------------
namespace {
    bool tryIKPreferred(double x, double y, double z, double attitude,
                        bool preferred_elbow_up,
                        double &t1, double &t2, double &t3, double &t4,
                        bool &out_elbow_up,
                        const JointLimits& limits)
    {
        if (arm_ik(x, y, z, attitude, preferred_elbow_up, t1, t2, t3, t4)) {
            if (t1 >= limits.t1_min && t1 <= limits.t1_max &&
                t2 >= limits.t2_min && t2 <= limits.t2_max &&
                t3 >= limits.t3_min && t3 <= limits.t3_max &&
                t4 >= limits.t4_min && t4 <= limits.t4_max) {
                out_elbow_up = preferred_elbow_up;
                return true;
            }
        }
        bool other = !preferred_elbow_up;
        if (arm_ik(x, y, z, attitude, other, t1, t2, t3, t4)) {
            if (t1 >= limits.t1_min && t1 <= limits.t1_max &&
                t2 >= limits.t2_min && t2 <= limits.t2_max &&
                t3 >= limits.t3_min && t3 <= limits.t3_max &&
                t4 >= limits.t4_min && t4 <= limits.t4_max) {
                out_elbow_up = other;
                return true;
            }
        }
        return false;
    }

    bool tryIKWithBasePreferred(double t1_deg, double R, double z, double attitude,
                                bool preferred_elbow_up,
                                double &t2, double &t3, double &t4,
                                bool &out_elbow_up,
                                const JointLimits& limits)
    {
        if (arm_ik_with_base(t1_deg, R, z, attitude, preferred_elbow_up, t2, t3, t4)) {
            if (t2 >= limits.t2_min && t2 <= limits.t2_max &&
                t3 >= limits.t3_min && t3 <= limits.t3_max &&
                t4 >= limits.t4_min && t4 <= limits.t4_max) {
                out_elbow_up = preferred_elbow_up;
                return true;
            }
        }
        bool other = !preferred_elbow_up;
        if (arm_ik_with_base(t1_deg, R, z, attitude, other, t2, t3, t4)) {
            if (t2 >= limits.t2_min && t2 <= limits.t2_max &&
                t3 >= limits.t3_min && t3 <= limits.t3_max &&
                t4 >= limits.t4_min && t4 <= limits.t4_max) {
                out_elbow_up = other;
                return true;
            }
        }
        return false;
    }
}

// -------------------- 构造函数 --------------------
ArmController::ArmController() {
    state_.t1 = 0.0; state_.t2 = 0.0; state_.t3 = 0.0; state_.t4 = 0.0;
    state_.angle5 = 0.0; state_.angle6 = 0.0;
    state_.attitude = 0.0;
    state_.R = 15.0;
    state_.z = 10.0;
    state_.x = state_.R;
    state_.y = 0.0;
    state_.elbow_up = true;

    current_mode_ = MODE_JOYSTICK;
    last_face_cmd_time_ = std::chrono::steady_clock::now();
    face_return_sent_ = false;
}

void ArmController::setInitialState(const ArmState& state) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = state;
}

void ArmController::setJoystick(int lx, int ly, int rx, int ry, double s1, double s2) {
    joy_.lx = lx; joy_.ly = ly; joy_.rx = rx; joy_.ry = ry;
    joy_.s1 = s1; joy_.s2 = s2;
    joy_updated_.store(true, std::memory_order_release);
}

// -------------------- 摇杆模式（使用 #AVR）--------------------
bool ArmController::update(double dt_sec, std::string& outCommand) {
    if (!joystick_mode_) return false;
    if (!joy_updated_.exchange(false, std::memory_order_acquire)) return false;

    std::lock_guard<std::mutex> lock(state_mutex_);

    const double saved_t1 = state_.t1;
    const double saved_R  = state_.R;
    const double saved_z  = state_.z;
    const double saved_att = state_.attitude;
    const bool   saved_elbow = state_.elbow_up;

    double lx_norm = joy_.lx / 100.0;
    double ly_norm = joy_.ly / 100.0;
    double rx_norm = joy_.rx / 100.0;
    double ry_norm = joy_.ry / 100.0;

    const double DEAD_ZONE = 0.05;
    if (fabs(lx_norm) < DEAD_ZONE) lx_norm = 0.0;
    if (fabs(ly_norm) < DEAD_ZONE) ly_norm = 0.0;
    if (fabs(rx_norm) < DEAD_ZONE) rx_norm = 0.0;
    if (fabs(ry_norm) < DEAD_ZONE) ry_norm = 0.0;

    double new_t1 = saved_t1 + lx_norm * MAX_BASE_SPEED * dt_sec;
    new_t1 = clamp(new_t1, limits.t1_min, limits.t1_max);

    double new_R = saved_R + ly_norm * MAX_R_SPEED * dt_sec;
    if (new_R < 0.0) new_R = 0.0;

    double new_z = saved_z + ry_norm * MAX_Z_SPEED * dt_sec;
    if (new_z < 0.0) new_z = 0.0;

    double new_att = saved_att + rx_norm * MAX_GRIP_SPEED * dt_sec;
    new_att = clamp(new_att, limits.attitude_min, limits.attitude_max);

    double new_a5 = clamp(joy_.s1, limits.angle5_min, limits.angle5_max);
    double new_a6 = clamp(joy_.s2, limits.angle6_min, limits.angle6_max);

    double t2, t3, t4;
    bool new_elbow_up;
    if (!tryIKWithBasePreferred(new_t1, new_R, new_z, new_att, saved_elbow,
                                t2, t3, t4, new_elbow_up, limits)) {
        std::cerr << "[ArmCtrl] 摇杆导致 IK 无解，保持当前状态" << std::endl;
        return false;
    }

    std::array<double, 6> new_angles = {new_t1, t2, t3, t4, new_a5, new_a6};

    if (last_sent_valid_) {
        bool all_close = true;
        for (int i = 0; i < 6; ++i) {
            if (fabs(new_angles[i] - last_sent_angles_[i]) > ANGLE_CHANGE_THRESHOLD) {
                all_close = false;
                break;
            }
        }
        if (all_close) return false;
    }

    state_.t1 = new_t1;
    state_.R  = new_R;
    state_.z  = new_z;
    state_.x  = new_R * cos(new_t1 * PI / 180.0);
    state_.y  = new_R * sin(new_t1 * PI / 180.0);
    state_.angle6 = new_a6;
    state_.angle5 = new_a5;
    state_.attitude = new_att;
    state_.t2 = t2;
    state_.t3 = t3;
    state_.t4 = t4;
    state_.elbow_up = new_elbow_up;

    outCommand = buildAVRCommand(65);
    last_sent_angles_ = new_angles;
    last_sent_valid_ = true;
    return true;
}

// -------------------- 坐标模式（使用 #A）--------------------
bool ArmController::executeMove(double x, double y, double z, double attitude,
                                double angle5, double angle6, int timeMs,
                                std::string& outCommand) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    attitude = clamp(attitude, limits.attitude_min, limits.attitude_max);
    angle5   = clamp(angle5, limits.angle5_min, limits.angle5_max);
    angle6   = clamp(angle6, limits.angle6_min, limits.angle6_max);

    double t1, t2, t3, t4;
    bool new_elbow_up;
    if (!tryIKPreferred(x, y, z, attitude, state_.elbow_up,
                        t1, t2, t3, t4, new_elbow_up, limits)) {
        std::cerr << "[ArmCtrl] 坐标移动 IK 无解" << std::endl;
        return false;
    }

    state_.x = x; state_.y = y; state_.z = z;
    state_.attitude = attitude;
    state_.angle5 = angle5; state_.angle6 = angle6;
    state_.t1 = t1; state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.R = sqrt(x*x + y*y);
    state_.elbow_up = new_elbow_up;

    outCommand = buildACommand(timeMs);
    return true;
}

ArmState ArmController::getState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
}

// -------------------- 指令生成 --------------------
std::string ArmController::buildACommand(int timeMs) {
    char buf[128];
    snprintf(buf, sizeof(buf), "#A,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d",
             state_.t1, state_.t2, state_.t3, state_.t4,
             state_.angle5, state_.angle6, timeMs);
    return std::string(buf);
}

std::string ArmController::buildAVRCommand(int timeMs) {
    char buf[128];
    snprintf(buf, sizeof(buf), "#AVR,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d",
             state_.t1, state_.t2, state_.t3, state_.t4,
             state_.angle5, state_.angle6, timeMs);
    return std::string(buf);
}

// -------------------- 正运动学辅助 --------------------
void ArmController::updateStateFromAngles(double t1, double t2, double t3, double t4,
                                          double a5, double a6) {
    const double L1 = 7.0, L2 = 10.5, L3 = 9.5, L4 = 16.0;
    double t1_rad = t1 * PI / 180.0;
    double t2_rad = t2 * PI / 180.0;
    double t23_rad = (t2 + t3) * PI / 180.0;
    double t234_rad = (t2 + t3 + t4) * PI / 180.0;

    double Rw = L2 * sin(t2_rad) + L3 * sin(t23_rad);
    double Wz = L1 + L2 * cos(t2_rad) + L3 * cos(t23_rad);
    double R = Rw + L4 * sin(t234_rad);
    double x = R * cos(t1_rad);
    double y = R * sin(t1_rad);
    double z = Wz + L4 * cos(t234_rad);
    double attitude = t2 + t3 + t4;

    state_.t1 = t1; state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.angle5 = a5; state_.angle6 = a6;
    state_.x = x; state_.y = y; state_.z = z;
    state_.R = R;
    state_.attitude = attitude;
    state_.elbow_up = (t3 >= 0);
}

// -------------------- 人脸追踪模式实现 --------------------
void ArmController::setControlMode(ControlMode mode) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_mode_ = mode;
    if (mode == MODE_FACE_TRACKING) {
        // 立即触发超时回归
        auto now = std::chrono::steady_clock::now();
        last_face_cmd_time_ = now - std::chrono::milliseconds(face_timeout_ms_ + 100);
        face_return_sent_ = false;
    }
}

ArmController::ControlMode ArmController::getControlMode() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_mode_;
}

void ArmController::setFaceTrackingInitPose(const FaceTrackingInitPose& pose) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    face_init_pose_ = pose;
}

ArmController::FaceTrackingInitPose ArmController::getFaceTrackingInitPose() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return face_init_pose_;
}

// 带角度的移动实现（左右移动）
bool ArmController::faceTrackingMoveLeft(double angle_deg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != MODE_FACE_TRACKING) return false;
    if (fabs(angle_deg) < 0.01) return false;
    double new_t1 = state_.t1 - angle_deg;
    new_t1 = clamp(new_t1, limits.t1_min, limits.t1_max);
    double t2, t3, t4;
    bool new_elbow_up;
    if (!tryIKWithBasePreferred(new_t1, state_.R, state_.z, state_.attitude,
                                state_.elbow_up, t2, t3, t4, new_elbow_up, limits)) {
        return false;
    }
    state_.t1 = new_t1;
    state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.elbow_up = new_elbow_up;
    state_.x = state_.R * cos(new_t1 * PI / 180.0);
    state_.y = state_.R * sin(new_t1 * PI / 180.0);
    return true;
}

bool ArmController::faceTrackingMoveRight(double angle_deg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != MODE_FACE_TRACKING) return false;
    if (fabs(angle_deg) < 0.01) return false;
    double new_t1 = state_.t1 + angle_deg;
    new_t1 = clamp(new_t1, limits.t1_min, limits.t1_max);
    double t2, t3, t4;
    bool new_elbow_up;
    if (!tryIKWithBasePreferred(new_t1, state_.R, state_.z, state_.attitude,
                                state_.elbow_up, t2, t3, t4, new_elbow_up, limits)) {
        return false;
    }
    state_.t1 = new_t1;
    state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.elbow_up = new_elbow_up;
    state_.x = state_.R * cos(new_t1 * PI / 180.0);
    state_.y = state_.R * sin(new_t1 * PI / 180.0);
    return true;
}

// 姿态调整辅助函数（自动微调 R 和 z）
bool ArmController::tryAttitudeWithAdjustment(double target_attitude,
                                              double &out_t2, double &out_t3, double &out_t4,
                                              double &out_R, double &out_z,
                                              bool &out_elbow_up) {
    double orig_R = state_.R;
    double orig_z = state_.z;
    const double R_STEP = 0.5;
    const double Z_STEP = 0.5;
    std::vector<std::pair<double, double>> offsets = {
            {0, 0},
            {R_STEP, 0}, {-R_STEP, 0},
            {0, Z_STEP}, {0, -Z_STEP},
            {R_STEP, Z_STEP}, {R_STEP, -Z_STEP},
            {-R_STEP, Z_STEP}, {-R_STEP, -Z_STEP}
    };
    for (const auto& off : offsets) {
        double test_R = orig_R + off.first;
        double test_z = orig_z + off.second;
        if (test_R < 5.0 || test_R > 30.0) continue;
        if (test_z < 5.0 || test_z > 25.0) continue;
        double t2, t3, t4;
        bool elbow_up;
        if (tryIKWithBasePreferred(state_.t1, test_R, test_z, target_attitude,
                                   state_.elbow_up, t2, t3, t4, elbow_up, limits)) {
            out_t2 = t2; out_t3 = t3; out_t4 = t4;
            out_R = test_R; out_z = test_z;
            out_elbow_up = elbow_up;
            return true;
        }
    }
    return false;
}

bool ArmController::faceTrackingMoveUp(double angle_deg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != MODE_FACE_TRACKING) return false;
    if (fabs(angle_deg) < 0.01) return false;
    double new_att = state_.attitude + angle_deg;
    new_att = clamp(new_att, limits.attitude_min, limits.attitude_max);
    double t2, t3, t4;
    double new_R = state_.R, new_z = state_.z;
    bool new_elbow_up;
    if (!tryIKWithBasePreferred(state_.t1, state_.R, state_.z, new_att,
                                state_.elbow_up, t2, t3, t4, new_elbow_up, limits)) {
        if (!tryAttitudeWithAdjustment(new_att, t2, t3, t4, new_R, new_z, new_elbow_up)) {
            std::cerr << "[ArmCtrl] 姿态调整无解，放弃移动" << std::endl;
            return false;
        }
        state_.R = new_R;
        state_.z = new_z;
        state_.x = state_.R * cos(state_.t1 * PI / 180.0);
        state_.y = state_.R * sin(state_.t1 * PI / 180.0);
        std::cout << "[ArmCtrl] 姿态调整时自动修正 R=" << new_R << " cm, z=" << new_z << " cm" << std::endl;
    }
    state_.attitude = new_att;
    state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.elbow_up = new_elbow_up;
    return true;
}

bool ArmController::faceTrackingMoveDown(double angle_deg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != MODE_FACE_TRACKING) return false;
    if (fabs(angle_deg) < 0.01) return false;
    double new_att = state_.attitude - angle_deg;
    new_att = clamp(new_att, limits.attitude_min, limits.attitude_max);
    double t2, t3, t4;
    double new_R = state_.R, new_z = state_.z;
    bool new_elbow_up;
    if (!tryIKWithBasePreferred(state_.t1, state_.R, state_.z, new_att,
                                state_.elbow_up, t2, t3, t4, new_elbow_up, limits)) {
        if (!tryAttitudeWithAdjustment(new_att, t2, t3, t4, new_R, new_z, new_elbow_up)) {
            std::cerr << "[ArmCtrl] 姿态调整无解，放弃移动" << std::endl;
            return false;
        }
        state_.R = new_R;
        state_.z = new_z;
        state_.x = state_.R * cos(state_.t1 * PI / 180.0);
        state_.y = state_.R * sin(state_.t1 * PI / 180.0);
        std::cout << "[ArmCtrl] 姿态调整时自动修正 R=" << new_R << " cm, z=" << new_z << " cm" << std::endl;
    }
    state_.attitude = new_att;
    state_.t2 = t2; state_.t3 = t3; state_.t4 = t4;
    state_.elbow_up = new_elbow_up;
    return true;
}

void ArmController::resetFaceTrackingTimer() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ == MODE_FACE_TRACKING) {
        last_face_cmd_time_ = std::chrono::steady_clock::now();
        face_return_sent_ = false;
    }
}

void ArmController::setFaceTrackingTimeout(int timeout_ms) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    face_timeout_ms_ = timeout_ms;
}

int ArmController::getFaceTrackingTimeout() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return face_timeout_ms_;
}

bool ArmController::checkAndReturnToInit(std::string& outCommand) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (current_mode_ != MODE_FACE_TRACKING) return false;
    if (face_return_sent_) return false;

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_face_cmd_time_).count();
    if (elapsed < face_timeout_ms_) return false;

    char buf[128];
    snprintf(buf, sizeof(buf), "#A,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d",
             face_init_pose_.t1, face_init_pose_.t2, face_init_pose_.t3, face_init_pose_.t4,
             face_init_pose_.angle5, face_init_pose_.angle6, 2000);
    outCommand = std::string(buf);

    updateStateFromAngles(face_init_pose_.t1, face_init_pose_.t2, face_init_pose_.t3,
                          face_init_pose_.t4, face_init_pose_.angle5, face_init_pose_.angle6);
    face_return_sent_ = true;
    return true;
}