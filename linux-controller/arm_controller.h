/**
 * @file    arm_controller.h
 * @brief   机械臂状态维护与遥控指令生成
 *          支持摇杆模式（#AVR）、坐标模式（#A）、人脸追踪模式（#A）
 */

#ifndef ARM_CONTROLLER_H
#define ARM_CONTROLLER_H

#include <string>
#include <atomic>
#include <mutex>
#include <array>
#include <chrono>

/** @brief 关节限位结构体 */
struct JointLimits {
    double t1_min = -135.0, t1_max = 135.0;
    double t2_min = -90.0,  t2_max = 90.0;
    double t3_min = -133.5, t3_max = 136.5;
    double t4_min = -90.0,  t4_max = 180.0;
    double angle5_min = -90.0, angle5_max = 90.0;
    double angle6_min = 0.0,   angle6_max = 90.0;
    double attitude_min = -90.0, attitude_max = 180.0;
};

/** @brief 机械臂完整状态（笛卡尔 + 关节 + 抓手 + 肘部姿态） */
struct ArmState {
    double x = 0.0, y = 0.0, z = 0.0;
    double attitude = 0.0;
    double t1 = 0.0, t2 = 0.0, t3 = 0.0, t4 = 0.0;
    double angle5 = 0.0, angle6 = 0.0;
    double R = 0.0;
    bool elbow_up = true;
};

class ArmController {
public:
    // 控制模式枚举
    enum ControlMode {
        MODE_JOYSTICK = 0,
        MODE_COORD,
        MODE_FACE_TRACKING
    };

    // 人脸追踪模式下的默认步长（单位：度）
    static constexpr double DEFAULT_STEP_T1 = 5.0;
    static constexpr double DEFAULT_STEP_ATTITUDE = 5.0;

    // 人脸追踪默认初始姿态（6个关节角度）
    static constexpr double FACE_TRACKING_DEFAULT_T1 = 0.0;
    static constexpr double FACE_TRACKING_DEFAULT_T2 = -45.0;
    static constexpr double FACE_TRACKING_DEFAULT_T3 = 90.0;
    static constexpr double FACE_TRACKING_DEFAULT_T4 = 15.0;
    static constexpr double FACE_TRACKING_DEFAULT_A5 = -90.0;
    static constexpr double FACE_TRACKING_DEFAULT_A6 = 0.0;

    struct FaceTrackingInitPose {
        double t1, t2, t3, t4, angle5, angle6;
    };

    ArmController();

    void setInitialState(const ArmState& state);
    void setJoystick(int lx, int ly, int rx, int ry, double s1, double s2);
    void setMode(bool isJoystick) { joystick_mode_ = isJoystick; }
    bool isJoystickMode() const { return joystick_mode_; }

    bool update(double dt_sec, std::string& outCommand);
    bool executeMove(double x, double y, double z, double attitude,
                     double angle5, double angle6, int timeMs,
                     std::string& outCommand);
    void emergencyStop() {}
    ArmState getState() const;

    // ---------- 人脸追踪模式接口 ----------
    void setControlMode(ControlMode mode);
    ControlMode getControlMode() const;

    void setFaceTrackingInitPose(const FaceTrackingInitPose& pose);
    FaceTrackingInitPose getFaceTrackingInitPose() const;

    // 移动接口（支持指定角度）
    bool faceTrackingMoveLeft(double angle_deg);
    bool faceTrackingMoveRight(double angle_deg);
    bool faceTrackingMoveUp(double angle_deg);
    bool faceTrackingMoveDown(double angle_deg);

    // 兼容无参版本（使用默认步长）
    bool faceTrackingMoveLeft() { return faceTrackingMoveLeft(DEFAULT_STEP_T1); }
    bool faceTrackingMoveRight() { return faceTrackingMoveRight(DEFAULT_STEP_T1); }
    bool faceTrackingMoveUp() { return faceTrackingMoveUp(DEFAULT_STEP_ATTITUDE); }
    bool faceTrackingMoveDown() { return faceTrackingMoveDown(DEFAULT_STEP_ATTITUDE); }

    void resetFaceTrackingTimer();
    bool checkAndReturnToInit(std::string& outCommand);

    // 超时时间设置（毫秒）
    void setFaceTrackingTimeout(int timeout_ms);
    int getFaceTrackingTimeout() const;

    // 指令生成
    std::string buildACommand(int timeMs);
    std::string buildAVRCommand(int timeMs);

    JointLimits limits;

private:
    static double clamp(double val, double minVal, double maxVal) {
        if (val < minVal) return minVal;
        if (val > maxVal) return maxVal;
        return val;
    }

    void updateStateFromAngles(double t1, double t2, double t3, double t4,
                               double a5, double a6);
    bool tryAttitudeWithAdjustment(double target_attitude,
                                   double &out_t2, double &out_t3, double &out_t4,
                                   double &out_R, double &out_z,
                                   bool &out_elbow_up);

    ArmState state_;
    std::atomic<bool> joystick_mode_{true};

    struct JoystickValues {
        int lx = 0, ly = 0, rx = 0, ry = 0;
        double s1 = 0.0, s2 = 0.0;
    };
    JoystickValues joy_;
    std::atomic<bool> joy_updated_{false};
    mutable std::mutex state_mutex_;

    static constexpr double MAX_BASE_SPEED  = 70.0;
    static constexpr double MAX_R_SPEED     = 10.0;
    static constexpr double MAX_Z_SPEED     = 10.0;
    static constexpr double MAX_GRIP_SPEED  = 60.0;

    std::array<double, 6> last_sent_angles_{};
    bool last_sent_valid_ = false;
    static constexpr double ANGLE_CHANGE_THRESHOLD = 0.5;

    // 人脸追踪模式私有成员
    ControlMode current_mode_ = MODE_JOYSTICK;
    FaceTrackingInitPose face_init_pose_ = {
            FACE_TRACKING_DEFAULT_T1,
            FACE_TRACKING_DEFAULT_T2,
            FACE_TRACKING_DEFAULT_T3,
            FACE_TRACKING_DEFAULT_T4,
            FACE_TRACKING_DEFAULT_A5,
            FACE_TRACKING_DEFAULT_A6
    };
    std::chrono::steady_clock::time_point last_face_cmd_time_;
    bool face_return_sent_ = false;
    int face_timeout_ms_ = 3000;   // 默认 3000ms
};

#endif // ARM_CONTROLLER_H