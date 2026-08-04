/**
 * @file Inverse_motion_alg.h
 * @brief 五自由度机械臂逆运动学算法接口
 */

#ifndef INVERSE_MOTION_ALG_H
#define INVERSE_MOTION_ALG_H

/**
 * @brief 全逆运动学求解（包含底座转角）
 * @param x,y,z 末端目标坐标 (cm)
 * @param attitude 末端相对于地面的姿态角 (度)
 * @param elbow_up true 为肘向上，false 为肘向下
 * @param t1~t4 输出关节角度 (度)
 * @return 可达返回 true，否则 false
 */
bool arm_ik(double x, double y, double z, double attitude, bool elbow_up,
            double &t1, double &t2, double &t3, double &t4);

/**
 * @brief 已知底座转角 t1 的部分逆运动学求解（t2~t4）
 * @param t1_deg 给定的底座转角 (度)
 * @param R 末端水平距离 (cm)
 * @param z 末端高度 (cm)
 * @param attitude 末端姿态角 (度)
 * @param elbow_up 肘部向上标志
 * @param t2~t4 输出关节角度 (度)
 * @return 成功返回 true
 */
bool arm_ik_with_base(double t1_deg, double R, double z, double attitude,
                      bool elbow_up, double &t2, double &t3, double &t4);

#endif // INVERSE_MOTION_ALG_H