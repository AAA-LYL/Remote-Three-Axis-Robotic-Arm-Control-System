#include "Inverse_motion_alg.h"
#include <cmath>

// 机械臂杆长参数（单位：cm）
static const double L1 = 7.0;    // 底座旋转中心到肩关节高度
static const double L2 = 10.5;   // 上臂长
static const double L3 = 9.5;    // 前臂长
static const double L4 = 16.0;   // 腕关节到抓手末端距离
static const double PI = 3.141592653589793;
static const double RAD2DEG = 180.0 / PI;

bool arm_ik(double x, double y, double z, double attitude, bool elbow_up,
            double &t1, double &t2, double &t3, double &t4)
{
    // 1. 底座旋转角 t1
    t1 = atan2(y, x) * RAD2DEG;

    double R = sqrt(x*x + y*y);                 // 末端水平距离
    double rad_att = attitude / RAD2DEG;
    double sin_att = sin(rad_att);
    double cos_att = cos(rad_att);

    // 2. 腕关节坐标（从末端反推，竖直基准）
    double Rw = R - L4 * sin_att;               // 腕关节水平距离
    double Wz = z - L4 * cos_att;               // 腕关节垂直高度
    double Py = Wz - L1;                        // 肩关节到腕关节的垂直距离
    double D = sqrt(Rw*Rw + Py*Py);             // 肩-腕直线距离

    // 3. 可达性检查
    if (D > (L2 + L3) || D < fabs(L2 - L3))
        return false;

    // 4. 肘关节角 t3（余弦定理，与基准无关）
    double cosT3 = (D*D - L2*L2 - L3*L3) / (2.0 * L2 * L3);
    if (cosT3 > 1.0) cosT3 = 1.0;
    if (cosT3 < -1.0) cosT3 = -1.0;
    double sinT3 = sqrt(1.0 - cosT3*cosT3);    // 正值为肘向上
    if (!elbow_up) sinT3 = -sinT3;             // 肘向下时取负
    double T3 = atan2(sinT3, cosT3);
    t3 = T3 * RAD2DEG;

    // 5. 肩关节角 t2（竖直基准）
    double beta = atan2(Rw, Py);                // 腕关节向量与竖直方向夹角
    double phi = acos((L2*L2 + D*D - L3*L3) / (2.0 * L2 * D)); // L2 与 D 的夹角
    if (elbow_up)
        t2 = (beta - phi) * RAD2DEG;
    else
        t2 = (beta + phi) * RAD2DEG;

    // 6. 腕关节角 t4
    t4 = attitude - (t2 + t3);

    return true;
}

bool arm_ik_with_base(double t1_deg, double R, double z, double attitude,
                      bool elbow_up, double &t2, double &t3, double &t4)
{
    (void)t1_deg;

    double rad_att = attitude / RAD2DEG;
    double sin_att = sin(rad_att);
    double cos_att = cos(rad_att);

    double Rw = R - L4 * sin_att;
    double Wz = z - L4 * cos_att;
    double Py = Wz - L1;
    double D = sqrt(Rw*Rw + Py*Py);

    if (D > (L2 + L3) || D < fabs(L2 - L3))
        return false;

    double cosT3 = (D*D - L2*L2 - L3*L3) / (2.0 * L2 * L3);
    if (cosT3 > 1.0) cosT3 = 1.0;
    if (cosT3 < -1.0) cosT3 = -1.0;
    double sinT3 = sqrt(1.0 - cosT3*cosT3);
    if (!elbow_up) sinT3 = -sinT3;
    double T3 = atan2(sinT3, cosT3);
    t3 = T3 * RAD2DEG;

    double beta = atan2(Rw, Py);
    double phi = acos((L2*L2 + D*D - L3*L3) / (2.0 * L2 * D));
    if (elbow_up)
        t2 = (beta - phi) * RAD2DEG;
    else
        t2 = (beta + phi) * RAD2DEG;

    t4 = attitude - (t2 + t3);
    return true;
}