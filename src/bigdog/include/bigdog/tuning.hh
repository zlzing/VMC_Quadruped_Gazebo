#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

// 长度单位 m，周期单位 s，关节速度单位 rad/s。这里的默认值在读取 YAML 前生效。
struct Tuning {
    double step_length=.080, step_height=.032, gait_period=.4, stance_ratio=.65;
    double turn_scale=1, roll_kp=1.5, roll_kd=.09, pitch_kp=1.5, pitch_kd=.09;
    double joint_speed_limit=6, max_correction=.012;
};
struct Setting {
    const char *name;
    double Tuning::*field;
    double low, high, rate;
};
// 每行依次为 ROS 参数名、对应成员、下限、上限、每仿真秒允许的最大变化量。
inline constexpr Setting settings[] = {
    {"step_length",&Tuning::step_length,0,.16,.04},
    {"step_height",&Tuning::step_height,.005,.08,.02},
    {"gait_period",&Tuning::gait_period,.20,1.5,.2},
    {"stance_ratio",&Tuning::stance_ratio,.50,.85,.1},
    {"turn_scale",&Tuning::turn_scale,0,2.5,1},
    {"roll_kp",&Tuning::roll_kp,0,6,2},
    {"roll_kd",&Tuning::roll_kd,0,.30,.1},
    {"pitch_kp",&Tuning::pitch_kp,0,6,2},
    {"pitch_kd",&Tuning::pitch_kd,0,.30,.1},
    {"joint_speed_limit",&Tuning::joint_speed_limit,1,12,2},
    {"max_correction",&Tuning::max_correction,0,.04,.01}
};
inline bool inRange(const Setting& s,double v) {
    return std::isfinite(v) && v>=s.low && v<=s.high;
}
// 按 1 ms 步长逐步逼近参数目标，避免在线调参造成参考轨迹突变。
inline void approach(Tuning& current,const Tuning& target) {
    for (auto& s:settings) {
        double& x=current.*s.field;
        const double delta=.001*s.rate;
        x+=std::clamp(target.*s.field-x,-delta,delta);
    }
}
