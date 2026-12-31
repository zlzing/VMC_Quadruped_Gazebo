#pragma once
// 四腿依次为右前、左前、右后、左后。角度用 rad，角速度用 rad/s。
struct Feedback {
    double angle[12], velocity[12], rpy[3];
};
// 0 停车，10 前进，11 后退，12 左转，13 右转。
inline bool validCommand(int code) {
    return code == 0 || (code >= 10 && code <= 13);
}
