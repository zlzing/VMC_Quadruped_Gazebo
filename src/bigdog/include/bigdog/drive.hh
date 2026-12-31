#pragma once
#include "tuning.hh"
#include <cmath>
#include <algorithm>
#include <ignition/math/Vector3.hh>
#include <array>
#include "feedback.hh"

using Vec3 = ignition::math::Vector3d;
struct LegState {
    Vec3 foot;
    std::array<Vec3,3> J;  // 三列依次对应髋侧摆、髋俯仰和膝关节，单位 m/rad
};

// 正运动学与几何雅可比。原点取髋侧摆轴心，坐标轴与机身一致：X 向前、Y 向左、Z 向上。
// leg 按 FR、FL、BR、BL 排列，q 是该腿三个关节相对 CAD 零位的角度（rad）。
inline LegState kinematics(int leg, const double* q) {
    const double side = leg%2 ? 1 : -1;
    const double c=std::cos(q[0]), s=std::sin(q[0]);
    // 连杆尺寸取自 URDF（m）。先绕局部负 Y 轴俯仰，再绕机身 X 轴侧摆。
    auto link=[&](double x,double y,double z,double angle) {
        const double a=std::cos(angle), b=std::sin(angle);
        const double depth=x*b+z*a;
        return Vec3(x*a-z*b,c*y-s*depth,s*y+c*depth);
    };
    const auto hip=link(leg<2?.065:-.065,side*.0115,0,0);
    const auto thigh=link(-.1247,side*.0572,-.14861,q[1]);
    const auto shin=link(leg<2?.11222:.11220,side*.0163,leg<2?-.14758:(leg==2?-.14759:-.14760),q[1]+q[2]);
    // 两个俯仰轴平行，随侧摆角一起旋转。每列 J = 关节轴 × 关节到足端的向量。
    const Vec3 axis(0,-c,-s);
    const auto foot=hip+thigh+shin;
    return {foot,{Vec3(1,0,0).Cross(foot),axis.Cross(thigh+shin),axis.Cross(shin)}};
}

// 对角小跑：右前腿与左后腿同相，另一对腿错开半个周期。
// 周期相位决定抬落脚时刻，振幅单独渐变，避免启停时足端目标突跳。
class Trot {
    Vec3 previous[4]{};
    bool initialized=false;
    double amplitude = 0;
    double cycle = 0;
    Tuning config;
    double rollCorrection = 0, pitchCorrection = 0;
    double filteredP = 0, filteredQ = 0;
    double stride[2] = {};  // 右侧、左侧的有符号步幅倍率
public:
    void tune(const Tuning& goal) { approach(config,goal); }

    // 姿态角单位 rad，机身角速度单位 rad/s。每个 1 ms 物理步先滤波再计算 PD 补偿。
    void balance(double roll, double pitch, double p, double q) {
        filteredP += .05*(p-filteredP);
        filteredQ += .05*(q-filteredQ);

        rollCorrection = config.roll_kp*roll + config.roll_kd*filteredP;
        pitchCorrection = config.pitch_kp*pitch + config.pitch_kd*filteredQ;
    }

    bool advance(bool requested, int direction = 10) {
        amplitude = std::clamp(amplitude + (requested ? .002 : -.003), 0., 1.);
        // 左右步幅差控制转向。限制每步倍率变化，避免换向时瞬间反转。
        for (int side=0; side<2; ++side) {
            double goal = direction == 11 ? -1.0 : 1.0;
            if (direction == 12 || direction == 13)
                goal = .20 + ((direction == 12) == (side == 1) ? -.55 : .55)*config.turn_scale;
            stride[side] += std::clamp(goal - stride[side], -.004, .004);
            if (!amplitude) stride[side] = 0;
        }
        cycle = amplitude > 0 ? std::fmod(cycle + .001/config.gait_period,1.) : 0;
        return amplitude > 0;
    }


    // 返回足端位置目标（m），同时给出分担重力的相对权重。
    Vec3 reference(int leg,double& support) const {
        const double phase = std::fmod(cycle + ((leg == 1 || leg == 2) ? .5 : 0.),1.);
        const double stance = config.stance_ratio;
        const double step = config.step_length;
        double x = step * .5 - step * phase / stance;
        double lift = 0;
        // 支撑时脚相对机身后移，摆动时用三次曲线向前收回，四次曲线抬脚。
        if (phase > stance) {
            const double u = (phase - stance) / (1 - stance);
            x += step / stance * u*u*(3-2*u);
            lift = config.step_height * 16*u*u*(1-u)*(1-u);
        }

        // 转向时前后腿沿相反方向横移，产生偏航。
        const double lateral = x * (stride[0] - stride[1]) * (leg < 2 ? .68 : -.68);

        // 用足端相对机身的力臂把倾角换成高度差：高侧缩腿、低侧伸腿。抬脚最高时补偿为零。
        const double heightError = (leg%2 ? .146 : -.146)*rollCorrection
                                 - (leg<2 ? .2043 : -.2043)*pitchCorrection;
        const double correction = amplitude*(1-lift/config.step_height)*std::clamp(heightError,-config.max_correction,config.max_correction);

        // 支撑权重来自计划相位，并非足底接触测量。站立时四腿等权。
        const double edge=std::min(phase,stance-phase);
        support=1-amplitude+amplitude*std::clamp(.5+edge/.08,0.,1.);
        const double zero[3]={};
        return kinematics(leg,zero).foot + Vec3(amplitude*x*stride[leg%2],
                amplitude*lateral,correction+amplitude*lift);
    }

    // 每个物理步调用一次。输出顺序与反馈一致，单位 N·m。
    std::array<double,12> torques(const Feedback& state) {
        std::array<double,12> result{};
        double weight[4], totalWeight=0;
        Vec3 desired[4];
        for (int legIndex=0;legIndex<4;++legIndex) {
            desired[legIndex]=reference(legIndex,weight[legIndex]);
            totalWeight+=weight[legIndex];
        }
        for (int legIndex=0;legIndex<4;++legIndex) {
            const int firstJoint=3*legIndex;
            const auto leg=kinematics(legIndex,state.angle+firstJoint);
            // 实际足端速度由 J 乘关节角速度得到，目标速度由相邻两帧参考点差分得到。
            Vec3 velocity(0,0,0);
            for(int axisIndex=0;axisIndex<3;++axisIndex) velocity+=leg.J[axisIndex]*state.velocity[firstJoint+axisIndex];
            const Vec3 desiredVelocity=initialized?(desired[legIndex]-previous[legIndex])*1000.:Vec3::Zero;
            previous[legIndex]=desired[legIndex];
            // 虚拟弹簧刚度水平为 3200 N/m，竖直额外增加 1800 N/m，阻尼为 45 N·s/m。
            const auto error=desired[legIndex]-leg.foot;
            Vec3 force=error*3200. + (desiredVelocity-velocity)*45.;
            // 这里计算腿向下施加的力，故减去分摊的整机重力（N）。
            force.Z()+=error.Z()*1800. - 132.1*weight[legIndex]/std::max(totalWeight,1.);
            for(int axisIndex=0;axisIndex<3;++axisIndex) {
                const double jointSpeed=state.velocity[firstJoint+axisIndex], limit=config.joint_speed_limit;
                // J 转置乘足端力得到各轴力矩，再叠加关节阻尼。超速项是软约束。
                const double tau=leg.J[axisIndex].Dot(force)-.12*jointSpeed-.25*(jointSpeed-std::clamp(jointSpeed,-limit,limit));
                result[firstJoint+axisIndex]=std::isfinite(tau)?std::clamp(tau,-30.,30.):0.;
            }
        }
        initialized=true;
        return result;
    }
};
