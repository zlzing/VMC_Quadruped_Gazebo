#include <atomic>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include "feedback.hh"
#include "drive.hh"
#ifdef BIGDOG_ROS2
#include "ros_bridge.hh"
#endif

namespace gazebo {
class Bigdog : public ModelPlugin {
    physics::JointPtr joints[12];
    physics::LinkPtr body;
    std::atomic<int> mode{0};
#ifdef BIGDOG_ROS2
    RosBridge bridge;
#endif
    transport::NodePtr node;
    transport::SubscriberPtr sub;
    event::ConnectionPtr update;
    Trot trot;
    int direction = 10;
    bool stepping = false;
    unsigned int ticks = 0;

    // 键盘与 ROS 2 共用原子指令，物理线程在每步开始时读取一次。
    void Command(const boost::shared_ptr<const msgs::Int> &msg) {
        int key = msg->data();
        if (validCommand(key)) mode = key;
    }

    // 1 kHz 主循环：采集反馈、更新参数、计算足端虚拟力、施加关节力矩。
    void Step(const common::UpdateInfo &info) {
        Feedback state{};
        const int command = mode.load();
        // 停车时保留最后方向，让步幅沿原方向平滑减到零。
        if (command) direction = command;
        auto rot = body->WorldPose().Rot().Euler();
        if (ticks < 5000 && ticks % 500 == 0) {
            gzmsg << "Bigdog t=" << ticks * .001 << " z=" << body->WorldPose().Pos().Z()
                  << " roll=" << rot.X() << " pitch=" << rot.Y() << "\n";
        }
        ++ticks;
        for (int i=0; i<3; ++i) state.rpy[i] = rot[i];
        for (int i=0; i<12; ++i) {
            state.angle[i] = joints[i]->Position(0);
            state.velocity[i] = joints[i]->GetVelocity(0);
        }
#ifdef BIGDOG_ROS2
        // 通信每 10 步执行一次，参数渐变仍在每个物理步执行。
        if (ticks % 10 == 1) bridge.sample(info.simTime.sec, info.simTime.nsec, state);
        trot.tune(bridge.target());
#endif
        const auto rates = body->RelativeAngularVel();
        trot.balance(rot.X(), rot.Y(), rates.X(), rates.Y());
        const bool moving = trot.advance(command != 0, direction);
        // 每步重新施加 12 个关节的力矩，和关节数组使用同一索引。
        const auto tau=trot.torques(state);
        for(int i=0;i<12;++i) joints[i]->SetForce(0,tau[i]);
        if (ticks==1 || moving!=stepping)
            gzmsg << "Bigdog VMC " << (moving?"trot":"standing") << "\n";
        stepping = moving;
    }

public:
    void Load(physics::ModelPtr model, sdf::ElementPtr) override {
        body = model->GetLink("BODY");
        if (!body) { gzthrow("Missing BODY"); }
        // 关节编号必须与正运动学、状态发布和力矩映射保持一致。
        const std::string legs[] = {"FR", "FL", "BR", "BL"};
        for (int i=0; i<4; ++i) {
            for (int j=0; j<3; ++j) {
                auto name = legs[i]+"_"+std::to_string(j+1)+"A";
                joints[3*i+j] = model->GetJoint(name);
                if (!joints[3*i+j]) { gzthrow("Missing joint " << name); }
            }
        }
        auto world = model->GetWorld();
        node.reset(new transport::Node());
        node->Init(world->Name());
        sub = node->Subscribe("~/bigdog/mode", &Bigdog::Command, this);
#ifdef BIGDOG_ROS2
        bridge.start(mode);
#endif
        update = event::Events::ConnectWorldUpdateBegin(
            [this](const common::UpdateInfo &info){ Step(info); });
        gzmsg << "Bigdog ready\n";
    }
};
GZ_REGISTER_MODEL_PLUGIN(Bigdog)
}
