#include <gazebo/gazebo_client.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <iostream>
#include <QApplication>
#include "control.hh"

int main(int argc, char **argv) {
    if (!gazebo::client::setup(argc, argv)) return 1;
    gazebo::transport::NodePtr node(new gazebo::transport::Node);
    node->Init("default");
    auto pub = node->Advertise<gazebo::msgs::Int>("~/bigdog/mode");
    if (!pub->WaitForConnection(gazebo::common::Time(5, 0))) {
        std::cerr << "未连接到 Bigdog，请先启动 ros2 launch bigdog sim.launch.py\n";
        gazebo::client::shutdown();
        return 1;
    }
    QApplication app(argc, argv);
    ControlWindow window([&](int code) {
        gazebo::msgs::Int msg;
        msg.set_data(code);
        pub->Publish(msg, true);
    });
    window.show();
    int result = app.exec();
    gazebo::client::shutdown();
    return result;
}
