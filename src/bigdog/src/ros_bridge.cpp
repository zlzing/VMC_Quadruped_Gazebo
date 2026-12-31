#include "ros_bridge.hh"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int32.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

using Mode = std_msgs::msg::Int32;
using Joints = sensor_msgs::msg::JointState;
using ClockMsg = rosgraph_msgs::msg::Clock;

struct RosBridge::Impl {
    rclcpp::Context::SharedPtr context = std::make_shared<rclcpp::Context>();
    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<Mode>::SharedPtr command;
    rclcpp::Publisher<Joints>::SharedPtr joints;
    rclcpp::Publisher<ClockMsg>::SharedPtr clock;
    Joints msg;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;

    Tuning target;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validation;

    // 参数回调只做校验，此处统一读取 ROS 2 已接受的目标值。
    void refresh() {
        for (auto& s:settings)
            target.*s.field=node->get_parameter(s.name).as_double();
    }

    explicit Impl(std::atomic<int>& mode) {
        const char* file = std::getenv("BIGDOG_PARAMS_FILE");
        const char* args[]={"bigdog","--ros-args","--params-file",file};
        context->init(file && *file ? 4 : 1, args);
        node = std::make_shared<rclcpp::Node>("bigdog_vmc", rclcpp::NodeOptions().context(context));
        for (auto& s:settings) {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange range;
            range.from_value=s.low;
            range.to_value=s.high;
            desc.floating_point_range.push_back(range);
            double value=node->declare_parameter<double>(s.name,target.*s.field,desc);
            if (!inRange(s,value)) throw std::invalid_argument(s.name);
        }
        validation=node->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& changes){
            rcl_interfaces::msg::SetParametersResult result;
            result.successful=true;
            for (auto& param:changes) for (auto& s:settings) {
                if (param.get_name()==s.name &&
                    (param.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE || !inRange(s,param.as_double()))) {
                    result.successful=false;
                    result.reason=param.get_name()+" outside allowed range";
                    return result;
                }
            }
            return result;
        });
        refresh();
        command = node->create_subscription<Mode>("/bigdog/mode", 1,
            [&mode](Mode::ConstSharedPtr value) {
                if (validCommand(value->data)) mode.store(value->data);
            });
        joints = node->create_publisher<Joints>("/joint_states", 5);
        clock = node->create_publisher<ClockMsg>("/clock", rclcpp::ClockQoS());
        for (std::string leg : {"FR", "FL", "BR", "BL"})
            for (int i = 1; i <= 3; ++i)
                msg.name.push_back(leg + "_" + std::to_string(i) + "A");
        rclcpp::ExecutorOptions options;
        options.context = context;
        executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
        executor->add_node(node);
    }
};

void RosBridge::start(std::atomic<int>& mode) {
    impl = std::make_shared<Impl>(mode);
}

void RosBridge::sample(int sec, int nsec, const Feedback& state) {
    // 在 Gazebo 更新线程中处理待执行回调，仿真暂停时参数服务也会暂停。
    impl->executor->spin_some();
    impl->refresh();
    ClockMsg time;
    time.clock.sec = sec;
    time.clock.nanosec = nsec;
    impl->clock->publish(time);
    auto& msg = impl->msg;
    msg.header.stamp = time.clock;
    msg.position.assign(state.angle, state.angle + 12);
    msg.velocity.assign(state.velocity, state.velocity + 12);
    impl->joints->publish(msg);
}

const Tuning& RosBridge::target() const { return impl->target; }
