#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <chrono>
#include <string>

class CmdVelAdapter : public rclcpp::Node {
private:
        std::string input_topic_ = "/cmd_vel";
        std::string output_topic_ = "/base/cmd_vel";
        std::string base_frame_ = "base_footprint";
        double timeout_s_ = 0.5;
        double max_stamp_age_s_ = 0.5;
        double future_tolerance_s_ = 0.05;
        double publish_frequency_hz_ = 30.0;

        geometry_msgs::msg::Twist last_command_;          // 最近一条有效速度指令
        bool has_last_command_ = false;                    // 替代 _last_command is None
        std::chrono::steady_clock::time_point last_received_;  // 收到命令的单调时钟时刻
        int64_t last_stamp_ns_ = 0;                        // header.stamp 的纳秒表示
        bool has_last_stamp_ = false;                      // 替代 _last_stamp_ns is None

        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_input_sub_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_output_pub_;
        rclcpp::TimerBase::SharedPtr publish_timer_;

public:
        CmdVelAdapter(const std::string& node_name): Node(node_name) {
                // 声明参数类型并读取 YAML 值；漏配参数时直接报告错误，不使用隐藏默认值。
                input_topic_ = this->declare_parameter<std::string>("input_topic");
                output_topic_ = this->declare_parameter<std::string>("output_topic");
                base_frame_ = this->declare_parameter<std::string>("base_frame");
                timeout_s_ = this->declare_parameter<double>("timeout_s");
                max_stamp_age_s_ = this->declare_parameter<double>("max_stamp_age_s");
                future_tolerance_s_ = this->declare_parameter<double>("future_tolerance_s");
                publish_frequency_hz_ = this->declare_parameter<double>("publish_frequency_hz");

                vel_input_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
                        input_topic_, rclcpp::QoS(1), std::bind(&CmdVelAdapter::velInputCallback, this, std::placeholders::_1)
                );
                vel_output_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
                        output_topic_, rclcpp::QoS(1)
                );
                publish_timer_ = this->create_wall_timer(
                        std::chrono::duration<double>(1.0 / publish_frequency_hz_),
                        std::bind(&CmdVelAdapter::velcmd_publish, this)
                );

        }

        // 出现任何错误都先停车
        void error_handle() {
                has_last_command_ = false;
                has_last_stamp_ = false;
                last_stamp_ns_ = 0;
                last_command_ = geometry_msgs::msg::Twist();   // 防止误用旧值
                vel_output_pub_->publish(geometry_msgs::msg::Twist());  // 立刻发零速
                RCLCPP_INFO(this->get_logger(), "时间戳发生错误！");
        }

        void velInputCallback(const geometry_msgs::msg::TwistStamped& msg) {

                // 排除无限速度
                if (!std::isfinite(msg.twist.linear.x) || !std::isfinite(msg.twist.linear.y)) { 
                        error_handle(); 
                        return; 
                }

                const int64_t stamp_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL
                                                        + static_cast<int64_t>(msg.header.stamp.nanosec);
                if (stamp_ns <= 0 || msg.header.stamp.nanosec >= 1000000000u) {
                        error_handle(); 
                        return;
                }

                double age = (static_cast<double>(this->get_clock()->now().nanoseconds()) - stamp_ns) * 1e-9;
                double received_age_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_received_).count();
                if (received_age_s > timeout_s_ || !(-future_tolerance_s_ <= age && age <= max_stamp_age_s_)) {
                        error_handle();
                        return;
                }

                if (has_last_stamp_ && stamp_ns <= last_stamp_ns_) {
                        error_handle() ; 
                        return;
                }

                last_command_ = msg.twist;      // 48 字节，直接拷贝即可
                has_last_command_ = true;
                last_received_ = std::chrono::steady_clock::now();
                last_stamp_ns_ = stamp_ns;
                has_last_stamp_ = true;
        }

        void velcmd_publish() {
                if (!has_last_command_) {
                        error_handle();
                        return;
                }

                // 检查一：接收间隔超时（单调时钟，对应 Python 的 time.monotonic()）。
                const double received_age_s = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - last_received_).count();

                // 检查二：消息原始时间戳是否仍在有效窗口内。
                const double stamp_age_s =
                        static_cast<double>(this->get_clock()->now().nanoseconds() - last_stamp_ns_) * 1e-9;

                // 每次输出同时检查接收间隔和原始测量时间；重发不会刷新指令有效期。
                if (received_age_s > timeout_s_ ||
                        !(-future_tolerance_s_ <= stamp_age_s && stamp_age_s <= max_stamp_age_s_)) {
                        error_handle();
                        return;
                }

                vel_output_pub_->publish(last_command_);
        }
};

int main(int argc, char ** argv) {
        rclcpp::init(argc, argv);
        auto node = std::make_shared<CmdVelAdapter>("cmdvel_adapter");
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
}
