#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {
using Twist = geometry_msgs::msg::Twist;
using TwistStamped = geometry_msgs::msg::TwistStamped;
using SteadyClock = std::chrono::steady_clock;

std::string normalize_frame(const std::string & frame) {
    const auto start = frame.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) {
        return {};
    }
    const auto end = frame.find_last_not_of(" \t\r\n");
    const auto name = frame.find_first_not_of('/', start);
    return name <= end ? frame.substr(name, end - name + 1) : std::string{};
}

bool finite_vector(const geometry_msgs::msg::Vector3 & vector) {
    return std::isfinite(vector.x) && std::isfinite(vector.y) && std::isfinite(vector.z);
}

class CmdVelAdapter : public rclcpp::Node {
public:
    CmdVelAdapter() : Node("cmd_vel_adapter") {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        const auto input = declare_parameter<std::string>("input_topic", "/nav/cmd_vel", descriptor);
        const auto output = declare_parameter<std::string>("output_topic", "/cmd_vel", descriptor);
        base_frame_ = normalize_frame(declare_parameter<std::string>("base_frame", "base_footprint", descriptor));
        timeout_ = declare_parameter<double>("timeout_s", 0.5, descriptor);
        max_age_ = declare_parameter<double>("max_stamp_age_s", 0.5, descriptor);
        future_tolerance_ = declare_parameter<double>("future_tolerance_s", 0.05, descriptor);
        const auto hz = declare_parameter<double>("publish_frequency_hz", 30.0, descriptor);
        if (get_parameter("use_sim_time").as_bool()) {
            throw std::invalid_argument("cmd_vel_adapter requires use_sim_time=false");
        }
        if (base_frame_.empty() || input.empty() || output.empty()) {
            throw std::invalid_argument("base_frame, input_topic and output_topic must be nonempty");
        }
        const auto topics = get_node_topics_interface();
        if (topics->resolve_topic_name(input) == topics->resolve_topic_name(output)) {
            throw std::invalid_argument("input_topic and output_topic resolve to the same topic");
        }
        for (double value : {timeout_, max_age_, hz}) {
            if (!std::isfinite(value) || value <= 0.0) {
                throw std::invalid_argument("Timeouts and publish_frequency_hz must be finite and positive");
            }
        }
        if (!std::isfinite(future_tolerance_) || future_tolerance_ < 0.0) {
            throw std::invalid_argument("future_tolerance_s must be finite and nonnegative");
        }

        output_ = create_publisher<Twist>(output, 1);
        input_ = create_subscription<TwistStamped>(input, 1, [this](const TwistStamped & msg) { accept(msg); });
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { publish_command(); });
        RCLCPP_INFO(get_logger(), "%s (TwistStamped) -> %s (Twist), frame=%s",
            input_->get_topic_name(), output_->get_topic_name(), base_frame_.c_str());
    }

    void stop() {
        // The signal handler can request shutdown during a timer callback.
        std::lock_guard<std::mutex> lock(publish_mutex_);
        stopping_ = true;
        output_->publish(Twist{});
    }

private:
    bool stamp_is_fresh(std::int64_t stamp_ns) {
        const double age = static_cast<double>(now().nanoseconds() - stamp_ns) * 1e-9;
        return age >= -future_tolerance_ && age <= max_age_;
    }

    void reject(const char * reason) {
        last_stamp_ns_ = 0;
        output_->publish(Twist{});
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", reason);
    }

    void accept(const TwistStamped & msg) {
        if (normalize_frame(msg.header.frame_id) != base_frame_) {
            return reject("Unexpected velocity frame");
        }
        if (!finite_vector(msg.twist.linear) || !finite_vector(msg.twist.angular)) {
            return reject("Velocity contains non-finite values");
        }
        const auto & stamp = msg.header.stamp;
        const std::int64_t stamp_ns = static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
        if (stamp_ns <= 0 || stamp.nanosec >= 1000000000u || !stamp_is_fresh(stamp_ns)) {
            return reject("Invalid, expired or future velocity stamp");
        }
        if (stamp_ns <= last_stamp_ns_) {
            return reject("Velocity stamp did not advance");
        }
        last_command_ = msg.twist;
        last_received_ = SteadyClock::now();
        last_stamp_ns_ = stamp_ns;
    }

    void publish_command() {
        std::lock_guard<std::mutex> lock(publish_mutex_);
        if (stopping_) {
            return;
        }
        if (last_stamp_ns_ != 0) {
            const std::chrono::duration<double> elapsed = SteadyClock::now() - last_received_;
            if (elapsed.count() <= timeout_ && stamp_is_fresh(last_stamp_ns_)) {
                output_->publish(last_command_);
                return;
            }
            last_stamp_ns_ = 0;
        }
        output_->publish(Twist{});
    }

    std::string base_frame_;
    double timeout_, max_age_, future_tolerance_;
    Twist last_command_;
    SteadyClock::time_point last_received_;
    std::int64_t last_stamp_ns_{0};
    std::mutex publish_mutex_;
    bool stopping_{false};
    rclcpp::Publisher<Twist>::SharedPtr output_;
    rclcpp::Subscription<TwistStamped>::SharedPtr input_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<CmdVelAdapter>();
        const auto context = node->get_node_base_interface()->get_context();
        const auto callback = context->add_pre_shutdown_callback([weak = std::weak_ptr<CmdVelAdapter>(node)] {
            if (auto adapter = weak.lock()) {
                adapter->stop();
            }
        });
        rclcpp::spin(node);
        rclcpp::shutdown();
        context->remove_pre_shutdown_callback(callback);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("cmd_vel_adapter"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    return 0;
}
