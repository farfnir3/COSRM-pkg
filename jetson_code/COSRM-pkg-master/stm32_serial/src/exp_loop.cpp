#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "yaml-cpp/yaml.h"
#include "motor_angle/srv/motor_angle.hpp"
using MotorAngles = motor_angle::srv::MotorAngle;

class ExperimentLoop : public rclcpp::Node {
public:
    ExperimentLoop() : Node("exp_loop") {
        const auto path = declare_parameter<std::string>("config_file", "src/stm32_serial/config/config.yaml");
        declare_parameter<std::string>("exp_file", "src/stm32_serial/config/exp.yaml");
        motor_count_ = YAML::LoadFile(path)["motor_count"].as<int>();
        if (motor_count_ < 1 || motor_count_ > 31) throw std::runtime_error("motor_count must be 1..31");
        count_sub_ = create_subscription<std_msgs::msg::UInt8>("motor_count", rclcpp::QoS(1).transient_local(),
            [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
                if (msg->data >= 1 && msg->data <= 31 && msg->data != motor_count_) { stop(); motor_count_ = msg->data; }
            });
        client_ = create_client<MotorAngles>("/motor_angle_set");
        keys_ = create_subscription<std_msgs::msg::String>("/key_input", 10,
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                if (msg->data == "l") start();
                else if (msg->data == "p" || msg->data == "s") stop();
            });
    }
private:
    int motor_count_ = 9;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr count_sub_;
    rclcpp::Client<MotorAngles>::SharedPtr client_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keys_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<std::vector<int16_t>> rows_;
    size_t row_ = 0;
    int rounds_left_ = 0;
    bool active_ = false, pending_ = false;
    int64_t request_id_ = 0;
    uint64_t generation_ = 0;
    std::chrono::steady_clock::time_point sent_;
    void stop() {
        active_ = false;
        ++generation_;
        if (timer_) timer_->cancel();
        if (pending_) client_->remove_pending_request(request_id_);
        pending_ = false;
    }
    void start() {
        if (active_) { RCLCPP_WARN(get_logger(), "Experiment already running"); return; }
        try {
            const auto cfg = YAML::LoadFile(get_parameter("exp_file").as_string())["experiment"];
            const int interval = cfg["time_interval"].as<int>();
            const int repeat = cfg["repeat_times"].as<int>(1);
            if (interval < 10 || repeat < 1)
                throw std::runtime_error("time_interval must be >=10 ms and repeat_times >=1");
            const auto angles = cfg["motor_angles"];
            if (!angles.IsSequence() || angles.size() == 0) throw std::runtime_error("No motor_angles rows");
            std::vector<std::vector<int16_t>> validated;
            for (const auto& row : angles) {
                if (!row.IsSequence() || row.size() != static_cast<size_t>(motor_count_))
                    throw std::runtime_error("Each row must match the configured motor count");
                std::vector<int16_t> values;
                for (const auto& entry : row) {
                    int value = entry.as<int>();
                    if (value < 0 || value > 10000) throw std::runtime_error("Position out of [0,10000]");
                    values.push_back(static_cast<int16_t>(value));
                }
                validated.push_back(std::move(values));
            }
            if (!client_->service_is_ready()) throw std::runtime_error("/motor_angle_set is unavailable");
            stop(); rows_ = std::move(validated); row_ = 0; rounds_left_ = repeat; active_ = true;
            timer_ = create_wall_timer(std::chrono::milliseconds(interval), [this]() { tick(); });
            RCLCPP_INFO(get_logger(), "Experiment started: interval=%d ms, rounds=%d", interval, repeat);
            tick();
        } catch (const std::exception& e) {
            stop(); RCLCPP_ERROR(get_logger(), "Experiment not started: %s", e.what());
        }
    }
    void tick() {
        if (!active_) return;
        // One in-flight request only: no unbounded service backlog.
        if (pending_) {
            if (std::chrono::steady_clock::now() - sent_ > std::chrono::seconds(1)) {
                stop(); RCLCPP_ERROR(get_logger(), "Service response timed out; experiment stopped");
            }
            return;
        }
        if (rounds_left_ == 0) { stop(); RCLCPP_INFO(get_logger(), "Experiment complete"); return; }
        auto req = std::make_shared<MotorAngles::Request>();
        req->motor_angles = rows_[row_];
        pending_ = true; sent_ = std::chrono::steady_clock::now();
        const auto generation = generation_;
        try {
            auto future = client_->async_send_request(req,
                [this, generation](rclcpp::Client<MotorAngles>::SharedFuture response) {
                    if (generation != generation_) return;
                    const auto reply = response.get(); pending_ = false;
                    if (reply->sum < 0) {
                        stop(); RCLCPP_ERROR(get_logger(), "Serial bridge rejected the command; experiment stopped");
                    }
                });
            request_id_ = future.request_id;
            if (++row_ == rows_.size()) { row_ = 0; --rounds_left_; }
        } catch (const std::exception& e) {
            pending_ = false; stop(); RCLCPP_ERROR(get_logger(), "Service send failed: %s", e.what());
        }
    }
};
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int result = 0;
    try { rclcpp::spin(std::make_shared<ExperimentLoop>()); }
    catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("exp_loop"), "%s", e.what()); result = 1; }
    rclcpp::shutdown(); return result;
}
