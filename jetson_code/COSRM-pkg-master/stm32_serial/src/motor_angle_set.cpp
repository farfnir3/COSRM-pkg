#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "serial/serial.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "yaml-cpp/yaml.h"
#include "motor_angle/srv/claw_angle.hpp"
#include "motor_angle/srv/motor_angle.hpp"
#include "motor_angle/srv/single_module.hpp"
#include "motor_angle/msg/motor_state.hpp"
using MotorAngles = motor_angle::srv::MotorAngle;
using SingleModule = motor_angle::srv::SingleModule;
using ClawAngle = motor_angle::srv::ClawAngle;
using MotorState = motor_angle::msg::MotorState;

class MotorAngleSet : public rclcpp::Node {
public:
    MotorAngleSet() : Node("motor_angle") {
        const auto path = declare_parameter<std::string>("config_file", "src/stm32_serial/config/config.yaml");
        const auto cfg = YAML::LoadFile(path);
        const auto count = cfg["motor_count"].as<int>();
        if (count != 9) throw std::runtime_error("motor_count must be 9 (4 joints x 2 + wrist); it is not joint count");
        const int poll_ms = cfg["read_poll_ms"].as<int>(1);
        const int io_ms = cfg["io_timeout_ms"].as<int>(20);
        frame_timeout_ms_ = cfg["timeout_ms"].as<int>(1000);
        if (poll_ms < 1 || io_ms < 1 || frame_timeout_ms_ < 1)
            throw std::runtime_error("Serial timing values must be positive");
        serial_.setPort(cfg["port_name"].as<std::string>());
        serial_.setBaudrate(cfg["baud_rate"].as<int>());
        auto timeout = serial::Timeout::simpleTimeout(io_ms);
        serial_.setTimeout(timeout);
        serial_.open();
        state_pub_ = create_publisher<MotorState>("motor_state", 10);
        angles_service_ = create_service<MotorAngles>("/motor_angle_set",
            [this](const std::shared_ptr<MotorAngles::Request> req, std::shared_ptr<MotorAngles::Response> rep) {
                rep->sum = sendAngles(req->motor_angles);
            });
        module_service_ = create_service<SingleModule>("/single_module_set",
            [this](const std::shared_ptr<SingleModule::Request> req, std::shared_ptr<SingleModule::Response> rep) {
                rep->sum = -1;
                if (req->module_id < 1 || req->module_id > 5 || req->motor_angles.size() != 2 ||
                    req->motor_angles[0] < 0 || req->motor_angles[0] > 10000 ||
                    req->motor_angles[1] < 0 || req->motor_angles[1] > (req->module_id == 5 ? 255 : 10000)) {
                    RCLCPP_ERROR(get_logger(), "Invalid module command"); return;
                }
                std::vector<uint8_t> frame{0x03, static_cast<uint8_t>(req->module_id)};
                append16(frame, req->motor_angles[0]); append16(frame, req->motor_angles[1]);
                rep->sum = sendChecked(frame);
            });
        claw_service_ = create_service<ClawAngle>("/claw_set",
            [this](const std::shared_ptr<ClawAngle::Request> req, std::shared_ptr<ClawAngle::Response> rep) {
                rep->sum = -1;
                if (req->claw_angle < 0 || req->claw_angle > 255) {
                    RCLCPP_ERROR(get_logger(), "Claw angle must be in [0,255]"); return;
                }
                std::vector<uint8_t> frame{0x04}; append16(frame, req->claw_angle);
                rep->sum = sendChecked(frame);
            });
        // Optional streaming interface: existing services remain available.
        // Single executor serializes all writes; depth 1 limits stale ROS commands.
        command_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>("/motor_angle_command", rclcpp::QoS(1),
            [this](std_msgs::msg::Int16MultiArray::ConstSharedPtr msg) { sendAngles(msg->data); });
        key_sub_ = create_subscription<std_msgs::msg::String>("/key_input", 10,
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                if (msg->data == "s") writeFrame({0xff, 0xff});
            });
        last_packet_ = last_byte_ = Clock::now();
        read_timer_ = create_wall_timer(std::chrono::milliseconds(poll_ms), [this]() { readSerial(); });
        diagnostics_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
            RCLCPP_INFO(get_logger(), "Last 5s: TX=%llu, complete feedback=%llu, serial errors=%llu",
                static_cast<unsigned long long>(tx_frames_), static_cast<unsigned long long>(rx_frames_),
                static_cast<unsigned long long>(io_errors_));
            tx_frames_ = rx_frames_ = io_errors_ = 0;
            if (Clock::now() - last_packet_ > std::chrono::seconds(1))
                RCLCPP_WARN(get_logger(), "No complete 9-motor feedback for over 1s; check firmware/CAN replies");
        });
        RCLCPP_INFO(get_logger(), "Serial ready: 9 motors, RX poll %d ms; service response is NOT motor acknowledgement", poll_ms);
    }
private:
    using Clock = std::chrono::steady_clock;
    serial::Serial serial_;
    std::string buffer_;
    std::vector<int32_t> pending_position_;
    Clock::time_point last_byte_, last_packet_;
    int frame_timeout_ms_ = 1000;
    uint64_t tx_frames_ = 0, rx_frames_ = 0, io_errors_ = 0;
    rclcpp::Publisher<MotorState>::SharedPtr state_pub_;
    rclcpp::Service<MotorAngles>::SharedPtr angles_service_;
    rclcpp::Service<SingleModule>::SharedPtr module_service_;
    rclcpp::Service<ClawAngle>::SharedPtr claw_service_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr key_sub_;
    rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr read_timer_, diagnostics_timer_;

    static void append16(std::vector<uint8_t>& frame, uint16_t value) {
        frame.push_back(static_cast<uint8_t>(value >> 8));
        frame.push_back(static_cast<uint8_t>(value));
    }
    bool writeFrame(const std::vector<uint8_t>& frame) {
        try {
            if (serial_.write(frame) != frame.size()) throw std::runtime_error("Partial serial write");
            ++tx_frames_; return true;
        } catch (const std::exception& e) {
            ++io_errors_;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Serial TX failed: %s", e.what());
            return false;
        }
    }
    int16_t sendChecked(std::vector<uint8_t>& frame) {
        uint8_t sum = 0;
        for (auto b : frame) sum += b;
        sum = static_cast<uint8_t>(~sum);
        frame.push_back(sum);
        return writeFrame(frame) ? static_cast<int16_t>(sum) : -1;
    }
    int16_t sendAngles(const std::vector<int16_t>& angles) {
        if (angles.size() != 9 || std::any_of(angles.begin(), angles.end(),
            [](int16_t a) { return a < 0 || a > 10000; })) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Expected 9 motor positions in [0,10000]");
            return -1;
        }
        std::vector<uint8_t> frame{0x01}; frame.reserve(20);
        for (auto a : angles) append16(frame, static_cast<uint16_t>(a));
        return sendChecked(frame);
    }
    static std::vector<int32_t> numbers(const std::string& packet, size_t start) {
        std::vector<int32_t> values;
        const auto left = packet.find('[', start), right = packet.find(']', start);
        if (left == std::string::npos || right == std::string::npos || right <= left) return {};
        std::stringstream stream(packet.substr(left + 1, right - left - 1));
        std::string item;
        while (std::getline(stream, item, ',')) {
            try {
                size_t used = 0;
                int value = std::stoi(item, &used);
                if (item.find_first_not_of(" \t\r\n", used) != std::string::npos || value < -32768 || value > 32767) return {};
                values.push_back(value);
            } catch (const std::exception&) { return {}; }
        }
        return values.size() == 9 ? values : std::vector<int32_t>{};
    }
    void readSerial() {
        try {
            auto now = Clock::now();
            if (now - last_byte_ > std::chrono::milliseconds(frame_timeout_ms_)) {
                buffer_.clear(); pending_position_.clear();
            }
            const auto available = serial_.available();
            if (!available) return;
            buffer_ += serial_.read(std::min<size_t>(available, 4096));
            last_byte_ = now;
            size_t end;
            while ((end = buffer_.find(']')) != std::string::npos) {
                const auto packet = buffer_.substr(0, end + 1);
                buffer_.erase(0, end + 1);
                const auto pos = packet.rfind("Position:"), tq = packet.rfind("Torque:");
                if (pos != std::string::npos && (tq == std::string::npos || pos > tq)) {
                    pending_position_ = numbers(packet, pos);
                } else if (tq != std::string::npos) {
                    auto torque = numbers(packet, tq);
                    if (pending_position_.size() == 9 && torque.size() == 9) {
                        MotorState msg; msg.position = pending_position_; msg.torque = std::move(torque);
                        state_pub_->publish(msg); ++rx_frames_; last_packet_ = now;
                    }
                    pending_position_.clear();
                }
            }
            if (buffer_.size() > 4096) { buffer_.clear(); pending_position_.clear(); }
        } catch (const std::exception& e) {
            ++io_errors_;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Serial RX failed: %s", e.what());
        }
    }
};
int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    int result = 0;
    try { rclcpp::spin(std::make_shared<MotorAngleSet>()); }
    catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("motor_angle"), "%s", e.what()); result = 1; }
    rclcpp::shutdown(); return result;
}
