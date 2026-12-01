#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "serial/serial.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "yaml-cpp/yaml.h"
#include "motor_angle/srv/arm_control.hpp"
#include "motor_angle/srv/claw_angle.hpp"
#include "motor_angle/srv/motor_angle.hpp"
#include "motor_angle/srv/single_module.hpp"
#include "motor_angle/msg/motor_state.hpp"
using MotorAngles = motor_angle::srv::MotorAngle;
using SingleModule = motor_angle::srv::SingleModule;
using ClawAngle = motor_angle::srv::ClawAngle;
using ArmControl = motor_angle::srv::ArmControl;
using MotorState = motor_angle::msg::MotorState;

class MotorAngleSet : public rclcpp::Node {
public:
    MotorAngleSet() : Node("motor_angle") {
        const auto path = declare_parameter<std::string>("config_file", "src/stm32_serial/config/config.yaml");
        const auto cfg = YAML::LoadFile(path);
        motor_count_ = cfg["motor_count"].as<int>();
        if (motor_count_ < 1 || motor_count_ > 31) throw std::runtime_error("motor_count must be in [1,31]");
        const int poll_ms = cfg["read_poll_ms"].as<int>(1);
        const int io_ms = cfg["io_timeout_ms"].as<int>(20);
        frame_timeout_ms_ = cfg["timeout_ms"].as<int>(1000);
        if (poll_ms < 1 || io_ms < 1 || frame_timeout_ms_ < 1) throw std::runtime_error("Timing values must be positive");
        serial_.setPort(cfg["port_name"].as<std::string>());
        serial_.setBaudrate(cfg["baud_rate"].as<int>());
        auto timeout = serial::Timeout::simpleTimeout(io_ms);
        serial_.setTimeout(timeout); serial_.open();
        state_pub_ = create_publisher<MotorState>("motor_state", 10);
        control_pub_ = create_publisher<std_msgs::msg::String>("arm_control_state", rclcpp::QoS(1).transient_local());
        count_pub_ = create_publisher<std_msgs::msg::UInt8>("motor_count", rclcpp::QoS(1).transient_local());
        stats_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("arm_link_stats", 1);
        pause_pub_ = create_publisher<std_msgs::msg::String>("/key_input", 10);
        control_service_ = create_service<ArmControl>("/arm_control",
            [this](const std::shared_ptr<ArmControl::Request> req, std::shared_ptr<ArmControl::Response> rep) {
                rep->accepted = requestControl(req->action, req->motor_count);
                rep->message = rep->accepted ? "Submitted; wait for firmware status. This is not motor acknowledgement." : "Rejected: pending operation, invalid count, active motion gate or serial failure.";
            });
        angles_service_ = create_service<MotorAngles>("/motor_angle_set",
            [this](const std::shared_ptr<MotorAngles::Request> req, std::shared_ptr<MotorAngles::Response> rep) { rep->sum = sendAngles(req->motor_angles); });
        module_service_ = create_service<SingleModule>("/single_module_set",
            [this](const std::shared_ptr<SingleModule::Request> req, std::shared_ptr<SingleModule::Response> rep) {
                rep->sum = -1;
                if (!motionAllowed() || req->module_id < 1 || req->module_id > 5 || req->motor_angles.size() != 2 ||
                    2*req->module_id-1 > motor_count_ || (req->module_id < 5 && 2*req->module_id > motor_count_) ||
                    req->motor_angles[0] < 0 || req->motor_angles[0] > 10000 || req->motor_angles[1] < 0 ||
                    req->motor_angles[1] > (req->module_id == 5 ? 255 : 10000)) return;
                std::vector<uint8_t> f{0x03, static_cast<uint8_t>(req->module_id)};
                append16(f, req->motor_angles[0]); append16(f, req->motor_angles[1]);
                rep->sum = sendChecked(f); if (rep->sum >= 0) ++command_frames_;
            });
        claw_service_ = create_service<ClawAngle>("/claw_set",
            [this](const std::shared_ptr<ClawAngle::Request> req, std::shared_ptr<ClawAngle::Response> rep) {
                rep->sum = -1;
                if (!motionAllowed() || req->claw_angle < 0 || req->claw_angle > 255) return;
                std::vector<uint8_t> f{0x04}; append16(f, req->claw_angle);
                rep->sum = sendChecked(f); if (rep->sum >= 0) ++command_frames_;
            });
        command_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>("/motor_angle_command", rclcpp::QoS(1),
            [this](std_msgs::msg::Int16MultiArray::ConstSharedPtr msg) { sendAngles(msg->data); });
        key_sub_ = create_subscription<std_msgs::msg::String>("/key_input", 10,
            [this](std_msgs::msg::String::ConstSharedPtr msg) { if (msg->data == "s") requestControl(1, motor_count_); });
        last_byte_ = stats_time_ = Clock::now();
        sequence_ = static_cast<uint16_t>(Clock::now().time_since_epoch().count());
        read_timer_ = create_wall_timer(std::chrono::milliseconds(poll_ms), [this]() { readSerial(); });
        control_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
            if (pending_ && Clock::now()-control_sent_ > std::chrono::seconds(2)) {
                pending_ = false; configured_ = false; locked_ = true;
                RCLCPP_ERROR(get_logger(), "Firmware control ACK timeout; motion inhibited");
            }
            if (!online()) { locked_ = true; configured_ = false; }
            publishControl();
        });
        stats_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
            publishStats(Clock::now());
        });
        requestControl(0, motor_count_); // Updated firmware is required; never silently assume frame length.
    }
private:
    using Clock = std::chrono::steady_clock;
    serial::Serial serial_;
    std::string buffer_;
    std::vector<int32_t> pending_position_;
    Clock::time_point last_byte_, last_packet_, last_control_, control_sent_, stats_time_;
    int frame_timeout_ms_ = 1000, motor_count_ = 9, firmware_count_ = 0;
    int firmware_state_ = 3, firmware_result_ = 0, pending_action_ = 0, requested_count_ = 9;
    uint16_t sequence_ = 0;
    bool configured_ = false, pending_ = false, locked_ = true;
    uint64_t tx_frames_ = 0, command_frames_ = 0, rx_frames_ = 0, io_errors_ = 0, tx_bytes_ = 0, rx_bytes_ = 0;
    rclcpp::Publisher<MotorState>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_pub_, pause_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr count_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;
    rclcpp::Service<ArmControl>::SharedPtr control_service_;
    rclcpp::Service<MotorAngles>::SharedPtr angles_service_;
    rclcpp::Service<SingleModule>::SharedPtr module_service_;
    rclcpp::Service<ClawAngle>::SharedPtr claw_service_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr key_sub_;
    rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr read_timer_, control_timer_, stats_timer_;
    bool online() const { return firmware_count_ > 0 && Clock::now()-last_control_ < std::chrono::seconds(1); }
    bool motionAllowed() const {
        return configured_ && !pending_ && !locked_ && online() && firmware_state_ == 0 && firmware_count_ == motor_count_ &&
               last_packet_ != Clock::time_point{} && Clock::now()-last_packet_ < std::chrono::seconds(1);
    }
    void publishStats(Clock::time_point now) {
        const double dt = std::chrono::duration<double>(now-stats_time_).count();
        if (dt <= 0) return;
        // Successful position/module/claw serial writes, complete feedback pairs,
        // actual serial bytes and cumulative IO errors; not CAN bus or motor-loop Hz.
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {command_frames_/dt, rx_frames_/dt, tx_bytes_/dt, rx_bytes_/dt, static_cast<double>(io_errors_)};
        stats_pub_->publish(msg); stats_time_ = now;
        command_frames_ = rx_frames_ = tx_bytes_ = rx_bytes_ = 0;
    }
    void publishControl() {
        std_msgs::msg::String msg;
        std::ostringstream out;
        out << "{\"count\":" << motor_count_ << ",\"firmware_count\":" << firmware_count_
            << ",\"state\":" << firmware_state_ << ",\"result\":" << firmware_result_
            << ",\"sequence\":" << sequence_
            << ",\"pending\":" << (pending_ ? "true" : "false")
            << ",\"configured\":" << (configured_ ? "true" : "false")
            << ",\"online\":" << (online() ? "true" : "false")
            << ",\"motion_allowed\":" << (motionAllowed() ? "true" : "false") << "}";
        msg.data = out.str(); control_pub_->publish(msg);
    }
    bool requestControl(int action, int count) {
        if (action < 0 || action > 3 || count < 1 || count > 31) return false;
        // Stop/release can preempt any pending service; configuration and reset cannot.
        if ((action == 0 || action == 3) && pending_) return false;
        if (action == 0 && online() && firmware_state_ == 0) return false;
        if (action == 3 && (!configured_ || !online() || count != motor_count_)) return false;
        locked_ = true;
        std_msgs::msg::String pause; pause.data = "p"; pause_pub_->publish(pause);
        pending_action_ = action; requested_count_ = count; ++sequence_;
        std::vector<uint8_t> f{0x05, static_cast<uint8_t>(action), static_cast<uint8_t>(count)};
        append16(f, sequence_);
        pending_ = sendChecked(f) >= 0; control_sent_ = Clock::now();
        if (action == 0 || !pending_) configured_ = false;
        publishControl(); return pending_;
    }
    static void append16(std::vector<uint8_t>& frame, uint16_t value) {
        frame.push_back(static_cast<uint8_t>(value >> 8)); frame.push_back(static_cast<uint8_t>(value));
    }
    bool writeFrame(const std::vector<uint8_t>& frame) {
        try {
            auto written = serial_.write(frame); tx_bytes_ += written;
            if (written != frame.size()) throw std::runtime_error("Partial serial write");
            ++tx_frames_; return true;
        } catch (const std::exception& e) {
            ++io_errors_; locked_=true;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Serial TX failed: %s", e.what()); return false;
        }
    }
    int16_t sendChecked(std::vector<uint8_t>& frame) {
        uint8_t sum = 0; for (auto b : frame) sum += b; sum = static_cast<uint8_t>(~sum);
        frame.push_back(sum); return writeFrame(frame) ? static_cast<int16_t>(sum) : -1;
    }
    int16_t sendAngles(const std::vector<int16_t>& angles) {
        if (!motionAllowed() || angles.size() != static_cast<size_t>(motor_count_) ||
            std::any_of(angles.begin(), angles.end(), [](int16_t a) { return a < 0 || a > 10000; })) return -1;
        std::vector<uint8_t> frame{0x01}; frame.reserve(2*motor_count_+2);
        for (auto a : angles) append16(frame, static_cast<uint16_t>(a));
        auto sum = sendChecked(frame); if (sum >= 0) ++command_frames_; return sum;
    }
    static std::vector<int32_t> numbers(const std::string& packet, size_t start) {
        std::vector<int32_t> values;
        const auto left = packet.find('[', start), right = packet.find(']', start);
        if (left == std::string::npos || right == std::string::npos || right <= left) return {};
        std::stringstream stream(packet.substr(left+1, right-left-1)); std::string item;
        while (std::getline(stream, item, ',')) {
            try {
                size_t used = 0; int value = std::stoi(item, &used);
                if (item.find_first_not_of(" \t\r\n", used) != std::string::npos || value < -32768 || value > 65535) return {};
                values.push_back(value);
            } catch (const std::exception&) { return {}; }
        }
        return values;
    }
    void handleControl(const std::vector<int32_t>& v) {
        if (v.size()!=5 || v[0]!=1 || v[1]<1 || v[1]>31 || v[2]<0 || v[2]>3 || v[3]<0 || v[4]<0 || v[4]>3) return;
        firmware_count_=v[1]; firmware_state_=v[2]; firmware_result_=v[4]; last_control_=Clock::now();
        if (pending_ && v[3]==sequence_) {
            pending_=false;
            if (v[4]==0 && (pending_action_!=0 || v[1]==requested_count_)) {
                if (pending_action_==0) {
                    motor_count_=v[1]; configured_=true; pending_position_.clear(); last_packet_=Clock::time_point{};
                    std_msgs::msg::UInt8 msg; msg.data=static_cast<uint8_t>(motor_count_); count_pub_->publish(msg);
                }
                locked_ = pending_action_!=3 || v[2]!=0;
            } else { locked_=true; if (pending_action_==0) configured_=false; }
        }
        if (firmware_count_!=motor_count_) { configured_=false; locked_=true; }
        if (firmware_state_!=0) locked_=true;
        publishControl();
    }
    void readSerial() {
        try {
            auto now=Clock::now();
            if (now-last_byte_>std::chrono::milliseconds(frame_timeout_ms_)) { buffer_.clear(); pending_position_.clear(); }
            const auto available=serial_.available(); if (!available) return;
            auto chunk=serial_.read(std::min<size_t>(available,4096)); rx_bytes_+=chunk.size(); buffer_+=chunk; last_byte_=now;
            size_t end;
            while ((end=buffer_.find(']'))!=std::string::npos) {
                auto packet=buffer_.substr(0,end+1); buffer_.erase(0,end+1);
                auto control=packet.rfind("Control:"), pos=packet.rfind("Position:"), tq=packet.rfind("Torque:");
                if (control!=std::string::npos) { handleControl(numbers(packet,control)); }
                else if (pos!=std::string::npos && (tq==std::string::npos || pos>tq)) {
                    pending_position_=numbers(packet,pos);
                } else if (tq!=std::string::npos) {
                    auto torque=numbers(packet,tq);
                    auto valid=[](const std::vector<int32_t>& a) { return std::all_of(a.begin(),a.end(),[](int32_t v){return v>=-32768 && v<=32767;}); };
                    if (configured_ && pending_position_.size()==static_cast<size_t>(motor_count_) && torque.size()==pending_position_.size() && valid(pending_position_) && valid(torque)) {
                        MotorState msg; msg.position=pending_position_; msg.torque=std::move(torque);
                        state_pub_->publish(msg); ++rx_frames_; last_packet_=now;
                    }
                    pending_position_.clear();
                }
            }
            if (buffer_.size()>4096) {buffer_.clear();pending_position_.clear();}
        } catch (const std::exception& e) {
            ++io_errors_; locked_=true;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Serial RX failed: %s", e.what());
        }
    }
};
int main(int argc,char* argv[]) {
    rclcpp::init(argc,argv); int result=0;
    try {rclcpp::spin(std::make_shared<MotorAngleSet>());}
    catch(const std::exception& e) {RCLCPP_FATAL(rclcpp::get_logger("motor_angle"),"%s",e.what());result=1;}
    rclcpp::shutdown(); return result;
}
