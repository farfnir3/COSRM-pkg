#include <functional>
#include <memory>
#include <string>
#include <cstdint>
#include <vector>
#include <sstream>
#include <iostream>
#include <unordered_map>
#include <thread>
#include <chrono>
#include <atomic>

#include "rclcpp/rclcpp.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "std_msgs/msg/string.hpp"
#include "yaml-cpp/yaml.h"
#include "motor_angle/srv/motor_angle.hpp"
#include "motor_angle/srv/single_module.hpp"
#include "motor_angle/msg/motor_state.hpp"
using MotorAngles = motor_angle::srv::MotorAngle;

class ExperimentLoop : public rclcpp::Node
{
    public:
        ExperimentLoop() : Node("exp_loop") {
            
            keyboard_input_sub_ = this->create_subscription<std_msgs::msg::String>(
                "/key_input", 10, std::bind(&ExperimentLoop::keyboard_input_callback, this, std::placeholders::_1));
            motor_angle_cli_ = this->create_client<MotorAngles>("/motor_angle_set");

            std::string config_path = this->declare_parameter<std::string>(
                "config_file", "src/stm32_serial/config/config.yaml");
            RCLCPP_INFO(this->get_logger(), "Loading configuration from: %s", config_path.c_str());
            try {
                YAML::Node config = YAML::LoadFile(config_path);
    
                // 检查并读取字段
                if (!config["port_name"] || !config["baud_rate"] ||
                    !config["timeout_ms"] || !config["motor_count"])
                {
                    RCLCPP_ERROR(this->get_logger(), "Missing required fields in config file!");
                    return;
                }
    
                port_name_ = config["port_name"].as<std::string>();
                baud_rate_ = config["baud_rate"].as<int>();
                timeout_ms_ = config["timeout_ms"].as<int>();
                motor_count_ = config["motor_count"].as<size_t>();
    
                RCLCPP_INFO(this->get_logger(), "= Motor Angle Node Configuration =");
                RCLCPP_INFO(this->get_logger(), "Port Name   : %s", port_name_.c_str());
                RCLCPP_INFO(this->get_logger(), "Baud Rate   : %d", baud_rate_);
                RCLCPP_INFO(this->get_logger(), "Timeout (ms): %d", timeout_ms_);
                RCLCPP_INFO(this->get_logger(), "Motor Count : %ld", motor_count_);
                RCLCPP_INFO(this->get_logger(), "==================================");
            } catch (const YAML::BadFile &e) {
                RCLCPP_ERROR(this->get_logger(), "Failed to load config file: %s", e.what());
                rclcpp::shutdown();
            } catch (const YAML::Exception &e) {
                RCLCPP_ERROR(this->get_logger(), "YAML parsing error: %s", e.what());
                rclcpp::shutdown();
            }
        }


    private:   
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keyboard_input_sub_;
        rclcpp::Client<MotorAngles>::SharedPtr motor_angle_cli_;

        std::string port_name_;
        int baud_rate_;
        int timeout_ms_;
        size_t motor_count_;
        std::atomic<bool> stop_flag_{false};



        void keyboard_input_callback(const std_msgs::msg::String::SharedPtr msg) {
            RCLCPP_INFO(this->get_logger(), "Received key: '%s'", msg->data.c_str());

            // 键值识别
            if (msg->data == "t") {
                RCLCPP_INFO(this->get_logger(), "Keyboard input test---OK!");
            } else if (msg->data == "l") { // 实验程序键盘接口
                stop_flag_ = false;
                exp_loop();
            } else if (msg->data == "p") {   // 停止键
                stop_flag_ = true;
                RCLCPP_WARN(this->get_logger(), "Experiment stopped by user!");
            }
        }

        void exp_loop() { // 实验程序
            try
            {
                std::string yaml_path = this->get_parameter_or<std::string>("exp_file", "src/stm32_serial/config/exp.yaml");
                YAML::Node config = YAML::LoadFile(yaml_path);
                if (!config["experiment"])
                {
                    RCLCPP_ERROR(this->get_logger(), "YAML file missing 'experiment' node.");
                    return;
                }

                int time_interval = config["experiment"]["time_interval"].as<int>();
                int repeat_times  = config["experiment"]["repeat_times"].as<int>(1);

                RCLCPP_INFO(this->get_logger(), "Time interval: %d", time_interval);
                RCLCPP_INFO(this->get_logger(), "Repeat times : %d", repeat_times);

                auto angles = config["experiment"]["motor_angles"];
                if (!angles || !angles.IsSequence())
                {
                    RCLCPP_ERROR(this->get_logger(), "motor_angles not found or not a sequence.");
                    return;
                }

                for (int r = 0; r < repeat_times; r++) {
                    RCLCPP_INFO(this->get_logger(), "==== Round %d/%d ====", r+1, repeat_times);

                    for (const auto &row : angles)
                    {
                        if (stop_flag_) {
                            RCLCPP_WARN(this->get_logger(), "Experiment interrupted!");
                            return;
                        }

                        std::vector<int16_t> angle_values;
                        for (const auto &value : row)
                        {
                            angle_values.push_back(value.as<int16_t>()); // 读取数据填充进angle_values
                        }
                        auto request = std::make_shared<MotorAngles::Request>();
                        request->motor_angles = angle_values;
                        auto future = motor_angle_cli_->async_send_request(
                            request,
                            [this](rclcpp::Client<MotorAngles>::SharedFuture future_response) {
                                auto response = future_response.get();
                                RCLCPP_INFO(this->get_logger(), "Service response: %d", response->sum);
                            });
                        for(size_t i = 0; i < motor_count_; i++) {
                            RCLCPP_INFO(this->get_logger(), "Set motor %zu angle: %d", i+1, angle_values[i]);
                        }
                        
                        std::this_thread::sleep_for(std::chrono::milliseconds(time_interval));
                    }
                }
            }
            catch (const YAML::Exception &e)
            {
                RCLCPP_ERROR(this->get_logger(), "Error parsing YAML file: %s", e.what());
            }
        }
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExperimentLoop>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}