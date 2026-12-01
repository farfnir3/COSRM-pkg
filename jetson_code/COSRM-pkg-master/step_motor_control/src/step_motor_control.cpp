/*
步进电机控制说明：
    PR寄存器0-2
    PR0：用于位置控制
    PR1：用于速度控制
    PR2：用于速度控制
*/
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
using namespace std::chrono_literals;

#include "serial/serial.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "yaml-cpp/yaml.h"
// #include "motor_angle/srv/step_motor.hpp"
// using StepMotor = motor_angle::srv::StepMotor;

serial::Serial step_ser_;
class StepMotorControl : public rclcpp::Node {
    public:
        StepMotorControl() : Node("step_motor") {
            // step_motor_set_ = this->create_service<StepMotor>(
            //     "/step_motor_set", std::bind(&StepMotorControl::callback_set_step, this, std::placeholders::_1, std::placeholders::_2));

            keyboard_input_sub_ = this->create_subscription<std_msgs::msg::String>(
                "/key_input", 10, std::bind(&StepMotorControl::keyboard_input_callback, this, std::placeholders::_1));

            // === 读取配置文件 === //
            std::string config_path = this->declare_parameter<std::string>(
                "config_file", "src/step_motor_control/config/config.yaml");
            RCLCPP_INFO(this->get_logger(), "Loading configuration from: %s", config_path.c_str());

            try {
                YAML::Node config = YAML::LoadFile(config_path);
    
                // 检查并读取字段
                if (!config["port_name"] || !config["baud_rate"] ||
                    !config["timeout_ms"] || !config["motor_vel"])
                {
                    RCLCPP_ERROR(this->get_logger(), "Missing required fields in config file!");
                    return;
                }
    
                port_name_ = config["port_name"].as<std::string>();
                baud_rate_ = config["baud_rate"].as<int>();
                motor_vel_ = config["motor_vel"].as<uint16_t>();
                timeout_ms_ = config["timeout_ms"].as<int>();
    
                RCLCPP_INFO(this->get_logger(), "= Motor Angle Node Configuration =");
                RCLCPP_INFO(this->get_logger(), "Port Name   : %s", port_name_.c_str());
                RCLCPP_INFO(this->get_logger(), "Baud Rate   : %d", baud_rate_);
                RCLCPP_INFO(this->get_logger(), "Motor Vel   : %d rpm", motor_vel_);
                RCLCPP_INFO(this->get_logger(), "Timeout (ms): %d", timeout_ms_);
                RCLCPP_INFO(this->get_logger(), "==================================");
    
                // === 串口初始化 ===    
                if (initSerial(port_name_, baud_rate_, timeout_ms_)) {
                    RCLCPP_INFO(this->get_logger(), "Serial initialized successfully.");
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Serial initialization failed!");
                    rclcpp::shutdown();
                }

            } catch (const YAML::BadFile &e) {
                RCLCPP_ERROR(this->get_logger(), "Failed to load config file: %s", e.what());
                rclcpp::shutdown();
            }
        }

    private:
        // rclcpp::Service<StepMotor>::SharedPtr step_motor_set_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keyboard_input_sub_;

        std::string port_name_;
        int baud_rate_;
        int motor_vel_;
        int timeout_ms_;

        // ===== 回调函数 =====
        // void callback_set_step(const std::shared_ptr<StepMotor::Request> req, std::shared_ptr<StepMotor::Response> rep) {
        //     //coding
            
        //     /* 单寄存器写入操作：（电机号，寄存器地址，写入值） */
        //     // write_single_register(0x01, 0x6201, ); // PR0 位置high
        //     // std::this_thread::sleep_for(50ms);
        //     // write_single_register(0x01, 0x6202, ); // PR0 位置low
        //     // std::this_thread::sleep_for(50ms);
        // }

        void keyboard_input_callback(const std_msgs::msg::String::SharedPtr msg) {
            //coding
            RCLCPP_INFO(this->get_logger(), "Received key: '%s'", msg->data.c_str());
            if (msg->data == "t") {
                RCLCPP_INFO(this->get_logger(), "Keyboard input test---OK!");
            } else if (msg->data == "LEFT") {   //逆时针
                RCLCPP_INFO(this->get_logger(), "==Rotate counterclockwise==");
                PR1_action();
            } else if (msg->data == "RIGHT") {  //顺时针
                RCLCPP_INFO(this->get_logger(), "==Rotate clockwise==");
                PR2_action();
            } else if (msg->data == "DOWN") {   //停止电机旋转
                RCLCPP_INFO(this->get_logger(), "==Shutdown step motor==");
                step_shut_down();
            }
        }

        // ===== 初始化 =====
        bool initSerial(const std::string &port, int baud, int timeout_ms)
        {
            step_ser_.setPort(port);
            step_ser_.setBaudrate(baud);
            serial::Timeout to = serial::Timeout::simpleTimeout(timeout_ms);
            step_ser_.setTimeout(to);

            try {
                step_ser_.open();
            } catch (serial::IOException &err) {
                RCLCPP_ERROR(this->get_logger(), "Open serial failed: %s", err.what());
                return false;
            }

            RCLCPP_INFO(this->get_logger(), "Checking serial port: %s", port.c_str());
            if (step_ser_.isOpen()) {
                RCLCPP_INFO(this->get_logger(), "Serial port opened successfully.");
                //Init of step motor
                step_motor_init();
                return true;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Serial port is not open!");
                return false;
            }
        }

        void step_motor_init() {
            //coding
            /* 目前使用：PR0～PR2
                    PR0：为位置模式保留
                    PR1：正方向速度模式，速度大小于config中设置
                    PR2：反方向速度模式，速度大小于config中设置
            */

            /*
            RCLCPP_INFO(this->get_logger(), "Init motor PR0...");
            write_single_register(0x01, 0x6200, 0x0041); // PR0 相对位置模式 
            // write_single_register(0x01, 0x6200, 0x0001); // PR0 绝对位置模式 
            std::this_thread::sleep_for(50ms);
            write_single_register(0x01, 0x6203, 0x0258); // PR0 速度
            std::this_thread::sleep_for(50ms);
            write_single_register(0x01, 0x6204, 0x0032); // PR0 加速度
            std::this_thread::sleep_for(50ms);
            write_single_register(0x01, 0x6205, 0x0032); // PR0 减速度
            std::this_thread::sleep_for(50ms);
            */

            RCLCPP_INFO(this->get_logger(), "Init motor PR1...");
            write_single_register(0x01, 0x6208, 0x0002);  //PR1速度模式
            std::this_thread::sleep_for(50ms);
            write_single_register(0x01, 0x620B, motor_vel_);  //速度设置
            std::this_thread::sleep_for(50ms);

            RCLCPP_INFO(this->get_logger(), "Init motor PR2...");
            write_single_register(0x01, 0x6210, 0x0002);  //PR2速度模式
            std::this_thread::sleep_for(50ms);
            write_single_register(0x01, 0x6213, (0xFFFF - motor_vel_));  //速度设置
            std::this_thread::sleep_for(50ms);

            RCLCPP_INFO(this->get_logger(), "Motor init done");
        }

        void step_shut_down() {
            uint8_t shutdown_tel[8] = {
                0x01, 0x06, 0x60, 0x02, 0x00, 0x40, 0x37, 0xFA  //急停报文
            };
            step_ser_.write(shutdown_tel, 8);
        }

        void PR1_action() {
            uint8_t PR1_act_tel[8] = {
                0x01, 0x06, 0x60, 0x02, 0x00, 0x11, 0xF6, 0x06  //PR1运行报文
            }; 
            step_ser_.write(PR1_act_tel, 8);
        }

        void PR2_action() {
            uint8_t PR2_act_tel[8] = {
                0x01, 0x06, 0x60, 0x02, 0x00, 0x12, 0xB6, 0x07  //PR2运行报文
            }; 
            step_ser_.write(PR2_act_tel, 8);
        }

        // ===== 工具函数 =====
        u_int16_t check_crc16_cal(u_int8_t *buf, size_t len) { //校验位计算
            uint16_t crc = 0xFFFF;
            for (size_t i = 0; i < len; i++) {
                crc ^= buf[i];
                for (int j = 0; j < 8; j++) {
                    if (crc & 0x0001)
                        crc = (crc >> 1) ^ 0xA001;
                    else
                        crc >>= 1;
                }
            }
            return crc;
        }

        bool write_single_register(uint8_t slave, uint16_t reg, uint16_t value) {  //寄存器写操作 | slave---设备号 reg---寄存器地址 value---写入值
            std::vector<uint8_t> frame;

            frame.push_back(slave);
            frame.push_back(0x06);   //单数据写入
            frame.push_back(reg >> 8);
            frame.push_back(static_cast<uint8_t>(reg & 0xFF));
            frame.push_back(value >> 8);
            frame.push_back(static_cast<uint8_t>(value & 0xFF));

            uint16_t crc = check_crc16_cal(frame.data(), frame.size());  //crc16校验码计算
            frame.push_back(crc & 0xFF);        // CRC low
            frame.push_back((crc >> 8) & 0xFF); // CRC high

            step_ser_.write(frame);

            // 等待回应（写入成功返回写入报文）
            rclcpp::sleep_for(std::chrono::milliseconds(50));

            if (step_ser_.available() >= 8) {
                std::vector<uint8_t> resp(8);
                step_ser_.read(resp, 8);
                return true; // 简化：只要有回应就认为成功
            }

            RCLCPP_WARN(this->get_logger(), "No response from motor");
            return false;
        }

        std::string uint8ToHexString(const uint8_t arr[], size_t length) { //进制转换
            std::stringstream ss;
            ss << std::hex << std::setfill('0');
            for (size_t i = 0; i < length; ++i) {
                ss << std::setw(2) << static_cast<int>(arr[i]);
            }
            return ss.str();
        }

};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<StepMotorControl>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    step_ser_.close();
    return 0;
}