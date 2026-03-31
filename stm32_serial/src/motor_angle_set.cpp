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

#include "serial/serial.h"
#include "rclcpp/rclcpp.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "std_msgs/msg/string.hpp"
#include "yaml-cpp/yaml.h"
#include "motor_angle/srv/claw_angle.hpp"
#include "motor_angle/srv/motor_angle.hpp"
#include "motor_angle/srv/single_module.hpp"
#include "motor_angle/msg/motor_state.hpp"
using ClawAngle = motor_angle::srv::ClawAngle;
using MotorAngles = motor_angle::srv::MotorAngle;
using SingleModule = motor_angle::srv::SingleModule;
using MotorState = motor_angle::msg::MotorState;



serial::Serial ros_ser;
class MotorAngleSet : public rclcpp::Node {
    public:
        MotorAngleSet() : Node("motor_angle") {
            motor_angle_set_ = this->create_service<MotorAngles>(
                "/motor_angle_set", std::bind(&MotorAngleSet::callback_set_angles, this, std::placeholders::_1, std::placeholders::_2));

            single_module_set_ = this->create_service<SingleModule>(
                "/single_module_set", std::bind(&MotorAngleSet::callback_set_module, this, std::placeholders::_1, std::placeholders::_2));

            // 新建夹爪控制service
            claw_set_ = this->create_service<ClawAngle>(
                "/claw_set", std::bind(&MotorAngleSet::callback_set_claw, this, std::placeholders::_1, std::placeholders::_2));
                
            motor_state_pub_ = this->create_publisher<MotorState>("motor_state", 10);
            
            keyboard_input_sub_ = this->create_subscription<std_msgs::msg::String>(
                "/key_input", 10, std::bind(&MotorAngleSet::keyboard_input_callback, this, std::placeholders::_1));

            motor_angle_cli_ = this->create_client<MotorAngles>("/motor_angle_set");

            // === 读取配置文件 === //
            std::string config_path = this->declare_parameter<std::string>(
                "config_file", "src/stm32_serial/config/config.yaml");
            RCLCPP_INFO(this->get_logger(), "Loading configuration from: %s", config_path.c_str());
    
            try {
                YAML::Node config = YAML::LoadFile(config_path);
    
                // 检查并读取字段
                if (!config["port_name"] || !config["baud_rate"] ||
                    !config["timeout_ms"] || !config["motor_count"] || 
                    !config["port_interrupt_times"])
                {
                    RCLCPP_ERROR(this->get_logger(), "Missing required fields in config file!");
                    return;
                }
    
                port_name_ = config["port_name"].as<std::string>();
                baud_rate_ = config["baud_rate"].as<int>();
                timeout_ms_ = config["timeout_ms"].as<int>();
                motor_count_ = config["motor_count"].as<size_t>();
                port_interrupt_times_ = config["port_interrupt_times"].as<size_t>();
    
                RCLCPP_INFO(this->get_logger(), "= Motor Angle Node Configuration =");
                RCLCPP_INFO(this->get_logger(), "Port Name   : %s", port_name_.c_str());
                RCLCPP_INFO(this->get_logger(), "Baud Rate   : %d", baud_rate_);
                RCLCPP_INFO(this->get_logger(), "Timeout (ms): %d", timeout_ms_);
                RCLCPP_INFO(this->get_logger(), "Motor Count : %ld", motor_count_);
                RCLCPP_INFO(this->get_logger(), "Inter times : %ld", port_interrupt_times_);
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
            } catch (const YAML::Exception &e) {
                RCLCPP_ERROR(this->get_logger(), "YAML parsing error: %s", e.what());
                rclcpp::shutdown();
            }


            // === 超时清理定时器初始化 ===
            last_receive_time_ = this->now();
            timeout_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100),
                std::bind(&MotorAngleSet::checkTimeout, this));
        }


    private:
        // ===== ROS接口初始化 =====
        rclcpp::Service<ClawAngle>::SharedPtr claw_set_;
        rclcpp::Service<MotorAngles>::SharedPtr motor_angle_set_;
        rclcpp::Service<SingleModule>::SharedPtr single_module_set_;
        rclcpp::Publisher<MotorState>::SharedPtr motor_state_pub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keyboard_input_sub_;
        rclcpp::Client<MotorAngles>::SharedPtr motor_angle_cli_;

        // ===== 数据处理参数初始化 =====
        std::string port_name_;
        int baud_rate_;
        int timeout_ms_;
        size_t motor_count_;
        size_t port_interrupt_times_;

        std::string buffer_;
        std::unordered_map<std::string, std::vector<int>> parsedData_;
        size_t public_times = 0;

        // ===== 超时控制参数初始化 =====
        rclcpp::Time last_receive_time_;
        rclcpp::TimerBase::SharedPtr timeout_timer_;

        // ===== 电机控制程序 =====
        // 全电机控制
        void callback_set_claw(const std::shared_ptr<ClawAngle::Request> req, std::shared_ptr<ClawAngle::Response> rep) {
            RCLCPP_INFO(this->get_logger(), "Set claw angle: %d", req->claw_angle);
            
            uint8_t buffer[4] = {0};

            buffer[0] = 0x04;
            if(req->claw_angle < 0 || req->claw_angle > 255) {
                RCLCPP_WARN(this->get_logger(), "Wrong angle input for claw!");
                return;
            }

            u_int8_t highbyte = static_cast<uint8_t>((req->claw_angle >> 8) & 0xFF);
            u_int8_t lowbyte = static_cast<uint8_t>(req->claw_angle & 0xFF);
            buffer[1] = highbyte;
            buffer[2] = lowbyte;

            rep->sum = checksum_cal(buffer, 3);
            buffer[3] = rep->sum;

            std::string telegram_ = uint8ToHexString(buffer, 4);
            RCLCPP_INFO(this->get_logger(), "The telegram is %s", telegram_.c_str());
            ros_ser.write(buffer, 4);
        }

        void callback_set_angles(const std::shared_ptr<MotorAngles::Request> req, std::shared_ptr<MotorAngles::Response> rep) {
            size_t counts = std::size(req->motor_angles);
            std::cout<<"size of request is "<<counts<<std::endl;
            if (counts != motor_count_){
                RCLCPP_WARN(this->get_logger(), "Wrong motor counts, check again!");
                return;
            }
            for(size_t i = 0; i < counts; i++) {
                RCLCPP_INFO(this->get_logger(), "Set motor %zu angle: %d", i+1, req->motor_angles[i]);
            }

            uint8_t buffer[20] = {0};
            
            buffer[0] = 0x01;
            for(size_t i = 0; i < counts; i++) {
                if(req->motor_angles[i] < 0 || req->motor_angles[i] > 10000) {
                    RCLCPP_WARN(this->get_logger(), "Wrong angle input: %zu", i+1);
                    return;
                }

                u_int8_t highbyte = static_cast<uint8_t>((req->motor_angles[i] >> 8) & 0xFF);
                u_int8_t lowbyte = static_cast<uint8_t>(req->motor_angles[i] & 0xFF);
                buffer[2*i+1] = highbyte;
                buffer[2*i+2] = lowbyte;
            }
            rep->sum = checksum_cal(buffer, 2*counts+1);
            buffer[(2*counts)+1] = rep->sum;

            std::string telegram_ = uint8ToHexString(buffer, (2*counts)+2);
            RCLCPP_INFO(this->get_logger(), "The telegram is %s", telegram_.c_str());
            ros_ser.write(buffer, (2*counts)+2);
        }

        // 单模块控制
        void callback_set_module(const std::shared_ptr<SingleModule::Request> req, std::shared_ptr<SingleModule::Response> rep) {
            size_t counts = std::size(req->motor_angles);
            std::cout<<"size of request is "<<counts<<std::endl;
            if (counts != 2){
                RCLCPP_WARN(this->get_logger(), "Wrong motor counts, check again!");
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Set module %d angles: %d, %d", req->module_id, req->motor_angles[0], req->motor_angles[1]);
            
            uint8_t buffer[10] = {0};

            buffer[0] = 0x03;
            buffer[1] = static_cast<uint8_t>(req->module_id);
            if (buffer[1] > 5) {
                RCLCPP_WARN(this->get_logger(), "Wrong module id, check again!");
                return;
            }
            for(size_t i = 0; i < 2; i++) {
                if(req->motor_angles[i] < 0 || req->motor_angles[i] > 10000) {
                    RCLCPP_WARN(this->get_logger(), "Wrong angle input: %zu", i+1);
                    //std::cout<<"wrong angle: "<< i+1 <<std::endl;
                    return;
                }

                u_int8_t highbyte = static_cast<uint8_t>((req->motor_angles[i] >> 8) & 0xFF);
                u_int8_t lowbyte = static_cast<uint8_t>(req->motor_angles[i] & 0xFF);
                buffer[2*i+2] = highbyte;
                buffer[2*i+3] = lowbyte;
            }
            rep->sum = checksum_cal(buffer, 6);
            buffer[6] = rep->sum;

            std::string telegram_ = uint8ToHexString(buffer, 7);
            RCLCPP_INFO(this->get_logger(), "The telegram is %s", telegram_.c_str());
            //std::cout<<"The telegram is "<<telegram_<<std::endl;
            ros_ser.write(buffer, 7);
        }

        // 电机参数topic输出
        void publishData() {
            auto msg = MotorState();
    
            if (parsedData_.count("Position")) {
                msg.position = parsedData_["Position"];
            }
            if (parsedData_.count("Torque")) {
                msg.torque = parsedData_["Torque"];
            }
    
            motor_state_pub_->publish(msg);
            // RCLCPP_INFO(this->get_logger(),
            //             "MotorState: Position=%zu Torque=%zu",
            //             msg.position.size(), msg.torque.size());
        }

        // ===== 串口数据读取程序 =====
        // 串口初始化
        bool initSerial(const std::string &port, int baud, int timeout_ms)
        {
            ros_ser.setPort(port);
            ros_ser.setBaudrate(baud);
            serial::Timeout to = serial::Timeout::simpleTimeout(timeout_ms);
            ros_ser.setTimeout(to);

            try {
                ros_ser.open();
            } catch (serial::IOException &err) {
                RCLCPP_ERROR(this->get_logger(), "Open serial failed: %s", err.what());
                return false;
            }

            RCLCPP_INFO(this->get_logger(), "Checking serial port: %s", port.c_str());
            if (ros_ser.isOpen()) {
                RCLCPP_INFO(this->get_logger(), "Serial port opened successfully.");
                // 启动读取线程
                std::thread([this]() { this->readLoop(); }).detach();
                return true;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Serial port is not open!");
                return false;
            }
        }

        // 串口回调
        void readLoop() {
            while (rclcpp::ok()) {
                try {
                    std::string data = ros_ser.read(ros_ser.available());
                    if(data != "") {
                        public_times++;
                        if(public_times >= port_interrupt_times_){
                            RCLCPP_INFO(this->get_logger(), "Received: \n%s", data.c_str());
                            public_times = 0;
                        }
                        handleIncomingData(data);
                    }
                } catch (serial::PortNotOpenedException& e) {
                    RCLCPP_ERROR(this->get_logger(), "Port not open");
                    break; 
                } catch (serial::SerialException& e) {
                    RCLCPP_ERROR(this->get_logger(), e.what());
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }

        // 超时处理
        void checkTimeout() {
            if (!buffer_.empty()) {
                auto now = this->now();
                auto diff = (now - last_receive_time_).seconds() * 1000.0; // 毫秒
    
                if (diff > timeout_ms_) {
                    // RCLCPP_WARN(this->get_logger(),
                    //             "Buffer timeout (%.0f ms) — clearing incomplete data: %s",
                    //             diff, buffer_.c_str());
                    buffer_.clear();
                }
            }
        }    

        // 数据解析
        std::vector<int> parseNumbers(const std::string& input) {
            std::vector<int> values;
            size_t start = input.find('[');
            size_t end   = input.find(']');
            if (start == std::string::npos || end == std::string::npos || start >= end) {
                return values; // 不完整
            }
        
            std::string numbers = input.substr(start + 1, end - start - 1);
            std::stringstream ss(numbers);
            std::string item;
        
            while (std::getline(ss, item, ',')) {
                try {
                    values.push_back(std::stoi(item));
                } catch (...) {
                    RCLCPP_WARN(rclcpp::get_logger("MotorStateParser"), "解析失败: %s", item.c_str());
                }
            }
            return values;
        }

        void handleIncomingData(const std::string& data) {
            last_receive_time_ = this->now(); // 更新最后接收时间
            buffer_ += data;  // 追加到缓存
    
            size_t endPos;
            while ((endPos = buffer_.find(']')) != std::string::npos) {
                std::string packet = buffer_.substr(0, endPos + 1);
                buffer_.erase(0, endPos + 1);
    
                size_t posStart = packet.find("Position:");
                size_t torqueStart = packet.find("Torque:");

                if (posStart != std::string::npos) {
                    size_t start = packet.find("[",posStart);
                    size_t end = packet.find("]", start);
                    if (start != std::string::npos && end != std::string::npos) {
                        std::string posData = packet.substr(posStart, end - posStart + 1);
                        parsedData_["Position"] = parseNumbers(posData);
                    }
                }

                if (torqueStart != std::string::npos) {
                    size_t start = packet.find("[", torqueStart);
                    size_t end = packet.find("]", start);
                    if (start != std::string::npos && end != std::string::npos) {
                        std::string torqueData = packet.substr(torqueStart, end - torqueStart + 1);
                        parsedData_["Torque"] = parseNumbers(torqueData);
                    }
                }

                // if (posStart == std::string::npos && torqueStart == std::string::npos) {
                //     RCLCPP_WARN(this->get_logger(), "未知数据包： %s", packet.c_str());
                // }
            }
            publishData();

        }

        // ===== 键盘控制 =====
        void keyboard_input_callback(const std_msgs::msg::String::SharedPtr msg) {
            RCLCPP_INFO(this->get_logger(), "Received key: '%s'", msg->data.c_str());

            // 键值识别
            if (msg->data == "t") {
                RCLCPP_INFO(this->get_logger(), "Keyboard input test---OK!");
            } else if (msg->data == "s") { //所有电机断电
                uint8_t buffer[10] = {0};
                buffer[0] = 0xff;
                buffer[1] = 0xff;
                ros_ser.write(buffer, 2);
                RCLCPP_INFO(this->get_logger(), "Shut down all motors. ");
            }
        }

        // ===== 工具函数 =====

        u_int8_t checksum_cal(u_int8_t buf[10], size_t len){ //校验位计算
            uint8_t checksum = 0;
            for(size_t i = 0; i < len; i++){
                checksum += buf[i];
            }
            checksum = (~checksum & 0xff);
            return checksum;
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
    auto node = std::make_shared<MotorAngleSet>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    ros_ser.close();
    return 0;
}