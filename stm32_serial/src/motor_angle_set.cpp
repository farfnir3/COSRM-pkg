#include <functional>
#include <memory>
#include <string>
#include <cstdint>
#include "serial/serial.h"
#include "rclcpp/rclcpp.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "std_msgs/msg/string.hpp"
#include "motor_angle/srv/motor_angle.hpp"
#include "motor_angle/srv/single_module.hpp"
using MotorAngles = motor_angle::srv::MotorAngle;
using SingleModule = motor_angle::srv::SingleModule;



serial::Serial ros_ser;
class MotorAngleSet : public rclcpp::Node {
    public:
        MotorAngleSet() : Node("motor_angle") {
            motor_angle_set_ = this->create_service<MotorAngles>(
                "motor_angle_set", std::bind(&MotorAngleSet::callback_set_angles, this, std::placeholders::_1, std::placeholders::_2));

            single_module_set_ = this->create_service<SingleModule>(
                "single_module_set", std::bind(&MotorAngleSet::callback_set_module, this, std::placeholders::_1, std::placeholders::_2));
            
            ros_ser.setPort("/dev/ttyUSB0");
            ros_ser.setBaudrate(115200);
            serial::Timeout to =serial::Timeout::simpleTimeout(1000);
            ros_ser.setTimeout(to);
            try {
                ros_ser.open();
            } 
            catch (serial::IOException& err) {
                RCLCPP_ERROR(this->get_logger(), "Open serial failed!!");
                rclcpp::shutdown();
            }
            RCLCPP_INFO(this->get_logger(),"Check serial port ttyUSB0");
            if (ros_ser.isOpen()) {
                RCLCPP_INFO(this->get_logger(),"Serial is opened");
                std::thread([this]() { this->readLoop(); }).detach();
            }
            else {
                RCLCPP_ERROR(this->get_logger(),"Serial port is not open!!!");
                rclcpp::shutdown();
            }
        }

        u_int8_t checksum_cal(u_int8_t buf[10], size_t len){
            uint8_t checksum = 0;
            for(size_t i = 0; i < len; i++){
                checksum += buf[i];
            }
            checksum = (~checksum & 0xff);
            return checksum;
        }

    private:
        rclcpp::Service<MotorAngles>::SharedPtr motor_angle_set_;
        rclcpp::Service<SingleModule>::SharedPtr single_module_set_;
        size_t motor_count = 8;    //电机数量

        void callback_set_angles(const std::shared_ptr<MotorAngles::Request> req, std::shared_ptr<MotorAngles::Response> rep) {
            size_t counts = std::size(req->motor_angles);
            std::cout<<"size of request is "<<counts<<std::endl;
            if (counts != motor_count){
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
                    //std::cout<<"wrong angle: "<< i+1 <<std::endl;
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
            //std::cout<<"The telegram is "<<telegram_<<std::endl;
            ros_ser.write(buffer, (2*counts)+2);
        }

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
            if (buffer[1] > 4) {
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

        void readLoop() {
            while (rclcpp::ok()) {
                try {
                    std::string data = ros_ser.read(ros_ser.available());
                    if(data != "") {
                    RCLCPP_INFO(this->get_logger(), "Received: \n%s", data.c_str());}
                } catch (serial::PortNotOpenedException& e) {
                    RCLCPP_ERROR(this->get_logger(), "Port not open");
                    break; 
                } catch (serial::SerialException& e) {
                    RCLCPP_ERROR(this->get_logger(), e.what());
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            }
        }

        std::string uint8ToHexString(const uint8_t arr[], size_t length) {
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