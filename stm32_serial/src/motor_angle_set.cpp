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
using MotorAngles = motor_angle::srv::MotorAngle;



serial::Serial ros_ser;
class MotorAngleSet : public rclcpp::Node {
    public:
        MotorAngleSet() : Node("motor_angle") {
            motor_angle_set_ = this->create_service<MotorAngles>(
                "motor_angle_set", std::bind(&MotorAngleSet::callback_dec2hex, this, std::placeholders::_1, std::placeholders::_2));
        }

        u_int8_t checksum_cal(u_int8_t buf[6], size_t len){
            uint8_t checksum = 0;
            for(size_t i = 0; i < len; i++){
                checksum += buf[i];
            }
            checksum = (~checksum & 0xff);
            return checksum;
        }

    private:
        rclcpp::Service<MotorAngles>::SharedPtr motor_angle_set_;
        size_t motor_count = 2;

        void callback_dec2hex(const std::shared_ptr<MotorAngles::Request> req, std::shared_ptr<MotorAngles::Response> rep) {
            RCLCPP_INFO(this->get_logger(), "Set motor angle: [%d,%d]",req->motor_angles[0], req->motor_angles[1]);

            uint8_t buffer[10] = {0};
            int check_flag = 1;
            
            buffer[0] = 0x01;
            for(size_t i = 0; i < motor_count; i++){
                if(req->motor_angles[i] < 0 || req->motor_angles[i] > 10000) {
                    std::cout<<"wrong data: "<< i <<std::endl;
                    check_flag = 0;
                }

                u_int8_t highbyte = static_cast<uint8_t>((req->motor_angles[i] >> 8) & 0xFF);
                u_int8_t lowbyte = static_cast<uint8_t>(req->motor_angles[i] & 0xFF);
                buffer[2*i+1] = highbyte;
                buffer[2*i+2] = lowbyte;

                if(check_flag == 1){
                    rep->sum = checksum_cal(buffer, 2*motor_count+1);
                    buffer[(2*motor_count)+1] = rep->sum;
                }
            }
            std::string telegram_ = uint8ToHexString(buffer, (2*motor_count)+1);
            std::cout<<telegram_<<std::endl;
            ros_ser.write(buffer, 6);
            //ros_ser.write(buffer, 6);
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


int main(int argc, char *argv[]){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotorAngleSet>();
    ros_ser.setPort("/dev/ttyUSB0");
    ros_ser.setBaudrate(115200);
    serial::Timeout to =serial::Timeout::simpleTimeout(1000);
    ros_ser.setTimeout(to);
    try {
        ros_ser.open();
    } 
    catch (serial::IOException& err) {
        RCLCPP_ERROR(node->get_logger(), "Open serial failed!!");
        rclcpp::shutdown();
        return -1;
    }
    RCLCPP_INFO(node->get_logger(),"Check serial port ttyUSB0");
    if (ros_ser.isOpen())
        RCLCPP_INFO(node->get_logger(),"Serial is opened");
    else {
        RCLCPP_ERROR(node->get_logger(),"Serial port is not open!!!");
        rclcpp::shutdown();
        return -1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    ros_ser.close();
    return 0;
}