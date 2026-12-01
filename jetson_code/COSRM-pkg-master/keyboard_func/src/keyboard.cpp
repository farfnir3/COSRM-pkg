#include <termios.h>
#include <unistd.h>
#include <stdio.h>
#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class KeyboardPublisher : public rclcpp::Node {
public:
    KeyboardPublisher() : Node("keyboard_publisher") {
        pub_ = this->create_publisher<std_msgs::msg::String>("key_input", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&KeyboardPublisher::checkKeyboard, this)
        );
        setNonBlockingMode(true);
        RCLCPP_INFO(this->get_logger(), "Keyboard control node started. Press q to quit.");
    }

    ~KeyboardPublisher() {
        setNonBlockingMode(false);
    }

private:
    void checkKeyboard() {
        int c = getchar();
        if (c == EOF) return; // 没有输入

        std_msgs::msg::String msg;

        // 检测功能键
        if (c == 27) { // 27 = ESC
            // 检查是否是箭头键序列
            if (getchar() == '[') {
                switch(getchar()) {
                    case 'A': msg.data = "UP"; break;
                    case 'B': msg.data = "DOWN"; break;
                    case 'C': msg.data = "RIGHT"; break;
                    case 'D': msg.data = "LEFT"; break;
                    default: msg.data = "UNKNOWN_ESC_SEQ"; break;
                }
            } else {
                msg.data = "ESC";
            }
        } else if (c == 127) { // Backspace (DEL)
            msg.data = "BACKSPACE";
        } else if (c == 10) { // Enter
            msg.data = "ENTER";
        } else {
            // 普通字符
            msg.data = std::string(1, static_cast<char>(c));
            if (c == 'q') {
                RCLCPP_INFO(this->get_logger(), "Exit key pressed.");
                rclcpp::shutdown();
            }
            
        }

        pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Pressed: %s", msg.data.c_str());
    }

    void setNonBlockingMode(bool enable) {
        static struct termios oldt, newt;
        if (enable) {
            tcgetattr(STDIN_FILENO, &oldt);
            newt = oldt;
            newt.c_lflag &= ~(ICANON | ECHO);
            tcsetattr(STDIN_FILENO, TCSANOW, &newt);
        } else {
            tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
        }
    }

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
 
int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KeyboardPublisher>());
    rclcpp::shutdown();
    return 0;
}