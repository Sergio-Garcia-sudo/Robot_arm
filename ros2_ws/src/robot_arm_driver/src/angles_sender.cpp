#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#include <fcntl.h>  
#include <termios.h> 
#include <unistd.h>  

#include <chrono>
#include <cstring>
#include <memory>
#include <string>

class UartBridge : public rclcpp::Node{
    public:
        UartBridge() : Node("uart_bridge"), serial_fd_(-1) {
            this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
            std::string port_name = this->get_parameter("port").as_string();
            
            if(!init_serial(port_name)){
                RCLCPP_ERROR(this->get_logger(), "Failed to open serial port");
                return;
            }

            sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>("/motor_angles", 10, std::bind(&UartBridge::anglesCallback, this, std::placeholders::_1));
            RCLCPP_INFO(this->get_logger(), "Uart bridge node initialized and ready to send angles.");

        }

        ~UartBridge(){
            if(serial_fd_ != -1){
                close(serial_fd_);
            }
        }


    private:
        bool init_serial(const std::string& port_name){
            serial_fd_ = open(port_name.c_str(), O_RDWR | O_NOCTTY);

            if(serial_fd_ < 0){
                return false;
            }

            struct termios tty;
            memset(&tty, 0, sizeof(tty));

            if(tcgetattr(serial_fd_, &tty) != 0){
                return false;
            }

            cfsetospeed(&tty, B115200);
            cfsetispeed(&tty, B115200);
            tty.c_cflag &= ~PARENB;        
            tty.c_cflag &= ~CSTOPB;        
            tty.c_cflag &= ~CSIZE;
            tty.c_cflag |= CS8;            
            tty.c_cflag &= ~CRTSCTS;       
            tty.c_cflag |= CREAD | CLOCAL;
            tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
            tty.c_iflag &= ~(IXON | IXOFF | IXANY);
            tty.c_oflag &= ~OPOST;
            if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
                return false;
            }

            return true;
        }
        void anglesCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
            if (serial_fd_ < 0) return;

            uint8_t start_byte = 0xAA;
            uint8_t end_byte   = 0xBB;

            write(serial_fd_, &start_byte, 1);

            size_t bytes_to_send = msg->data.size() * sizeof(float);
            write(serial_fd_, msg->data.data(), bytes_to_send);

            write(serial_fd_, &end_byte, 1);

            RCLCPP_INFO(this->get_logger(), "Sent %zu angles to serial port.", msg->data.size());
        }

        int serial_fd_;
        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_;

};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UartBridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}