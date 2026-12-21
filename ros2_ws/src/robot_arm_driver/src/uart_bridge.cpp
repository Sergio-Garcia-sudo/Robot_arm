#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
 
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
 
#include <cerrno>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
 
/*
 * Trama hacia el ESP32:
 *   0xAA | float num_points | num_points × 6 floats | CRC8 | 0xBB
 * El CRC8 (polinomio 0x07) cubre todo lo que va entre 0xAA y el CRC.
 */
 
static constexpr uint8_t FRAME_START = 0xAA;
static constexpr uint8_t FRAME_END   = 0xBB;
static constexpr size_t  FLOATS_PER_POINT = 6;
 
static uint8_t crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}
 
class UartBridge : public rclcpp::Node {
public:
    UartBridge() : Node("uart_bridge"), serial_fd_(-1) {
        this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        std::string port_name = this->get_parameter("port").as_string();
 
        if (!init_serial(port_name)) {
            RCLCPP_ERROR(this->get_logger(), "No se pudo abrir el puerto %s: %s", port_name.c_str(), strerror(errno));
            return;
        }
 
        sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/motor_angles", 10, std::bind(&UartBridge::anglesCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Uart bridge listo en %s", port_name.c_str());
    }
 
    ~UartBridge() {
        if (serial_fd_ != -1) close(serial_fd_);
    }
 
private:
    bool init_serial(const std::string &port_name) {
        serial_fd_ = open(port_name.c_str(), O_RDWR | O_NOCTTY);
        if (serial_fd_ < 0) return false;
 
        struct termios tty;
        memset(&tty, 0, sizeof(tty));
        if (tcgetattr(serial_fd_, &tty) != 0) return false;
 
        cfmakeraw(&tty);                 // modo binario puro (sin traducción de bytes)
        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);
        tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
        tty.c_cflag |= CS8 | CREAD | CLOCAL;
        tty.c_cflag &= ~HUPCL;           // no bajar DTR al cerrar (evita resetear el ESP32)
 
        if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) return false;
        tcflush(serial_fd_, TCIOFLUSH);
        return true;
    }
 
    bool write_all(const uint8_t *data, size_t len) {
        while (len > 0) {
            ssize_t w = write(serial_fd_, data, len);
            if (w < 0) {
                if (errno == EINTR) continue;
                return false;
            }
            data += w;
            len -= static_cast<size_t>(w);
        }
        return true;
    }
 
    void anglesCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (serial_fd_ < 0) return;
 
        const auto &d = msg->data;
        if (d.empty() || (d.size() - 1) % FLOATS_PER_POINT != 0 ||
            static_cast<size_t>(d[0]) != (d.size() - 1) / FLOATS_PER_POINT) {
            RCLCPP_ERROR(this->get_logger(), "Mensaje con tamaño inconsistente (%zu floats), no se envía", d.size());
            return;
        }
 
        // Armar la trama completa y mandarla de una sola vez
        std::vector<uint8_t> frame;
        frame.reserve(d.size() * sizeof(float) + 3);
        frame.push_back(FRAME_START);
        const uint8_t *payload = reinterpret_cast<const uint8_t *>(d.data());
        frame.insert(frame.end(), payload, payload + d.size() * sizeof(float));
        frame.push_back(crc8(frame.data() + 1, frame.size() - 1));
        frame.push_back(FRAME_END);
 
        if (!write_all(frame.data(), frame.size())) {
            RCLCPP_ERROR(this->get_logger(), "Error escribiendo al puerto serie: %s", strerror(errno));
            return;
        }
        tcdrain(serial_fd_);
 
        RCLCPP_INFO(this->get_logger(), "Trayectoria enviada: %d puntos, %zu bytes",
                    static_cast<int>(d[0]), frame.size());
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