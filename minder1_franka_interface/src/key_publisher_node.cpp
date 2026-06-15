#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <termios.h>
#include <unistd.h>
#include <signal.h>
#include <atomic>
#include <errno.h>
#include <string.h>

std::atomic<bool> g_running(true);

void signalHandler(int sig) {
    (void)sig;
    g_running = false;
}

class KeyPublisherNode : public rclcpp::Node {
public:
    KeyPublisherNode() : Node("key_publisher") {
        publisher_ = this->create_publisher<std_msgs::msg::Int32>("key_input", 10);

        RCLCPP_INFO(this->get_logger(), "KeyPublisher started");
        RCLCPP_INFO(this->get_logger(), "Publishing to: key_input");
        RCLCPP_INFO(this->get_logger(), "Press any key to publish, Ctrl+C to exit");
    }

    void run() {
        // 检查 stdin 是否是终端
        if (!isatty(STDIN_FILENO)) {
            RCLCPP_ERROR(this->get_logger(), "stdin is NOT a terminal! Cannot read keyboard input.");
            RCLCPP_ERROR(this->get_logger(), "Please run this node directly in a terminal, not through launch file.");
            return;
        }
        // RCLCPP_INFO(this->get_logger(), "stdin is a terminal - OK");

        struct termios old_settings, new_settings;

        // 检查 tcgetattr 是否成功
        if (tcgetattr(STDIN_FILENO, &old_settings) != 0) {
            RCLCPP_ERROR(this->get_logger(), "tcgetattr failed: %s", strerror(errno));
            return;
        }
        // RCLCPP_INFO(this->get_logger(), "tcgetattr success - OK");

        new_settings = old_settings;
        new_settings.c_lflag &= ~(ICANON | ECHO);
        new_settings.c_cc[VMIN] = 1;   // 改成1：阻塞直到至少有1个字符
        new_settings.c_cc[VTIME] = 0;  // 改成0：无超时

        // 检查 tcsetattr 是否成功
        if (tcsetattr(STDIN_FILENO, TCSANOW, &new_settings) != 0) {
            RCLCPP_ERROR(this->get_logger(), "tcsetattr failed: %s", strerror(errno));
            return;
        }
        // RCLCPP_INFO(this->get_logger(), "tcsetattr success - OK");
        RCLCPP_INFO(this->get_logger(), "=== Ready! Press any key now ===");

        while (rclcpp::ok() && g_running) {
            int ch = getchar();

            if (ch == EOF) {
                RCLCPP_WARN(this->get_logger(), "getchar returned EOF, errno: %s", strerror(errno));
                break;
            }

            // 发布按键
            auto msg = std_msgs::msg::Int32();
            msg.data = ch;
            publisher_->publish(msg);

            // 显示按键信息
            if (ch >= 32 && ch <= 126) {
                RCLCPP_INFO(this->get_logger(), "Published: '%c' (ASCII: %d)", (char)ch, ch);
            } else {
                RCLCPP_INFO(this->get_logger(), "Published: (Code: %d)", ch);
            }
        }

        // 恢复终端设置
        tcsetattr(STDIN_FILENO, TCSANOW, &old_settings);
        RCLCPP_INFO(this->get_logger(), "KeyPublisher stopped");
    }

private:
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;
};

int main(int argc, char* argv[]) {
    signal(SIGINT, signalHandler);

    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyPublisherNode>();

    node->run();

    rclcpp::shutdown();
    return 0;
}