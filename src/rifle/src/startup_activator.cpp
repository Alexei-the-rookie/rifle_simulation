#include <rclcpp/rclcpp.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
#include <sys/wait.h>

class StartupActivator : public rclcpp::Node {
public:
    StartupActivator() : Node("startup_activator") {
        controllers_ = this->declare_parameter<std::vector<std::string>>(
            "controllers", std::vector<std::string>{"joint_state_broadcaster"});
        world_name_ = this->declare_parameter<std::string>("world_name", "empty");
        controller_manager_ = this->declare_parameter<std::string>(
            "controller_manager", "/controller_manager");
        switch_timeout_sec_ = this->declare_parameter<double>("switch_timeout_sec", 10.0);
    }

    bool activate_and_unpause() {
        std::string manager = controller_manager_;
        while (!manager.empty() && manager.back() == '/') {
            manager.pop_back();
        }
        const std::string service_name = manager + "/switch_controller";

        auto client = this->create_client<controller_manager_msgs::srv::SwitchController>(
            service_name);
        while (!client->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(this->get_logger(), "等待服务时 ROS 已关闭");
                return false;
            }
            RCLCPP_INFO(this->get_logger(), "等待 %s 服务...", service_name.c_str());
        }

        auto request =
            std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
        request->activate_controllers = controllers_;
        request->strictness =
            controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
        // 显式给足超时，避免 Gazebo 解除暂停较慢时按默认 1 s 超时退出
        request->timeout.sec = 5;
        request->timeout.nanosec = 0;

        auto future = client->async_send_request(request);

        // 先发出激活请求，再解除 Gazebo 暂停：物理开始前进时控制器已经就绪
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (!unpause_gazebo()) {
            return false;
        }

        const auto ret = rclcpp::spin_until_future_complete(
            this->get_node_base_interface(), future,
            std::chrono::duration<double>(switch_timeout_sec_));
        if (ret != rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "激活控制器超时");
            client->remove_pending_request(future);
            return false;
        }

        auto response = future.get();
        if (!response || !response->ok) {
            const std::string message = response ? response->message : "";
            RCLCPP_ERROR(this->get_logger(), "激活控制器失败: %s", message.c_str());
            return false;
        }

        std::string joined;
        for (size_t i = 0; i < controllers_.size(); ++i) {
            if (i > 0) joined += ", ";
            joined += controllers_[i];
        }
        RCLCPP_INFO(this->get_logger(), "控制器已激活: %s", joined.c_str());
        return true;
    }

private:
    bool unpause_gazebo() {
        const std::string command =
            "gz service -s /world/" + world_name_ +
            "/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean "
            "--timeout 3000 --req 'pause: false' 2>&1";

        FILE *pipe = popen(command.c_str(), "r");
        if (!pipe) {
            RCLCPP_ERROR(this->get_logger(), "无法执行 gz service");
            return false;
        }
        std::string output;
        char buffer[1024];
        while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
            output += buffer;
        }
        const int status = pclose(pipe);
        if (status == -1 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
            RCLCPP_ERROR(this->get_logger(), "解除 Gazebo 暂停失败: %s", output.c_str());
            return false;
        }
        RCLCPP_INFO(this->get_logger(), "Gazebo 仿真已解除暂停");
        return true;
    }

    std::vector<std::string> controllers_;
    std::string world_name_;
    std::string controller_manager_;
    double switch_timeout_sec_ = 10.0;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    bool success = false;
    {
        auto node = std::make_shared<StartupActivator>();
        try {
            success = node->activate_and_unpause();
        } catch (const std::exception &exc) {
            RCLCPP_ERROR(node->get_logger(), "启动激活失败: %s", exc.what());
            success = false;
        }
    }
    rclcpp::shutdown();
    return success ? 0 : 1;
}
