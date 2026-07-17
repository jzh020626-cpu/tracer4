#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <sstream>
#include <iomanip>

#include "rclcpp/rclcpp.hpp"
#include "base_interfaces_demo/msg/motor_command.hpp"
#include "base_interfaces_demo/msg/motor_status.hpp"

using namespace std::chrono_literals;

class MotorCommandPublisher : public rclcpp::Node
{
public:
  MotorCommandPublisher()
  : Node("motor_command_publisher1")
  {
    // 创建命令发布者
    command_publisher_ = this->create_publisher<base_interfaces_demo::msg::MotorCommand>(
      "huatai4_pos_spe_pd", 10);
    
    // 创建状态订阅者
    // status_subscription_ = this->create_subscription<base_interfaces_demo::msg::MotorStatus>(
    //   "huatai4_pos_spe_p", 10, 
    //   [this](const base_interfaces_demo::msg::MotorStatus::SharedPtr msg) {
    //     this->handlePositionUpdate(msg);
    //   });
    
    RCLCPP_INFO(this->get_logger(), "电机控制命令发布器已启动");
    RCLCPP_INFO(this->get_logger(), "可用命令类型: position(位置模式), speed(速度模式), stop(停止), exit(退出)");
    
    // 启动用户输入线程
    input_thread_ = std::thread(&MotorCommandPublisher::read_user_input, this);
  }

  ~MotorCommandPublisher() {
    if (input_thread_.joinable()) {
      input_thread_.join();
    }
  }

private:
  void read_user_input()
  {
    while (rclcpp::ok()) {
      std::cout << "\n请输入命令类型(position/speed/stop/exit): ";
      std::string command_type;
      std::getline(std::cin, command_type);
      
      auto message = base_interfaces_demo::msg::MotorCommand();
      message.command_type = command_type;
      
      if (command_type == "position") {
        std::cout << "请输入 X(mm) Y(mm) Z(mm) 时间(s) [是否相对运动(0/1)]: ";
        std::string input;
        std::getline(std::cin, input);
        
        std::istringstream iss(input);
        if (!(iss >> message.x >> message.y >> message.z >> message.time)) {
          std::cerr << "输入格式错误！" << std::endl;
          continue;
        }
        
        // 检查相对运动标志
        int relative_flag = 0;
        if (iss >> relative_flag) {
          message.is_relative = (relative_flag != 0);
        }
        
      } else if (command_type == "speed") {
        std::cout << "请输入 X速度(mm/s) Y速度(mm/s) Z速度(mm/s): ";
        std::string input;
        std::getline(std::cin, input);
        
        std::istringstream iss(input);
        if (!(iss >> message.vx >> message.vy >> message.vz)) {
          std::cerr << "输入格式错误！" << std::endl;
          continue;
        }
      } else if (command_type == "stop" || command_type == "exit") {
        // 停止和退出命令不需要额外参数
      } else {
        std::cerr << "未知命令类型！" << std::endl;
        continue;
      }
      
      command_publisher_->publish(message);
      RCLCPP_INFO(this->get_logger(), "已发布命令: 类型=%s", command_type.c_str());
      
      if (command_type == "exit") {
        rclcpp::shutdown();
        break;
      }
    }
  }

  void handlePositionUpdate(const base_interfaces_demo::msg::MotorStatus::SharedPtr msg) {
    std::cout << "\r";  // 清除当前行
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "当前位置: X=" << msg->x << "mm, Y=" << msg->y 
              << "mm, Z=" << msg->z << "mm";
    std::cout << " | 状态: " << (msg->reached_target ? "已到达" : "运动中");
    std::cout << " | 当前速度: vx=" << msg->vx << "mm/s, vy=" << msg->vy
              << "mm/s, vz=" << msg->vz << "mm/s";
    std::cout << std::flush;

  }

  rclcpp::Publisher<base_interfaces_demo::msg::MotorCommand>::SharedPtr command_publisher_;
  rclcpp::Subscription<base_interfaces_demo::msg::MotorStatus>::SharedPtr status_subscription_;
  std::thread input_thread_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorCommandPublisher>());
  rclcpp::shutdown();
  return 0;
}
