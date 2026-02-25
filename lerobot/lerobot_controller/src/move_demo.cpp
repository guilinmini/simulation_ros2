#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <vector>
#include <string>

class MoveDemoNode : public rclcpp::Node {
public:
  MoveDemoNode(const std::vector<double>& positions)
    : Node("move_demo")
  {
    auto pub = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/arm_controller/joint_trajectory", 10);

    std::vector<std::string> joint_names = {"1", "2", "3", "4", "5"};
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = joint_names;

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = positions;
    point.time_from_start = rclcpp::Duration::from_seconds(2.0);
    traj.points.push_back(point);

    rclcpp::Rate rate(1);
    for (int i = 0; i < 5 && rclcpp::ok(); ++i) {
      pub->publish(traj);
      rate.sleep();
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  std::vector<std::string> joint_names = {"1", "2", "3", "4", "5"};
  size_t joint_num = joint_names.size();
  std::vector<double> positions(joint_num, 0.0);
  if (argc > 1) {
    for (size_t i = 0; i < joint_num && i + 1 < static_cast<size_t>(argc); ++i) {
      positions[i] = std::stod(argv[i + 1]);
    }
  } else {
    positions = {0.0, 0.0, 0.5, 1.0, 1.0};
  }

  auto node = std::make_shared<MoveDemoNode>(positions);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
