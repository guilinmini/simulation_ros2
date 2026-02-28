#ifndef GRASP_PLANNER_HPP
#define GRASP_PLANNER_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <memory>
#include <vector>
#include <string>

class GraspPlannerNode : public rclcpp::Node {
public:
    GraspPlannerNode();

private:
    void targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void executeGrasp(const geometry_msgs::msg::Pose& target_pose);
    void openGripper();
    void closeGripper();

    // MoveIt interfaces
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_move_group_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_move_group_;
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;

    // Subscriptions
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;

    // Publishers
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_traj_pub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_traj_pub_;

    // Parameters
    std::string arm_group_name_;
    std::string gripper_group_name_;
    double planning_time_;
    double gripper_open_pos_;
    double gripper_close_pos_;
    double approach_distance_;
    double lift_height_;

    // Current joint states
    std::vector<double> current_joint_positions_;
};

#endif // GRASP_PLANNER_HPP