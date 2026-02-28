#include "lerobot_controller/grasp_planner.hpp"

GraspPlannerNode::GraspPlannerNode()
    : Node("grasp_planner")
{
    // Declare parameters
    this->declare_parameter("arm_group_name", "arm");
    this->declare_parameter("gripper_group_name", "gripper");
    this->declare_parameter("planning_time", 10.0);
    this->declare_parameter("gripper_open_pos", 0.0);
    this->declare_parameter("gripper_close_pos", 0.5);
    this->declare_parameter("approach_distance", 0.1);
    this->declare_parameter("lift_height", 0.1);

    // Get parameters
    this->get_parameter("arm_group_name", arm_group_name_);
    this->get_parameter("gripper_group_name", gripper_group_name_);
    this->get_parameter("planning_time", planning_time_);
    this->get_parameter("gripper_open_pos", gripper_open_pos_);
    this->get_parameter("gripper_close_pos", gripper_close_pos_);
    this->get_parameter("approach_distance", approach_distance_);
    this->get_parameter("lift_height", lift_height_);

    // Initialize MoveIt MoveGroup interfaces
    arm_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        std::shared_ptr<rclcpp::Node>(this), arm_group_name_);
    gripper_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
        std::shared_ptr<rclcpp::Node>(this), gripper_group_name_);

    // Configure arm group
    arm_move_group_->setPlanningTime(planning_time_);
    arm_move_group_->setMaxVelocityScalingFactor(0.5);
    arm_move_group_->setMaxAccelerationScalingFactor(0.5);

    // Subscribe to target pose
    target_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/target_pose", 10,
        std::bind(&GraspPlannerNode::targetCallback, this, std::placeholders::_1));

    // Publishers
    arm_traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
    gripper_traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/gripper_controller/joint_trajectory", 10);

    RCLCPP_INFO(this->get_logger(), "Grasp Planner Node started");
    RCLCPP_INFO(this->get_logger(), "Arm group: %s, Gripper group: %s", arm_group_name_.c_str(), gripper_group_name_.c_str());
}

void GraspPlannerNode::targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    RCLCPP_INFO(this->get_logger(), "Received target at position [%.3f, %.3f, %.3f]",
                msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    executeGrasp(msg->pose);
}

void GraspPlannerNode::executeGrasp(const geometry_msgs::msg::Pose& target_pose)
{
    // Step 1: Add object to planning scene
    moveit_msgs::msg::CollisionObject object;
    object.id = "target_object";
    object.header.frame_id = "base";
    object.header.stamp = this->now();

    // Define object shape (box)
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.05, 0.05, 0.05};  // 5cm cube

    object.primitives.push_back(box);
    object.primitive_poses.push_back(target_pose);
    object.operation = object.ADD;

    planning_scene_interface_.applyCollisionObject(object);
    RCLCPP_INFO(this->get_logger(), "Added target object to planning scene");

    // Step 2: Open gripper before approaching
    openGripper();

    // Small delay to let gripper open
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // Step 3: Compute approach pose (above the target)
    geometry_msgs::msg::Pose approach_pose = target_pose;
    approach_pose.position.z += approach_distance_;

    // Step 4: Plan and execute approach
    arm_move_group_->setPoseTarget(approach_pose);
    moveit::planning_interface::MoveGroupInterface::Plan approach_plan;

    if (arm_move_group_->plan(approach_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Approach plan found, executing...");
        arm_move_group_->execute(approach_plan.trajectory_);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to plan approach");
        return;
    }

    // Step 5: Move down to grasp position
    arm_move_group_->setPoseTarget(target_pose);
    moveit::planning_interface::MoveGroupInterface::Plan grasp_plan;

    if (arm_move_group_->plan(grasp_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Grasp plan found, executing...");
        arm_move_group_->execute(grasp_plan.trajectory_);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to plan grasp");
        return;
    }

    // Step 6: Close gripper
    rclcpp::sleep_for(std::chrono::milliseconds(300));
    closeGripper();
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // Step 7: Lift the object
    geometry_msgs::msg::Pose lift_pose = target_pose;
    lift_pose.position.z += lift_height_;

    arm_move_group_->setPoseTarget(lift_pose);
    moveit::planning_interface::MoveGroupInterface::Plan lift_plan;

    if (arm_move_group_->plan(lift_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Lift plan found, executing...");
        arm_move_group_->execute(lift_plan.trajectory_);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to plan lift");
    }

    // Step 8: Move to home position
    arm_move_group_->setNamedTarget("home");
    moveit::planning_interface::MoveGroupInterface::Plan home_plan;

    if (arm_move_group_->plan(home_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(this->get_logger(), "Home plan found, executing...");
        arm_move_group_->execute(home_plan.trajectory_);
    } else {
        RCLCPP_WARN(this->get_logger(), "Failed to plan home position");
    }

    RCLCPP_INFO(this->get_logger(), "Grasp execution completed");
}

void GraspPlannerNode::openGripper()
{
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = {"6"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {gripper_open_pos_};
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    traj.points.push_back(point);

    gripper_traj_pub_->publish(traj);
    RCLCPP_INFO(this->get_logger(), "Gripper opened");
}

void GraspPlannerNode::closeGripper()
{
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = {"6"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {gripper_close_pos_};
    point.time_from_start = rclcpp::Duration::from_seconds(1.0);
    traj.points.push_back(point);

    gripper_traj_pub_->publish(traj);
    RCLCPP_INFO(this->get_logger(), "Gripper closed");
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    // Set use_sim_time parameter
    rclcpp::NodeOptions node_options;
    node_options.parameter_overrides({{"use_sim_time", true}});

    auto node = std::make_shared<GraspPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}