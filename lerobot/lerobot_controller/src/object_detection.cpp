#include "lerobot_controller/object_detection.hpp"

ObjectDetectionNode::ObjectDetectionNode()
    : Node("object_detection"),
      fx_(0.0), fy_(0.0), cx_(0.0), cy_(0.0),
      camera_info_received_(false)
{
    // Declare parameters for target color (default: red object)
    this->declare_parameter("target_color", "red");
    this->declare_parameter("h_min", 0);
    this->declare_parameter("h_max", 10);
    this->declare_parameter("s_min", 100);
    this->declare_parameter("s_max", 255);
    this->declare_parameter("v_min", 100);
    this->declare_parameter("v_max", 255);

    // Get parameters
    this->get_parameter("h_min", target_h_min_);
    this->get_parameter("h_max", target_h_max_);
    this->get_parameter("s_min", target_s_min_);
    this->get_parameter("s_max", target_s_max_);
    this->get_parameter("v_min", target_v_min_);
    this->get_parameter("v_max", target_v_max_);

    // Subscriptions
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/color/image_raw", 10,
        std::bind(&ObjectDetectionNode::imageCallback, this, std::placeholders::_1));

    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/color/camera_info", 10,
        std::bind(&ObjectDetectionNode::cameraInfoCallback, this, std::placeholders::_1));

    // Publishers
    target_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/target_pose", 10);
    debug_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/image", 10);

    RCLCPP_INFO(this->get_logger(), "Object Detection Node started");
}

void ObjectDetectionNode::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    if (!camera_info_received_) {
        fx_ = msg->k[0];
        fy_ = msg->k[4];
        cx_ = msg->k[2];
        cy_ = msg->k[5];
        camera_info_received_ = true;
        RCLCPP_INFO(this->get_logger(), "Camera info received: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                    fx_, fy_, cx_, cy_);
    }
}

void ObjectDetectionNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (!camera_info_received_) {
        return;
    }

    try {
        cv_bridge::CvImagePtr cv_image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat hsv_image, mask;

        // Convert to HSV
        cv::cvtColor(cv_image->image, hsv_image, cv::COLOR_BGR2HSV);

        // Define color range for detection (red by default)
        cv::Scalar lower_bound(target_h_min_, target_s_min_, target_v_min_);
        cv::Scalar upper_bound(target_h_max_, target_s_max_, target_v_max_);

        // Also check for red which wraps around HSV (170-180 and 0-10)
        cv::Scalar lower_bound2(170, target_s_min_, target_v_min_);
        cv::Scalar upper_bound2(180, target_s_max_, target_v_max_);

        // Create mask
        cv::inRange(hsv_image, lower_bound, upper_bound, mask);
        cv::Mat mask2;
        cv::inRange(hsv_image, lower_bound2, upper_bound2, mask2);
        mask = mask | mask2;

        // Apply morphological operations to reduce noise
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

        // Find contours
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (!contours.empty()) {
            // Find the largest contour
            double max_area = 0;
            int max_idx = 0;
            for (int i = 0; i < contours.size(); i++) {
                double area = cv::contourArea(contours[i]);
                if (area > max_area) {
                    max_area = area;
                    max_idx = i;
                }
            }

            // Get center of contour
            cv::Moments moments = cv::moments(contours[max_idx]);
            int cx = static_cast<int>(moments.m10 / moments.m00);
            int cy = static_cast<int>(moments.m01 / moments.m00);

            // Draw debug info
            cv::drawContours(cv_image->image, contours, max_idx, cv::Scalar(0, 255, 0), 2);
            cv::circle(cv_image->image, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);

            // Get depth (use default depth for now, in real system would subscribe to depth image)
            float depth = 0.5;  // Default depth in meters

            // Publish target pose
            auto target_pose = pixelToWorld(cx, cy, depth);
            target_pose_pub_->publish(target_pose);

            RCLCPP_INFO(this->get_logger(), "Target detected at (%d, %d), depth=%.3f, pose: [%.3f, %.3f, %.3f]",
                        cx, cy, depth, target_pose.pose.position.x, target_pose.pose.position.y, target_pose.pose.position.z);
        }

        // Publish debug image
        auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", cv_image->image).toImageMsg();
        debug_image_pub_->publish(*debug_msg);

    } catch (const cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "CV Bridge exception: %s", e.what());
    }
}

cv::Point2f ObjectDetectionNode::findTargetInImage(const cv::Mat& image, const std::string& color_target)
{
    // This is a simplified color-based detection
    // In a real system, you would use more sophisticated methods
    return cv::Point2f(-1, -1);
}

geometry_msgs::msg::PoseStamped ObjectDetectionNode::pixelToWorld(int u, int v, float depth)
{
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = this->now();
    pose.header.frame_id = "camera_rgb_optical_frame";

    // Convert pixel coordinates to camera frame
    // Camera frame: x right, y down, z forward
    double x = (u - cx_) * depth / fx_;
    double y = (v - cy_) * depth / fy_;
    double z = depth;

    // Convert from camera optical frame to world frame
    // Camera is mounted with 90 degree rotation
    pose.pose.position.x = z;
    pose.pose.position.y = -x;
    pose.pose.position.z = -y;

    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;

    return pose;
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObjectDetectionNode>());
    rclcpp::shutdown();
    return 0;
}