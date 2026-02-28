#ifndef OBJECT_DETECTION_HPP
#define OBJECT_DETECTION_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/core/types.hpp>

class ObjectDetectionNode : public rclcpp::Node {
public:
    ObjectDetectionNode();

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    cv::Point2f findTargetInImage(const cv::Mat& image, const std::string& color_target);
    geometry_msgs::msg::PoseStamped pixelToWorld(int u, int v, float depth);

    // Subscriptions
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;

    // Camera parameters
    double fx_, fy_, cx_, cy_;
    bool camera_info_received_;

    // Target color (HSV range)
    int target_h_min_, target_h_max_, target_s_min_, target_s_max_, target_v_min_, target_v_max_;
};

#endif // OBJECT_DETECTION_HPP