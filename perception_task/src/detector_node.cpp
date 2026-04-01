#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "perception_task/yolo_detector.hpp" // 引用你刚才保存的“菜谱”

class DetectorNode : public rclcpp::Node {
public:
    DetectorNode() : Node("detector_node") {
        // 1. 获取模型文件路径
        std::string pkg_share_path = ament_index_cpp::get_package_share_directory("perception_task");
        std::string model_path = pkg_share_path + "/assets/best.onnx";

        // 2. 初始化 YOLO 推理引擎
        try {
            detector_ = std::make_unique<YOLO11Detector>(model_path);
            RCLCPP_INFO(this->get_logger(), "YOLO 模型加载成功: %s", model_path.c_str());
        } catch (const std::exception & e) {
            RCLCPP_ERROR(this->get_logger(), "模型加载失败: %s", e.what());
        }

        // 3. 创建订阅者：订阅原始图像
        sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "camera/image_raw", 10, std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

        // 4. 创建发布者：发布识别后的结果图像
        pub_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_detected", 10);
        
        RCLCPP_INFO(this->get_logger(), "推理节点已启动，正在等待图像...");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        // A. 将 ROS 图像消息转换为 OpenCV 格式
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        } catch (cv_bridge::Exception & e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge 转换失败: %s", e.what());
            return;
        }

        // B. 调用 YOLO 进行检测
        auto detections = detector_->detect(cv_ptr->image);

        // C. 在图上画框
        drawDetections(cv_ptr->image, detections);

        // D. 将画好框的图片转换回 ROS 消息并发布
        auto out_msg = cv_ptr->toImageMsg();
        pub_->publish(*out_msg);
    }

    std::unique_ptr<YOLO11Detector> detector_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectorNode>());
    rclcpp::shutdown();
    return 0;
}