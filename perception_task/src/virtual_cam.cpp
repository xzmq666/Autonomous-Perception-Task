#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include <opencv2/opencv.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>


using namespace std::chrono_literals;

class VirtualCamNode :public rclcpp::Node {
public:
    explicit VirtualCamNode(const rclcpp::NodeOptions & options)
    : Node("virtual_cam", options)
    {


        std::string pkg_share_path =
ament_index_cpp::get_package_share_directory("perception_task");
        std::string video_path = pkg_share_path + "/assets/video.mp4";
        
        RCLCPP_INFO(this->get_logger(), "尝试打开路径: %s", video_path.c_str());

        cap_.open(video_path);
        if(!cap_.isOpened()){
            RCLCPP_ERROR(this->get_logger(),"无法打开文件视频: %s", video_path.c_str());
            return;
        }

        image_pub_=this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw",10);

        timer_=this->create_wall_timer(33ms, std::bind(&VirtualCamNode::timer_callback,this));

        RCLCPP_INFO(this->get_logger(),"虚拟相机已启动，读取：%s", video_path.c_str());

    }

    private:
        void timer_callback(){
            cv::Mat frame;
        if (cap_.read(frame)) {
            auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
            msg->header.stamp = this->get_clock()->now();
            msg->header.frame_id = "camera_link";

            image_pub_->publish(*msg);
        } else {
            cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
        }
        }
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
        rclcpp::TimerBase::SharedPtr timer_;
        cv::VideoCapture cap_;
};

    int main(int argc, char ** argv) {
        rclcpp::init(argc, argv);
        auto node = std::make_shared<VirtualCamNode>(rclcpp::NodeOptions());
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    }


    


