#include <memory>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// PCL 核心库
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>

class ClusterNode : public rclcpp::Node {
public:
    ClusterNode() : Node("cluster_node") {
        // 1. 订阅 Patchwork++ 输出的“非地面”点云
        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/patchworkpp/nonground", 10, std::bind(&ClusterNode::callback, this, std::placeholders::_1));

        // 2. 发布聚类结果（彩色点云，每个锥桶不同颜色）
        pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar/clusters", 10);
        
        RCLCPP_INFO(this->get_logger(), "=== 聚类节点启动！正在接收 Patchwork 的成果并识别锥桶... ===");
    }

private:
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        // A. 转换格式：ROS -> PCL
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        // B. 建立搜索树（加快速度）
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);

        // C. 【核心聚类算法】：这就是你刚才贴给我的那段
        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        
        // --- 参数调优（考核点） ---
        ec.setClusterTolerance(0.4);  // 搜索半径设为 0.4 米（比 0.02 更符合锥桶尺寸）
        ec.setMinClusterSize(10);     // 至少10个点才算锥桶
        ec.setMaxClusterSize(300);    // 太多点认为是墙壁或车，排除
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud);
        ec.extract(cluster_indices); // 执行！

        // D. 可视化渲染：给每个聚类随机染个色
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
        
        int cone_count = 0;
        
        for (const auto& indices : cluster_indices) {
            float min_z = 100.0, max_z = -100.0;
            for (auto idx : indices.indices) {
                float z = cloud->points[idx].z;
                if (z < min_z) min_z = z;
                if (z > max_z) max_z = z;
            }

            float height = max_z - min_z;
            if (height > 1.1 || height < 0.2) {
                continue; 
            }
            cone_count++;
            uint8_t r = rand() % 256;
            uint8_t g = rand() % 256;
            uint8_t b = rand() % 256;
            for (auto idx : indices.indices) {
                pcl::PointXYZRGB p;
                p.x = cloud->points[idx].x;
                p.y = cloud->points[idx].y;
                p.z = cloud->points[idx].z;
                p.r = r; p.g = g; p.b = b;
                colored_cloud->push_back(p);
            }
        }

        // E. 发布彩色结果
        sensor_msgs::msg::PointCloud2 output;
        pcl::toROSMsg(*colored_cloud, output);
        output.header = msg->header;
        pub_->publish(output);

        RCLCPP_INFO(this->get_logger(), "感知汇报：当前检测到 %ld 个锥桶目标！", cluster_indices.size());
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ClusterNode>());
    rclcpp::shutdown();
    return 0;
}
