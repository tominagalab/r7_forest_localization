#include <memory>
#include <string>
#include <vector>
#include <filesystem>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/ply_io.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace fs = std::filesystem;

class MultiPlyPublisher : public rclcpp::Node
{
public:
    MultiPlyPublisher() : Node("pointcloud_publisher_node"), file_index_(0)
    {
        // パラメータ宣言
        this->declare_parameter("ply_dir", "");
        this->declare_parameter("publish_rate", 1.0);
        this->declare_parameter("frame_id", "map");

        std::string ply_dir = this->get_parameter("ply_dir").as_string();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        frame_id_ = this->get_parameter("frame_id").as_string();

        if (ply_dir.empty()) {
            RCLCPP_ERROR(this->get_logger(), "引数 'ply_dir' が指定されていません。");
            return;
        }

        // ファイルの取得とソート (.ply, .pcd を両対応)
        for (const auto & entry : fs::directory_iterator(ply_dir)) {
            auto ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext == ".ply" || ext == ".pcd") {
                cloud_files_.push_back(entry.path().string());
            }
        }
        std::sort(cloud_files_.begin(), cloud_files_.end());

        if (cloud_files_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "点群ファイルが見つかりません (.ply/.pcd): %s", ply_dir.c_str());
            return;
        }

        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("output_cloud", 10);

        auto period = std::chrono::duration<double>(1.0 / publish_rate);
        timer_ = this->create_wall_timer(period, std::bind(&MultiPlyPublisher::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "Ready: %zu files found. Rate: %.1f Hz", cloud_files_.size(), publish_rate);
    }

private:
    void timer_callback()
    {
        if (file_index_ >= cloud_files_.size()) {
            file_index_ = 0;
        }

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

        // 拡張子に応じて PLY / PCD を読み込む
        auto path = fs::path(cloud_files_[file_index_]);
        auto ext = path.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        int ret = -1;
        if (ext == ".ply") {
            ret = pcl::io::loadPLYFile<pcl::PointXYZRGB>(cloud_files_[file_index_], *cloud);
        } else if (ext == ".pcd") {
            ret = pcl::io::loadPCDFile<pcl::PointXYZRGB>(cloud_files_[file_index_], *cloud);
        } else {
            RCLCPP_ERROR(this->get_logger(), "未対応の拡張子です: %s", cloud_files_[file_index_].c_str());
            file_index_++;
            return;
        }

        if (ret == -1) {
            RCLCPP_ERROR(this->get_logger(), "読み込み失敗: %s", cloud_files_[file_index_].c_str());
            file_index_++;
            return;
        }

        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*cloud, output_msg);
        output_msg.header.frame_id = frame_id_;
        output_msg.header.stamp = this->now();

        publisher_->publish(output_msg);
        RCLCPP_INFO(this->get_logger(), "Published [%zu/%zu]: %s",
                    file_index_ + 1, cloud_files_.size(), path.filename().c_str());

        file_index_++;
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<std::string> cloud_files_;
    size_t file_index_;
    std::string frame_id_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MultiPlyPublisher>());
    rclcpp::shutdown();
    return 0;
}
