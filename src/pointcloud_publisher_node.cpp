#include <memory>
#include <string>
#include <vector>
#include <filesystem>
#include <algorithm>
#include <regex>
#include <thread>
#include <chrono>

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
    MultiPlyPublisher() : Node("pointcloud_publisher_node"), file_index_(0), shutdown_requested_(false)
    {
        // パラメータ宣言
        this->declare_parameter("ply_dir", "");
        this->declare_parameter("frame_id", "map");

        std::string ply_dir = this->get_parameter("ply_dir").as_string();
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

        // Start async publish thread (timestamp-based)
        publish_thread_ = std::thread(std::bind(&MultiPlyPublisher::publish_loop, this));

        RCLCPP_INFO(this->get_logger(), "Ready: %zu files found. Publishing based on file timestamps.", cloud_files_.size());
    }

    ~MultiPlyPublisher()
    {
        shutdown_requested_ = true;
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
    }

private:
    // Extract timestamp from filename format: cloud_<seconds>_<nanoseconds>.<ext>
    // Returns false if parsing fails; then caller should use current time
    bool extractTimestampFromFilename(const std::string & filename, rclcpp::Time & out_time)
    {
        // Extract basename without extension
        auto stem = fs::path(filename).stem().string();
        
        // Regex to match: cloud_<seconds>_<nanoseconds>
        std::regex pattern(R"(cloud_(\d+)_(\d+))");
        std::smatch match;
        
        if (std::regex_match(stem, match, pattern)) {
            try {
                uint32_t seconds = std::stoul(match[1].str());
                uint32_t nanoseconds = std::stoul(match[2].str());
                out_time = rclcpp::Time(seconds, nanoseconds);
                return true;
            } catch (const std::exception & e) {
                RCLCPP_WARN(this->get_logger(), "Failed to parse timestamp from %s: %s", filename.c_str(), e.what());
                return false;
            }
        }
        return false;
    }

    void publish_loop()
    {
        rclcpp::Time prev_timestamp;
        bool first_file = true;

        while (!shutdown_requested_) {
            if (file_index_ >= cloud_files_.size()) {
                file_index_ = 0;
                first_file = true;
            }

            // Extract current file's timestamp
            rclcpp::Time current_timestamp;
            if (!extractTimestampFromFilename(cloud_files_[file_index_], current_timestamp)) {
                current_timestamp = rclcpp::Time(0, 0);
            }

            // Wait based on timestamp difference (skip wait for first file)
            if (!first_file && current_timestamp.nanoseconds() > 0 && prev_timestamp.nanoseconds() > 0) {
                int64_t time_diff_ns = current_timestamp.nanoseconds() - prev_timestamp.nanoseconds();
                if (time_diff_ns > 0) {
                    auto sleep_duration = std::chrono::nanoseconds(time_diff_ns);
                    std::this_thread::sleep_for(sleep_duration);
                }
            }
            first_file = false;

            // Load and publish point cloud
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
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
                continue;
            }

            if (ret == -1) {
                RCLCPP_ERROR(this->get_logger(), "読み込み失敗: %s", cloud_files_[file_index_].c_str());
                file_index_++;
                continue;
            }

            // Prepare and publish message
            sensor_msgs::msg::PointCloud2 output_msg;
            pcl::toROSMsg(*cloud, output_msg);
            output_msg.header.frame_id = frame_id_;
            output_msg.header.stamp = current_timestamp;

            publisher_->publish(output_msg);
            RCLCPP_INFO(this->get_logger(), "Published [%zu/%zu]: %s (ts: %lu.%lu)",
                        file_index_ + 1, cloud_files_.size(), path.filename().c_str(),
                        current_timestamp.seconds(), current_timestamp.nanoseconds());

            prev_timestamp = current_timestamp;
            file_index_++;
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    std::thread publish_thread_;
    std::vector<std::string> cloud_files_;
    size_t file_index_;
    std::string frame_id_;
    bool shutdown_requested_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MultiPlyPublisher>());
    rclcpp::shutdown();
    return 0;
}
