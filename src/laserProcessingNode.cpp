#include <chrono>
#include <cmath>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// local headers
#include "laserProcessingClass.h"
#include "lidar.h"

using namespace std::chrono_literals;

class LaserProcessingNode : public rclcpp::Node {
public:
  LaserProcessingNode() : Node("laser_processing_node") {
    // Declare and get parameters
    this->declare_parameter("scan_period", 0.1);
    this->declare_parameter("vertical_angle", 2.0);
    this->declare_parameter("max_dis", 60.0);
    this->declare_parameter("min_dis", 2.0);
    this->declare_parameter("scan_line", 64);

    scan_period = this->get_parameter("scan_period").as_double();
    vertical_angle = this->get_parameter("vertical_angle").as_double();
    max_dis = this->get_parameter("max_dis").as_double();
    min_dis = this->get_parameter("min_dis").as_double();
    scan_line = this->get_parameter("scan_line").as_int();

    std::cout << "###debug...laserProcessing.scan_period: " << scan_period
              << std::endl;
    std::cout << "###debug...laserProcessing.vertical_angle: " << vertical_angle
              << std::endl;
    std::cout << "###debug...laserProcessing.max_dis: " << max_dis << std::endl;
    std::cout << "###debug...laserProcessing.min_dis: " << min_dis << std::endl;
    std::cout << "###debug...laserProcessing.scan_line: " << scan_line
              << std::endl;

    lidar_param.setScanPeriod(scan_period);
    lidar_param.setVerticalAngle(vertical_angle);
    lidar_param.setLines(scan_line);
    lidar_param.setMaxDistance(max_dis);
    lidar_param.setMinDistance(min_dis);

    laserProcessing.init(lidar_param);

    subLaserCloud = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/velodyne_points", 100,
        std::bind(&LaserProcessingNode::velodyneHandler, this,
                  std::placeholders::_1));

    pubLaserCloudFiltered =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/velodyne_points_filtered", 100);
    pubEdgePoints = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/laser_cloud_edge", 100);
    pubSurfPoints = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/laser_cloud_surf", 100);

    processing_thread =
        std::thread(&LaserProcessingNode::laser_processing, this);
  }

  ~LaserProcessingNode() {
    if (processing_thread.joinable()) {
      processing_thread.join();
    }
  }

private:
  void velodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    pointCloudBuf.push(msg);
  }

  void laser_processing() {
    while (rclcpp::ok()) {
      if (!pointCloudBuf.empty()) {
        std::lock_guard<std::mutex> lock(mutex_lock);
        auto msg = pointCloudBuf.front();
        pointCloudBuf.pop();

        pcl::PointCloud<pcl::PointXYZI>::Ptr pointcloud_in(
            new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*msg, *pointcloud_in);
        rclcpp::Time stamp = msg->header.stamp;

        pcl::PointCloud<pcl::PointXYZI>::Ptr pointcloud_edge(
            new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr pointcloud_surf(
            new pcl::PointCloud<pcl::PointXYZI>());

        auto start = std::chrono::system_clock::now();
        laserProcessing.featureExtraction(pointcloud_in, pointcloud_edge,
                                          pointcloud_surf);
        auto end = std::chrono::system_clock::now();
        std::chrono::duration<float> elapsed = end - start;
        total_frame++;
        total_time += elapsed.count() * 1000;
        RCLCPP_INFO(this->get_logger(), "Avg laser processing time: %.2f ms",
                    total_time / total_frame);

        // Publish filtered cloud
        pcl::PointCloud<pcl::PointXYZI>::Ptr pointcloud_filtered(
            new pcl::PointCloud<pcl::PointXYZI>());
        *pointcloud_filtered += *pointcloud_edge;
        *pointcloud_filtered += *pointcloud_surf;

        sensor_msgs::msg::PointCloud2 filtered_msg;
        pcl::toROSMsg(*pointcloud_filtered, filtered_msg);
        filtered_msg.header.stamp = stamp;
        filtered_msg.header.frame_id = "base_link";
        pubLaserCloudFiltered->publish(filtered_msg);

        // Publish edge points
        sensor_msgs::msg::PointCloud2 edge_msg;
        pcl::toROSMsg(*pointcloud_edge, edge_msg);
        edge_msg.header.stamp = stamp;
        edge_msg.header.frame_id = "base_link";
        pubEdgePoints->publish(edge_msg);

        // Publish surf points
        sensor_msgs::msg::PointCloud2 surf_msg;
        pcl::toROSMsg(*pointcloud_surf, surf_msg);
        surf_msg.header.stamp = stamp;
        surf_msg.header.frame_id = "base_link";
        pubSurfPoints->publish(surf_msg);

        std::cout << "###debug...raw point cloud size: "
                  << pointcloud_in->points.size() << std::endl
                  << "filter point cloud size: "
                  << pointcloud_filtered->points.size() << std::endl
                  << "edge point cloud size: " << pointcloud_edge->points.size()
                  << std::endl
                  << "surf point cloud size: " << pointcloud_surf->points.size()
                  << std::endl;
      }

      std::this_thread::sleep_for(2ms);
    }
  }

  // Members
  std::mutex mutex_lock;
  std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> pointCloudBuf;
  lidar::Lidar lidar_param;
  LaserProcessingClass laserProcessing;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subLaserCloud;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pubLaserCloudFiltered;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubEdgePoints;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubSurfPoints;

  std::thread processing_thread;

  double scan_period, vertical_angle, max_dis, min_dis;
  int scan_line;
  double total_time = 0;
  int total_frame = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LaserProcessingNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
