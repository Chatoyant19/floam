#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "laserMappingClass.h"
#include "lidar.h"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using namespace std::chrono_literals;

#define pcd_save_en 1
pcl::PointCloud<pcl::PointXYZI>::Ptr
    pcl_wait_save(new pcl::PointCloud<pcl::PointXYZI>());

class LaserMappingNode : public rclcpp::Node {
public:
  LaserMappingNode() : Node("laser_mapping_node") {
    // Declare and get parameters
    this->declare_parameter("scan_line", 64);
    this->declare_parameter("vertical_angle", 2.0);
    this->declare_parameter("scan_period", 0.1);
    this->declare_parameter("max_dis", 60.0);
    this->declare_parameter("min_dis", 2.0);
    this->declare_parameter("map_resolution", 0.4);

    int scan_line = this->get_parameter("scan_line").as_int();
    double vertical_angle = this->get_parameter("vertical_angle").as_double();
    double scan_period = this->get_parameter("scan_period").as_double();
    double max_dis = this->get_parameter("max_dis").as_double();
    double min_dis = this->get_parameter("min_dis").as_double();
    double map_resolution = this->get_parameter("map_resolution").as_double();

    lidar_param.setScanPeriod(scan_period);
    lidar_param.setVerticalAngle(vertical_angle);
    lidar_param.setLines(scan_line);
    lidar_param.setMaxDistance(max_dis);
    lidar_param.setMinDistance(min_dis);

    laserMapping.init(map_resolution);

    // Subscribers
    subLaserCloud = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/velodyne_points_filtered", 100,
        std::bind(&LaserMappingNode::velodyneHandler, this,
                  std::placeholders::_1));

    subOdometry = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 100,
        std::bind(&LaserMappingNode::odomCallback, this,
                  std::placeholders::_1));

    // Publisher
    map_pub =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/map", 100);

    // Start processing thread
    processing_thread = std::thread(&LaserMappingNode::laser_mapping, this);
  }

private:
  LaserMappingClass laserMapping;
  lidar::Lidar lidar_param;
  std::mutex mutex_lock;
  std::queue<nav_msgs::msg::Odometry::SharedPtr> odometryBuf;
  std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> pointCloudBuf;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subLaserCloud;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdometry;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub;
  std::thread processing_thread;

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    odometryBuf.push(msg);
  }

  void velodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    pointCloudBuf.push(msg);
  }

  void laser_mapping() {
    while (rclcpp::ok()) {
      if (!odometryBuf.empty() && !pointCloudBuf.empty()) {
        std::lock_guard<std::mutex> lock(mutex_lock);

        double point_time = pointCloudBuf.front()->header.stamp.sec +
                            pointCloudBuf.front()->header.stamp.nanosec * 1e-9;
        double odom_time = odometryBuf.front()->header.stamp.sec +
                           odometryBuf.front()->header.stamp.nanosec * 1e-9;

        if (point_time < odom_time - 0.5 * lidar_param.scan_period) {
          RCLCPP_WARN(this->get_logger(), "Pointcloud too early, discarded.");
          pointCloudBuf.pop();
          continue;
        }

        if (odom_time < point_time - 0.5 * lidar_param.scan_period) {
          RCLCPP_INFO(this->get_logger(), "Odometry too early, discarded.");
          odometryBuf.pop();
          continue;
        }

        // Time aligned
        pcl::PointCloud<pcl::PointXYZI>::Ptr pointcloud_in(
            new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*pointCloudBuf.front(), *pointcloud_in);

        Eigen::Isometry3d current_pose = Eigen::Isometry3d::Identity();
        auto &pose = odometryBuf.front()->pose.pose;
        current_pose.rotate(
            Eigen::Quaterniond(pose.orientation.w, pose.orientation.x,
                               pose.orientation.y, pose.orientation.z));
        current_pose.pretranslate(
            Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z));

        pointCloudBuf.pop();
        odometryBuf.pop();

        laserMapping.updateCurrentPointsToMap(pointcloud_in, current_pose);

        pcl::PointCloud<pcl::PointXYZI>::Ptr pc_map = laserMapping.getMap();
        sensor_msgs::msg::PointCloud2 PointsMsg;
        pcl::toROSMsg(*pc_map, PointsMsg);
        PointsMsg.header.stamp = this->now();
        PointsMsg.header.frame_id = "map";
        map_pub->publish(PointsMsg);

        // save map pcd
        if (pcd_save_en) {
          int size = pointcloud_in->points.size();
          pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_pc(
              new pcl::PointCloud<pcl::PointXYZI>(size, 1));
          pcl::transformPointCloud(*pointcloud_in, *transformed_pc,
                                   current_pose.cast<float>());

          *pcl_wait_save += *transformed_pc;
        }
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LaserMappingNode>();
  rclcpp::spin(node);

  // save map to file
  if (pcl_wait_save->size() > 0) {
    std::string all_points_dir = std::string("/home/danwa/datasets/map.pcd");
    pcl::PCDWriter pcd_writer;
    std::cout << "current scan saved to /PCD/:" << all_points_dir << std::endl;
    pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    pcl_wait_save->clear();
  }

  rclcpp::shutdown();
  return 0;
}
