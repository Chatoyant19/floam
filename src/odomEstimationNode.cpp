#include <chrono>
#include <cmath>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

// local headers
#include "lidar.h"
#include "odomEstimationClass.h"

using namespace std::chrono_literals;

class OdomNode : public rclcpp::Node {
public:
  OdomNode() : Node("odom_node") {
    // Declare and get parameters
    this->declare_parameter("scan_period", 0.1);
    this->declare_parameter("vertical_angle", 2.0);
    this->declare_parameter("max_dis", 60.0);
    this->declare_parameter("min_dis", 2.0);
    this->declare_parameter("scan_line", 64);
    this->declare_parameter("map_resolution", 0.4);

    scan_period = this->get_parameter("scan_period").as_double();
    vertical_angle = this->get_parameter("vertical_angle").as_double();
    max_dis = this->get_parameter("max_dis").as_double();
    min_dis = this->get_parameter("min_dis").as_double();
    scan_line = this->get_parameter("scan_line").as_int();
    map_resolution = this->get_parameter("map_resolution").as_double();

    std::cout << "###debug...odom.scan_period: " << scan_period << std::endl;
    std::cout << "###debug...odom.vertical_angle: " << vertical_angle
              << std::endl;
    std::cout << "###debug...odom.max_dis: " << max_dis << std::endl;
    std::cout << "###debug...odom.min_dis: " << min_dis << std::endl;
    std::cout << "###debug...odom.scan_line: " << scan_line << std::endl;
    std::cout << "###debug...odom.map_resolution: " << map_resolution
              << std::endl;

    lidar_param.setScanPeriod(scan_period);
    lidar_param.setVerticalAngle(vertical_angle);
    lidar_param.setLines(scan_line);
    lidar_param.setMaxDistance(max_dis);
    lidar_param.setMinDistance(min_dis);

    odomEstimation.init(lidar_param, map_resolution);

    pubLaserOdometry =
        this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    subEdgeLaserCloud =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/laser_cloud_edge", 100,
            std::bind(&OdomNode::velodyneEdgeHandler, this,
                      std::placeholders::_1));

    subSurfLaserCloud =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/laser_cloud_surf", 100,
            std::bind(&OdomNode::velodyneSurfHandler, this,
                      std::placeholders::_1));

    odom_thread = std::thread(&OdomNode::odom_estimation, this);
  }

  ~OdomNode() {
    if (odom_thread.joinable()) {
      odom_thread.join();
    }
  }

private:
  void velodyneEdgeHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    pointCloudEdgeBuf.push(msg);
  }

  void velodyneSurfHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    pointCloudSurfBuf.push(msg);
  }

  void odom_estimation() {
    while (rclcpp::ok()) {
      if (!pointCloudEdgeBuf.empty() && !pointCloudSurfBuf.empty()) {
        std::lock_guard<std::mutex> lock(mutex_lock);

        if (pointCloudSurfBuf.front()->header.stamp.sec +
                pointCloudSurfBuf.front()->header.stamp.nanosec * 1e-9 <
            pointCloudEdgeBuf.front()->header.stamp.sec +
                pointCloudEdgeBuf.front()->header.stamp.nanosec * 1e-9 -
                0.5 * scan_period) {
          pointCloudSurfBuf.pop();
          RCLCPP_WARN_ONCE(this->get_logger(), "Surf timestamp too early");
          continue;
        }

        if (pointCloudEdgeBuf.front()->header.stamp.sec +
                pointCloudEdgeBuf.front()->header.stamp.nanosec * 1e-9 <
            pointCloudSurfBuf.front()->header.stamp.sec +
                pointCloudSurfBuf.front()->header.stamp.nanosec * 1e-9 -
                0.5 * scan_period) {
          pointCloudEdgeBuf.pop();
          RCLCPP_WARN_ONCE(this->get_logger(), "Edge timestamp too early");
          continue;
        }

        // Convert to PCL
        pcl::PointCloud<pcl::PointXYZI>::Ptr edge(
            new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr surf(
            new pcl::PointCloud<pcl::PointXYZI>());
        pcl::fromROSMsg(*pointCloudEdgeBuf.front(), *edge);
        pcl::fromROSMsg(*pointCloudSurfBuf.front(), *surf);
        rclcpp::Time stamp = pointCloudSurfBuf.front()->header.stamp;

        pointCloudEdgeBuf.pop();
        pointCloudSurfBuf.pop();

        if (!is_odom_inited) {
          odomEstimation.initMapWithPoints(edge, surf);
          is_odom_inited = true;
          RCLCPP_INFO(this->get_logger(), "Odometry initialized");
        } else {
          auto start = std::chrono::system_clock::now();
          odomEstimation.updatePointsToMap(edge, surf);
          auto end = std::chrono::system_clock::now();
          std::chrono::duration<float> elapsed = end - start;
          total_frame++;
          total_time += elapsed.count() * 1000;
          RCLCPP_INFO(this->get_logger(), "Avg odom time: %.2f ms",
                      total_time / total_frame);
        }

        Eigen::Quaterniond q(odomEstimation.odom.rotation());
        Eigen::Vector3d t = odomEstimation.odom.translation();

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = stamp;
        tf_msg.header.frame_id = "map";
        tf_msg.child_frame_id = "base_link";
        tf_msg.transform.translation.x = t.x();
        tf_msg.transform.translation.y = t.y();
        tf_msg.transform.translation.z = t.z();
        tf_msg.transform.rotation.x = q.x();
        tf_msg.transform.rotation.y = q.y();
        tf_msg.transform.rotation.z = q.z();
        tf_msg.transform.rotation.w = q.w();
        tf_broadcaster->sendTransform(tf_msg);

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = stamp;
        odom_msg.header.frame_id = "map";
        odom_msg.child_frame_id = "base_link";
        odom_msg.pose.pose.position.x = t.x();
        odom_msg.pose.pose.position.y = t.y();
        odom_msg.pose.pose.position.z = t.z();
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();
        std::cout << "###debug...pose: " << t.x() << " " << t.y() << " "
                  << t.z() << std::endl
                  << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                  << std::endl;
        pubLaserOdometry->publish(odom_msg);
      }

      std::this_thread::sleep_for(2ms);
    }
  }

  // Members
  std::mutex mutex_lock;
  std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> pointCloudEdgeBuf;
  std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> pointCloudSurfBuf;
  lidar::Lidar lidar_param;
  OdomEstimationClass odomEstimation;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubLaserOdometry;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      subEdgeLaserCloud;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      subSurfLaserCloud;
  std::thread odom_thread;

  bool is_odom_inited = false;
  double total_time = 0;
  int total_frame = 0;

  double scan_period, vertical_angle, max_dis, min_dis, map_resolution;
  int scan_line;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
