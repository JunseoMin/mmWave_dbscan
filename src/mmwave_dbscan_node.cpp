#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// PCL Headers
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/extract_indices.h>

class MmWaveDBScan : public rclcpp::Node
{
public:
  MmWaveDBScan() : Node("mmwave_dbscan_node")
  {
    this->declare_parameter("cluster_tolerance", 0.5); // 0.5m
    this->declare_parameter("min_cluster_size", 3);
    this->declare_parameter("max_cluster_size", 80);

    auto qos = rclcpp::SensorDataQoS();
    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "mmwave/points", qos, 
      std::bind(&MmWaveDBScan::topic_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("mmwave/clusters", 10);

    RCLCPP_INFO(this->get_logger(), "MmWave DBSCAN Node has been started.");
  }

private:
  void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *pcl_cloud);

    if (pcl_cloud->points.empty()) return;

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(pcl_cloud);

    double tolerance = this->get_parameter("cluster_tolerance").as_double();
    int min_size = this->get_parameter("min_cluster_size").as_int();
    int max_size = this->get_parameter("max_cluster_size").as_int();

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(tolerance); 
    ec.setMinClusterSize(min_size);
    ec.setMaxClusterSize(max_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(pcl_cloud);
    ec.extract(cluster_indices);

    publish_markers(cluster_indices, pcl_cloud, msg->header);
  }

  void publish_markers(const std::vector<pcl::PointIndices>& cluster_indices,
                       pcl::PointCloud<pcl::PointXYZ>::Ptr cloud,
                       std_msgs::msg::Header header)
  {
    visualization_msgs::msg::MarkerArray marker_array;
    int id = 0;

    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_marker);

    for (const auto& indices : cluster_indices)
    {
      float min_x = std::numeric_limits<float>::max();
      float max_x = -std::numeric_limits<float>::max();
      float min_y = std::numeric_limits<float>::max();
      float max_y = -std::numeric_limits<float>::max();
      float min_z = std::numeric_limits<float>::max();
      float max_z = -std::numeric_limits<float>::max();

      for (const auto& point_idx : indices.indices)
      {
        const auto& point = cloud->points[point_idx];
        if (point.x < min_x) min_x = point.x;
        if (point.x > max_x) max_x = point.x;
        if (point.y < min_y) min_y = point.y;
        if (point.y > max_y) max_y = point.y;
        if (point.z < min_z) min_z = point.z;
        if (point.z > max_z) max_z = point.z;
      }

      visualization_msgs::msg::Marker marker;
      marker.header = header;
      marker.ns = "clusters";
      marker.id = ++id;
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.position.x = (min_x + max_x) / 2.0;
      marker.pose.position.y = (min_y + max_y) / 2.0;
      marker.pose.position.z = (min_z + max_z) / 2.0;

      marker.scale.x = (max_x - min_x) + 0.1; 
      marker.scale.y = (max_y - min_y) + 0.1;
      marker.scale.z = (max_z - min_z) + 0.1;
      if (marker.scale.z < 0.1) marker.scale.z = 0.1;

      marker.color.r = 0.0f;
      marker.color.g = 1.0f;
      marker.color.b = 0.0f;
      marker.color.a = 0.4f;
      marker.lifetime = rclcpp::Duration::from_seconds(0.2);

      marker_array.markers.push_back(marker);
    }

    pub_->publish(marker_array);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MmWaveDBScan>());
  rclcpp::shutdown();
  return 0;
}