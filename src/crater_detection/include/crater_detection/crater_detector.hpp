#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/ModelCoefficients.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/header.hpp>

// everything is in meters

struct Crater
{
    const float x { };
    const float y { };
    const float z { };
    const float radius { };
};

class CraterDetector final : public rclcpp::Node
{

public:

    CraterDetector();

    // in meters
    inline static const float depth_threshold { -0.05f };

    // reject clusters with points that are too far away (in meters)
    inline static const float max_horizontal_distance { 4.2f };

private:

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_sub_cloud_ground;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_sub_cloud_obstacles;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_pub_diagnostics;

    // keep a copy of message header from cloud ground
    std_msgs::msg::Header m_header;

    // ground plane coefficients (z = ax + by + c)
    float m_ground_coeff_a;
    float m_ground_coeff_b;
    float m_ground_coeff_c;

    // inlier ratio = inliers->indices.size() / downsampled->size(), should be 0..1
    float m_inlier_ratio;

    // vector of individual clusters
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> m_clusters;

    // vector of craters
    std::vector<Crater> m_craters;

    // diagnostic markers published to /crater_detection/diagnostics
    visualization_msgs::msg::Marker m_diagnostic_ground;
    std::vector<visualization_msgs::msg::Marker> m_diagnostic_clusters;
    std::vector<visualization_msgs::msg::Marker> m_diagnostic_craters;
    
    // subscriber callbacks
    void cloud_ground_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void cloud_obstacles_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    // publish to /crater_detection/diagnostics
    void publish_diagnostics() const;

    // clears m_diagnostic_clusters and m_diagnostic_craters
    void clear_diagnostics();

    // add/update visualization markers to diagnostic vectors
    // fun fact: visualization_msgs::msg::Marker::ADD == visualization_msgs::msg::Marker::MODIFY
    void update_plane_diagnostic(pcl::ModelCoefficients::Ptr ransac_plane_coefficients);
    void add_cluster_point_diagnostic(float x, float y, float z);
    void add_crater_diagnostic(const Crater& crater);

    // downsample (size in meters)
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsample(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, float size = 0.01f);

    // find crater given a cluster of points
    void find_crater(pcl::PointCloud<pcl::PointXYZ>::Ptr cluster);

    // get z coordinate of ground plane given an x,y coordinate
    float ground_z_at(float x, float y) const;

};
