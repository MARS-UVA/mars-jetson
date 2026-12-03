#include "crater_detection/crater_detector.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/angles.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Geometry>

using namespace std::literals;

// ros2 topic echo /rtabmap/cloud_ground
// height = 1 probably
// is dense = true
// field names = { "x", "y", "z", "rgb" }

// ros2 topic echo /rtabmap/cloud_obstacles
// height = 1 probably
// is dense = true
// field names = { "x", "y", "z", "rgb" }

CraterDetector::CraterDetector()
    : Node { "crater_detector" }
    , m_sub_cloud_ground
    {
        create_subscription<sensor_msgs::msg::PointCloud2>("/rtabmap/local_grid_ground", 10, std::bind(&CraterDetector::cloud_ground_callback, this, std::placeholders::_1))
    }
    , m_sub_cloud_obstacles
    {
        create_subscription<sensor_msgs::msg::PointCloud2>("/rtabmap/local_grid_obstacle", 10, std::bind(&CraterDetector::cloud_obstacles_callback, this, std::placeholders::_1))
    }
    , m_pub_diagnostics
    {
        create_publisher<visualization_msgs::msg::MarkerArray>("/crater_detection/diagnostics", 10)
    }
    , m_ground_coeff_a { 0.f }
    , m_ground_coeff_b { 0.f }
    , m_ground_coeff_c { 0.f }
    , m_inlier_ratio { 0.f }
    , m_clusters { }
    , m_craters { }
    , m_diagnostic_ground { }
    , m_diagnostic_clusters { }
    , m_diagnostic_craters { }
{
    RCLCPP_INFO(get_logger(), "starting to do stuff...");

    // initialize ground plane diagnostic marker
    m_diagnostic_ground.header.frame_id = "map";
    m_diagnostic_ground.ns = "crater_diagnostic_ground_plane";
    m_diagnostic_ground.id = 0;
    m_diagnostic_ground.type = visualization_msgs::msg::Marker::CUBE;
    m_diagnostic_ground.action = visualization_msgs::msg::Marker::ADD;
    m_diagnostic_ground.pose.position.x =
    m_diagnostic_ground.pose.position.y =
    m_diagnostic_ground.pose.position.z = -0.01;
    m_diagnostic_ground.pose.orientation.w = 1.0;
    m_diagnostic_ground.scale.x =
    m_diagnostic_ground.scale.y = 10.0;
    m_diagnostic_ground.scale.z = 0.01;
    m_diagnostic_ground.color.r =
    m_diagnostic_ground.color.g =
    m_diagnostic_ground.color.b = 0.5f;
    m_diagnostic_ground.color.a = 0.2f;
}

void CraterDetector::cloud_ground_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    RCLCPP_INFO(get_logger(), "received GROUND point cloud: %d points (w %d, h %d)", msg->width * msg->height, msg->width, msg->height);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud { new pcl::PointCloud<pcl::PointXYZ> };
    pcl::fromROSMsg(*msg, *cloud);
    cloud = downsample(cloud);
    // note: downsampling (size <= 0.01f) does nothing if with rtabmap_args = (... '--Grid/CellSize 0.01 --cloud_output_voxelized true')

    pcl::ModelCoefficients::Ptr coefficients { new pcl::ModelCoefficients };
    pcl::PointIndices::Ptr inliers { new pcl::PointIndices };
    pcl::SACSegmentation<pcl::PointXYZ> seg;

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setAxis(Eigen::Vector3f(0.f, 0.f, 1.f));
    seg.setEpsAngle(pcl::deg2rad(25.f));
    seg.setDistanceThreshold(0.08); // in meters
    seg.setMaxIterations(1000);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    float ir { (float)inliers->indices.size() / cloud->size() };
    if (ir < 0.3f)
    {
        RCLCPP_INFO(get_logger(), "cloud ground rejected; inlier ratio too low (%.3f)", ir);
        return;
    }
    m_inlier_ratio = ir;

    // coefficients contains coefficients for the plane ax + by + cz + d = 0
    // where a, b, c, d correspond to coefficients->values[0], [1], [2], [3]
    // we use the plane in this format z = a'x + b'y + c'
    // where a', b', c' correspond to m_ground_coeff_a, _b, _c
    const float z_coeff { coefficients->values[2] };
    m_ground_coeff_a = coefficients->values[0] / -z_coeff;
    m_ground_coeff_b = coefficients->values[1] / -z_coeff;
    m_ground_coeff_c = coefficients->values[3] / -z_coeff;

    m_clusters.clear();
    m_craters.clear();

    clear_diagnostics();
    update_plane_diagnostic(coefficients);

    RCLCPP_INFO(get_logger(), "plane: z = %.5fx + %.5fy + %.5f", m_ground_coeff_a, m_ground_coeff_b, m_ground_coeff_c);
    RCLCPP_INFO(get_logger(), "inlier ratio: %.3f", m_inlier_ratio);

    // filter for points below ground level
    for (size_t i { 0 }; i < cloud->size(); i++)
    {
        const pcl::PointXYZ& point { cloud->at(i) };
        const auto& [ x, y, z, _ ] { point.data }; // floats

        if (z - ground_z_at(x, y) > depth_threshold)
        {
            cloud->erase(cloud->begin() + i);
            i--;
        }
        else
        {
            add_cluster_point_diagnostic(x, y, z);
        }
    }

    RCLCPP_INFO(get_logger(), "found %ld depressed points", cloud->size());

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree { new pcl::search::KdTree<pcl::PointXYZ> };
    std::vector<pcl::PointIndices> all_cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;

    tree->setInputCloud(cloud);
    extraction.setClusterTolerance(0.1); // in meters; how close neighboring points must be to be in same cluster
    extraction.setMinClusterSize(10);
    extraction.setSearchMethod(tree);
    extraction.setInputCloud(cloud);
    extraction.extract(all_cluster_indices);

    RCLCPP_INFO(get_logger(), "found %ld clusters", all_cluster_indices.size());

    // create cluster point clouds and store in m_clusters
    for (pcl::PointIndices& cluster_indices : all_cluster_indices)
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster { new pcl::PointCloud<pcl::PointXYZ> };
        for (const int index : cluster_indices.indices)
        {
            cluster->points.push_back(cloud->points[index]);
        }
        cluster->width = cluster->size();
        cluster->height = 1;
        m_clusters.emplace_back(cluster);
        // RCLCPP_INFO(get_logger(), "a cluster has %ld points", cluster->size());
    }

    // find craters in each cluster
    for (pcl::PointCloud<pcl::PointXYZ>::Ptr& cluster : m_clusters)
    {
        find_crater(cluster);
    }

    for (const Crater& crater : m_craters)
    {
        add_crater_diagnostic(crater);
        RCLCPP_INFO(get_logger(), "crater found at (%.3f, %.3f, %.3f) with radius %.3f", crater.x, crater.y, crater.z, crater.radius);
    }

    publish_diagnostics();
}

// this might be useless
void CraterDetector::cloud_obstacles_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    RCLCPP_INFO(get_logger(), "received OBSTACLES point cloud: %d points (w %d, h %d)", msg->width * msg->height, msg->width, msg->height);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud { new pcl::PointCloud<pcl::PointXYZ> };
    pcl::fromROSMsg(*msg, *cloud);
    cloud = downsample(cloud);
}

void CraterDetector::publish_diagnostics() const
{
    visualization_msgs::msg::MarkerArray msg { };
    msg.markers.push_back(m_diagnostic_ground);
    msg.markers.insert(msg.markers.end(), m_diagnostic_clusters.begin(), m_diagnostic_clusters.end());
    msg.markers.insert(msg.markers.end(), m_diagnostic_craters.begin(), m_diagnostic_craters.end());
    m_pub_diagnostics->publish(msg);
}

void CraterDetector::clear_diagnostics()
{
    m_diagnostic_clusters.clear();
    m_diagnostic_craters.clear();
}

void CraterDetector::update_plane_diagnostic(pcl::ModelCoefficients::Ptr ransac_plane_coefficients)
{
    float a { ransac_plane_coefficients->values[0] };
    float b { ransac_plane_coefficients->values[1] };
    float c { ransac_plane_coefficients->values[2] };

    m_diagnostic_ground.header.stamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    m_diagnostic_ground.action = visualization_msgs::msg::Marker::MODIFY;
    
    Eigen::Vector3f normal { a, b, c };

    // make normal vector point up
    if (normal.z() < 0.f)
    {
        normal *= -1.f;
    }

    // normalize normal vector
    float mag { normal.norm() };
    if (mag < 1e-6)
    {
        return;
    }
    normal /= mag;

    // set position
    m_diagnostic_ground.pose.position.z = ground_z_at(0.f, 0.f);

    Eigen::Quaternionf q { Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitZ(), normal) };
    q.normalize();

    // rotate plane
    m_diagnostic_ground.pose.orientation.x = q.x();
    m_diagnostic_ground.pose.orientation.y = q.y();
    m_diagnostic_ground.pose.orientation.z = q.z();
    m_diagnostic_ground.pose.orientation.w = q.w();
}

void CraterDetector::add_cluster_point_diagnostic(float x, float y, float z)
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());;
    marker.ns = "crater_diagnostic_cluster_point_"s + std::to_string(m_diagnostic_clusters.size());
    marker.id = m_diagnostic_clusters.size() + 1;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x =
    marker.scale.y =
    marker.scale.z = 0.02; // also in meters
    marker.pose.orientation.w = 1.0; // do not delete this
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    marker.color.r = 1.0f;
    marker.color.g = 0.8f;
    marker.color.b = 0.1f;
    marker.color.a = 0.8f;
    marker.lifetime = rclcpp::Duration::from_seconds(10.f);
    m_diagnostic_clusters.emplace_back(marker);
}

void CraterDetector::add_crater_diagnostic(const Crater& crater)
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());;
    marker.ns = "crater_diagnostic_crater_"s + std::to_string(m_diagnostic_craters.size());
    marker.id = m_diagnostic_craters.size() + m_diagnostic_clusters.size() + 1;
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = crater.radius * 2;
    marker.scale.y = crater.radius * 2;
    marker.scale.z = 0.02; // also in meters
    marker.pose.orientation.w = 1.0; // do not delete this
    marker.pose.position.x = crater.x;
    marker.pose.position.y = crater.y;
    marker.pose.position.z = crater.z;
    marker.color.r = 1.0f;
    marker.color.g = 0.3f;
    marker.color.b = 0.5f;
    marker.color.a = 0.6f;
    marker.lifetime = rclcpp::Duration::from_seconds(5.f);
    m_diagnostic_craters.emplace_back(marker);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr CraterDetector::downsample(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, float size)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled { new pcl::PointCloud<pcl::PointXYZ> };
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(size, size, size); // everything is in meters
    voxel.filter(*downsampled);
    RCLCPP_INFO(get_logger(), "original -> downsampled cloud sizes = %ld -> %ld", cloud->size(), downsampled->size());
    return downsampled;
}

void CraterDetector::find_crater(pcl::PointCloud<pcl::PointXYZ>::Ptr original_cluster)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cluster { new pcl::PointCloud<pcl::PointXYZ> };

    // copy points from original_cluster to cluster
    // while copying, flatten the points to the ground plane
    for (size_t i { 0 }; i < original_cluster->size(); i++)
    {
        pcl::PointXYZ& original { original_cluster->at(i) };
        cluster->emplace_back(original.x, original.y, ground_z_at(original.x, original.y));
    }

    pcl::ModelCoefficients::Ptr coefficients { new pcl::ModelCoefficients };
    pcl::PointIndices::Ptr inliers { new pcl::PointIndices };
    pcl::SACSegmentation<pcl::PointXYZ> seg;

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_CIRCLE3D);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.05); // in meters
    seg.setMaxIterations(1000);
    seg.setInputCloud(cluster);
    seg.setRadiusLimits(0.1, 0.8); // in meters

    seg.segment(*inliers, *coefficients);

    if (float ir { (float)inliers->indices.size() / cluster->size() }; ir < 0.3f)
    {
        RCLCPP_INFO(get_logger(), "cluster rejected; inlier ratio too low (%.3f)", ir);
        return;
    }

    Crater crater
    {
        coefficients->values[0], // x
        coefficients->values[1], // y
        coefficients->values[2], // z
        coefficients->values[3]  // radius
    };

    m_craters.emplace_back(crater);
}

float CraterDetector::ground_z_at(float x, float y) const
{
    return (m_ground_coeff_a * x) + (m_ground_coeff_b * y) + m_ground_coeff_c;
}
