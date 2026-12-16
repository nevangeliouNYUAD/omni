#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/float64.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>
#include "std_msgs/msg/bool.hpp"
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <cmath>
#include "nav_msgs/msg/odometry.hpp"
#include <vector>
#include <utility> 
#include <fstream>
#include <filesystem>
#include <sstream>
#include <deque>
#include <algorithm>
#include <set>
#include <unordered_set>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mutex>


// Include tf libraries
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp> 

// Include pcl libraries
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/common.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>


// Redefine epsilon and infinity as necessary. Be mindful of precision errors.
const long double eps = 1e-9, inf = 1e9; 

// Basic point/vector struct.
struct Point { 

    long double x, y;
    explicit Point(long double x = 0, long double y = 0) : x(x), y(y) {}

    // Addition, substraction, multiply by constant, dot product, cross product.

    friend Point operator + (const Point& p, const Point& q) {
        return Point(p.x + q.x, p.y + q.y); 
    }

    friend Point operator - (const Point& p, const Point& q) { 
        return Point(p.x - q.x, p.y - q.y); 
    }

    friend Point operator * (const Point& p, const long double& k) { 
        return Point(p.x * k, p.y * k); 
    } 

    friend long double dot(const Point& p, const Point& q) {
        return p.x * q.x + p.y * q.y;
    }

    friend long double cross(const Point& p, const Point& q) { 
        return p.x * q.y - p.y * q.x; 
    }
};

// Basic half-plane struct.
struct Halfplane { 

    // 'p' is a passing point of the line and 'pq' is the direction vector of the line.
    Point p, pq; 
    long double angle;

    Halfplane() {}
    Halfplane(const Point& a, const Point& b) : p(a), pq(b - a) {
        angle = atan2l(pq.y, pq.x);    
    }

    // Check if point 'r' is outside this half-plane. 
    // Every half-plane allows the region to the LEFT of its line.
    bool out(const Point& r) { 
        return cross(pq, r - p) < -eps; 
    }

    // Comparator for sorting. 
    bool operator < (const Halfplane& e) const { 
        return angle < e.angle;
    } 

    // Intersection point of the lines of two half-planes. It is assumed they're never parallel.
    friend Point inter(const Halfplane& s, const Halfplane& t) {
        long double alpha = cross((t.p - s.p), t.pq) / cross(s.pq, t.pq);
        return s.p + (s.pq * alpha);
    }
};

// Define a struct for the waypoint and its yaw
struct Waypoint {
    double x;
    double y;
    double yaw;

    bool operator==(const Waypoint &other) const {
        return std::fabs(x - other.x) < 0.1 &&
               std::fabs(y - other.y) < 0.1 &&
               std::fabs(yaw - other.yaw) < 0.1;
    }
};

// Define a hash function for Waypoint
namespace std {
    template<>
    struct hash<Waypoint> {
        size_t operator()(const Waypoint &wp) const {
            return std::hash<double>()(wp.x) ^
                   std::hash<double>()(wp.y) ^
                   std::hash<double>()(wp.yaw);
        }
    };
}

class GoalPointsGenerator : public rclcpp::Node
{
public: 
    GoalPointsGenerator() : Node("goal_points_generator"), x_c(0), y_c(0), yaw_c(0),
                            number_of_safest_headings(0),
                            tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
                            tf_listener_(*tf_buffer_),
                            goal_reached_(false),
                            rotating(false),
                            last_goal_reached_time(this->now())
    {
        // Create a subscriber for the PointCloud2 from the VLP-16 lidar
        velodyne_points_subscriber = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/velodyne_points", 10,
            std::bind(&GoalPointsGenerator::VelodyneCallback, this, std::placeholders::_1));
        
        octomap_obstacles_subscriber = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/octomap_obstacles", 10,
            std::bind(&GoalPointsGenerator::PointCloud2Callback, this, std::placeholders::_1));

        odom_subscriber = this->create_subscription<nav_msgs::msg::Odometry>(
            "/icp_odom", 10,
            std::bind(&GoalPointsGenerator::odomCallback, this, std::placeholders::_1));
        
        goal_publisher = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10);

        explore_command_subscriber = this->create_subscription<std_msgs::msg::Bool>(
            "/do_explore_command", 10,
            std::bind(&GoalPointsGenerator::do_explore, this, std::placeholders::_1));

        cropped_cloud_publisher = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/cropped_cloud", 10);

        // Initialize the waypoints set
        visited_waypoints_ = std::make_shared<std::unordered_set<Waypoint>>();
        x_global_frame = 0.0; y_global_frame = 0.0; yaw_global_frame = 0.0;

        no_pcl = true;
        no_obstacles = true;
        combined_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        obstacles_cropped_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    }

private:

    // Helper function to check if an angle is close to any angle in the vector
    bool isAngleClose(double angle, const std::vector<double>& angles, double tolerance) 
    {
        for (double a : angles) {
            if (std::abs(a - angle) <= tolerance) {
                return true;
            }
        }
        return false;
    }

    void PointCloud2Callback(const sensor_msgs::msg::PointCloud2::SharedPtr obstacles_cloud) 
    {

	    no_pcl = false;
	    // Transform the point cloud to the map frame  
        sensor_msgs::msg::PointCloud2 transformed_obstacles_cloud;
        try {
            geometry_msgs::msg::TransformStamped transform_stamped = tf_buffer_->lookupTransform(
                "odom", obstacles_cloud->header.frame_id, tf2::TimePointZero);
            tf2::doTransform(*obstacles_cloud, transformed_obstacles_cloud, transform_stamped);
        } catch (tf2::TransformException &ex) {
            RCLCPP_ERROR(this->get_logger(), "Transform error: %s", ex.what());
            return;
        } 

        // Convert the PointCloud2 message to a PCL point cloud
	    pcl::PCLPointCloud2 pcl_pc2;
        pcl_conversions::toPCL(transformed_obstacles_cloud, pcl_pc2);
        pcl::PointCloud<pcl::PointXYZ>::Ptr obstacles_pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromPCLPointCloud2(pcl_pc2,*obstacles_pcl_cloud);

        obstacles_cropped_cloud->clear();
        obstacles_cropped_cloud = obstacles_pcl_cloud;

        // Crop the point cloud to a box with x and y are endless, z is from 0.3 to 1 meters
        pcl::CropBox<pcl::PointXYZ> crop_box_filter;
        crop_box_filter.setInputCloud(obstacles_pcl_cloud); 
        crop_box_filter.setMin(Eigen::Vector4f(-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -0.1, 0.0));
        crop_box_filter.setMax(Eigen::Vector4f(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), 0.8, 0.0));
        //pcl::PointCloud<pcl::PointXYZ>::Ptr obstacles_cropped_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        crop_box_filter.filter(*obstacles_cropped_cloud);
    }

    void VelodyneCallback(const sensor_msgs::msg::PointCloud2::SharedPtr velodyne_cloud) 
    {

        // Convert the PointCloud2 message to a PCL point cloud
        //pcl::PointCloud<pcl::PointXYZ>::Ptr velodyne_pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PCLPointCloud2 pcl_pc2;
        pcl_conversions::toPCL(*velodyne_cloud,pcl_pc2);
        pcl::PointCloud<pcl::PointXYZ>::Ptr velodyne_pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromPCLPointCloud2(pcl_pc2,*velodyne_pcl_cloud);


        // Crop the point cloud to a box with x and y are endless, z is from 0.3 to 1 meters
        pcl::CropBox<pcl::PointXYZ> crop_box_filter;
        crop_box_filter.setInputCloud(velodyne_pcl_cloud);
        crop_box_filter.setMin(Eigen::Vector4f(-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -0.1, 0.0));
        crop_box_filter.setMax(Eigen::Vector4f(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), 0.8, 0.0));
        pcl::PointCloud<pcl::PointXYZ>::Ptr velodyne_cropped_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        crop_box_filter.filter(*velodyne_cropped_cloud);

        //Combine the 2 pcl: the velodyne_cropped_cloud + obstacles_cropped_cloud
        combined_cloud->clear();
        *combined_cloud = /* *velodyne_cropped_cloud + */  *obstacles_cropped_cloud;

        // Convert the cropped PCL point cloud back to a ROS message and publish it
        sensor_msgs::msg::PointCloud2 cropped_cloud_msg;
        pcl::toROSMsg(*combined_cloud, cropped_cloud_msg);
        cropped_cloud_msg.header = velodyne_cloud->header; 
        cropped_cloud_msg.header.frame_id = "odom";
        cropped_cloud_publisher->publish(cropped_cloud_msg);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {

        geometry_msgs::msg::PoseStamped pose_in1, pose_out1;
        pose_in1.pose = msg->pose.pose;
        pose_in1.header = msg->header;
        //Transform from "odom" frame to velodyne frame
        try {
            tf_buffer_->transform(pose_in1, pose_out1, "map", tf2::durationFromSec(2.0));
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "1");
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "Could not transform %s to map: %s", msg->header.frame_id.c_str(), ex.what());
            return;
        }

        //Extract the positions
        x_global_frame = pose_out1.pose.position.x;
        y_global_frame = pose_out1.pose.position.y;

        // Extract Yaw angle
        double quat_x1 = pose_out1.pose.orientation.x;
        double quat_y1 = pose_out1.pose.orientation.y;
        double quat_z1 = pose_out1.pose.orientation.z;
        double quat_w1 = pose_out1.pose.orientation.w;

        double siny_cosp1 = 2.0 * (quat_w1 * quat_z1 + quat_x1 * quat_y1);
        double cosy_cosp1 = 1.0 - 2.0 * (quat_y1 * quat_y1 + quat_z1 * quat_z1);
        yaw_global_frame = atan2(siny_cosp1, cosy_cosp1);

        // Save the odometry data as a waypoint
        Waypoint current_waypoint = {x_global_frame, y_global_frame, yaw_global_frame};
        visited_waypoints_->insert(current_waypoint);

        geometry_msgs::msg::PoseStamped pose_in, pose_out;
        pose_in.pose = msg->pose.pose;
        pose_in.header = msg->header;
        //Transform from "odom" frame to velodyne frame
        try {
            tf_buffer_->transform(pose_in, pose_out, "LiDar_Link", tf2::durationFromSec(2.0));
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "Could not transform %s to map: %s", msg->header.frame_id.c_str(), ex.what());
            return;
        }

        //Extract the positions
        x_c = pose_out.pose.position.x;
        y_c = pose_out.pose.position.y;

        // Extract Yaw angle
        double quat_x = pose_out.pose.orientation.x;
        double quat_y = pose_out.pose.orientation.y;
        double quat_z = pose_out.pose.orientation.z;
        double quat_w = pose_out.pose.orientation.w;

        double siny_cosp = 2.0 * (quat_w * quat_z + quat_x * quat_y);
        double cosy_cosp = 1.0 - 2.0 * (quat_y * quat_y + quat_z * quat_z);
        yaw_c = atan2(siny_cosp, cosy_cosp);
    }

    // Helper function to sort headings based on ranges
    std::vector<std::pair<double, double>> sortHeadingsByRange(
        const std::vector<double>& headings,
        const std::vector<double>& ranges) {
        std::vector<std::pair<double, double>> paired;
        for (size_t i = 0; i < headings.size(); ++i) {
            paired.emplace_back(ranges[i], headings[i]);
        }
        std::sort(paired.rbegin(), paired.rend());  // Sort in descending order based on range
        return paired;
    } 

    
    void find_available_headings()
    {
        // Find the free-of-obstacles headings
    
        std::set<double> obstacle_angles; // Set to store unique obstacle angles

        // Open a file in write mode
        std::ofstream angle_file("angles.txt");
        if (!angle_file.is_open()) {
             std::cerr << "Failed to open angles.txt for writing" << std::endl;
             return;
        }
        
	
	    no_obstacles = true;
        for (const auto& point : combined_cloud->points) {
            double distance = std::sqrt(std::pow(point.x - x_c, 2) + std::pow(point.y - y_c, 2));
            //Consider pointclouds within 1.5 meters from the robot as obstacles
            if (distance < 1.5) {
                double angle = std::atan2(point.y - y_c, point.x - x_c) - yaw_c;
                no_obstacles = false;

                if (angle > M_PI) {
                    angle -= 2 * M_PI;
                } else if (angle < - M_PI) {
                    angle += 2 * M_PI;
                }

                obstacle_angles.insert(angle); // Store the angle in the set
                // Write angle to the file
                angle_file << angle << std::endl;
            }
        }

        all_available_headings.clear();
        all_ranges.clear();

        const double degree_tolerance = 5.0 * M_PI / 180;  // 5 degrees in radians
        //Correct 21.4 but I am just testing with 20
	    double min_angle = 20 * M_PI / 180;
       
        for (auto it = obstacle_angles.begin(); it != obstacle_angles.end(); ++it) {
            
            auto next_it = std::next(it);
            if (next_it == obstacle_angles.end()) {
                next_it = obstacle_angles.begin(); 
            }
            
            double angle1 = *it;
            double angle2 = *next_it;

            //Special Case: when only 1 pcl found, angle2 = angle1, so diff = 0!
            if (it == next_it) {
                //add arbitrary angle 
                angle2 = angle1 + 0.1;
            }

            //double diff = atan2(sin(angle1 - angle2), cos(angle1 - angle2));
            //double diff = std::abs(angle2 - angle1);
            double diff = angle2 - angle1;
            if (diff < 0) {
                diff += 2 * M_PI;
            }

            if (abs(diff) >= min_angle) {
                double middle_angle = (angle1 + angle2)/2;

                if (angle1 > angle2) {
                    middle_angle = middle_angle + M_PI;
                }

                if (middle_angle > M_PI) {
                    middle_angle -= 2 * M_PI;
                } else if (middle_angle < - M_PI) {
                    middle_angle += 2 * M_PI;
                }

                if (!isAngleClose(middle_angle, all_available_headings, degree_tolerance)) {
                    all_available_headings.push_back(middle_angle);
                    all_ranges.push_back(abs(diff));
                }

                // Add additional headings if range is greater than 54 degrees
                if (abs(diff) > min_angle*2 ) {
                    double first_heading = (angle1 + middle_angle) / 2.0;
                    double second_heading = (angle2 + middle_angle) / 2.0;

                    if (angle1 > middle_angle) {
                        first_heading = first_heading + M_PI;
                    } 

                    if (middle_angle > angle2) {
                        second_heading = second_heading + M_PI;
                    } 

                    if (first_heading > M_PI) {
                        first_heading -= 2 * M_PI;
                    }
                    if (first_heading < -M_PI) {
                        first_heading += 2 * M_PI;
                    }

                    if (second_heading > M_PI) {
                        second_heading -= 2 * M_PI;
                    }
                    if (second_heading < -M_PI) {
                        second_heading += 2 * M_PI;
                    }

                    if (!isAngleClose(first_heading, all_available_headings, degree_tolerance)) {
                        all_available_headings.push_back(first_heading);
                        all_ranges.push_back(diff/2);
                    }
                    if (!isAngleClose(second_heading, all_available_headings, degree_tolerance)) {
                        all_available_headings.push_back(second_heading);
                        all_ranges.push_back(diff/2);
                    }
                    
                    // Add additional headings if the new range is greater than 54 degrees
                    if (abs(diff/2) > min_angle*2) {
                        // Third angle is between angle1 and first_heading
                        double third_heading = (angle1 + first_heading) / 2;
                        // Fourth angle is between first_heading and middle angle
                        double fourth_heading = (first_heading + middle_angle) / 2;
                        // Fifth Angle is between middle angle and second_heading
                        double fifth_heading = (middle_angle + second_heading) / 2;
                        // Sixth Angle is between second_heading and angle2
                        double sixth_heading = (second_heading + angle2) / 2;

                        if (angle1 > first_heading) {
                            third_heading += M_PI;
                        }
                        if (first_heading > middle_angle) {
                            fourth_heading += M_PI;
                        }
                        if (middle_angle > second_heading) {
                            fifth_heading += M_PI;
                        }
                        if (second_heading > angle2) {
                            sixth_heading += M_PI;
                        }

                        if (third_heading > M_PI) {
                            third_heading -= 2 * M_PI;
                        }
                        if (third_heading < -M_PI) {
                            third_heading += 2 * M_PI;
                        }

                        if (fourth_heading > M_PI) {
                            fourth_heading -= 2 * M_PI;
                        }
                        if (fourth_heading < -M_PI) {
                            fourth_heading += 2 * M_PI;
                        }

                        if (fifth_heading > M_PI) {
                            fifth_heading -= 2 * M_PI;
                        }
                        if (fifth_heading < -M_PI) {
                            fifth_heading += 2 * M_PI;
                        }   

                        if (sixth_heading > M_PI) {
                            sixth_heading -= 2 * M_PI;
                        }
                        if (sixth_heading < -M_PI) {
                            sixth_heading += 2 * M_PI;
                        }

                        if (!isAngleClose(third_heading, all_available_headings, degree_tolerance)) {
                            all_available_headings.push_back(third_heading);
                            all_ranges.push_back(diff/4);
                        }
                        if (!isAngleClose(fourth_heading, all_available_headings, degree_tolerance)) {
                            all_available_headings.push_back(fourth_heading);
                            all_ranges.push_back(diff/4);
                        }
                        if (!isAngleClose(fifth_heading, all_available_headings, degree_tolerance)) {
                            all_available_headings.push_back(fifth_heading);
                            all_ranges.push_back(diff/4);
                        }
                        if (!isAngleClose(sixth_heading, all_available_headings, degree_tolerance)) {
                            all_available_headings.push_back(sixth_heading);
                            all_ranges.push_back(diff/4);
                        }
                        
                    }
                        
                }
            }
        }

	    //If no obstacles detected but there are pcl2 detected, publish the main 4 directions as available headings
        //If no pcl2 are detected, make the robot rotate for 2 seconds
        if ((!no_pcl && no_obstacles) || (all_available_headings.empty() && no_obstacles)) 
        {
            //Make it prefer moving forward, then backward, then to the right, then to the left
            all_available_headings.push_back(0.0);
            all_ranges.push_back(M_PI*2);
            all_available_headings.push_back(M_PI);
            all_ranges.push_back(M_PI);
            all_available_headings.push_back(-M_PI/2);
            all_ranges.push_back(M_PI/2);
            all_available_headings.push_back(M_PI/2);
            all_ranges.push_back(M_PI/2);
        }

        // Combine the headings and ranges, then sort by range
        std::vector<std::pair<double, double>> sorted_all_headings_with_ranges = sortHeadingsByRange(all_available_headings, all_ranges);

        // Extract the sorted all headings
        for (const auto& pair : sorted_all_headings_with_ranges) 
        {
            all_available_headings.push_back(pair.second);
        }
    }

    void do_explore(const std_msgs::msg::Bool::SharedPtr msg)
    {
        // Start the exploration process
        RCLCPP_INFO(this->get_logger(), "Exploration algorithm is running once.");

        //Update available headings
        find_available_headings();

        // First, consider the semi-plane centered around the robot's current forward orientation
        //double forward_center = yaw_c;
        double backward_center = yaw_c + M_PI;

        if (backward_center > M_PI) 
        {
            backward_center -= 2 * M_PI;
        }

        // Create the half-planes based on the robot's current position and orientation
        Point current_position(x_global_frame, y_global_frame);

        // Half-plane at yaw_c + 90 degrees
        // Half-planes are constructed by taking the area to the LEFT of the vector
        double angle_minus_90 = yaw_global_frame - M_PI/2;
        //Normalize the angle to be within pi to -pi
        if (angle_minus_90 > M_PI) 
        {
            angle_minus_90 -= 2 * M_PI;
        } 
        else if (angle_minus_90 < -M_PI) 
        {
            angle_minus_90 += 2 * M_PI;
        }
        Point direction_minus_90(cos(angle_minus_90), sin(angle_minus_90));
        Point end_minus_90 = current_position + direction_minus_90;

        Halfplane hp_minus_90(current_position, end_minus_90);
        halfplanes.push_back(hp_minus_90);
        RCLCPP_INFO(this->get_logger(), "Current Semi-plane was created and added to the list.");
        RCLCPP_INFO(this->get_logger(), "Semi-plane is the area to the LEFT of the vector from (%Lf,%Lf) to (%Lf, %Lf).", 
        current_position.x, current_position.y, end_minus_90.x, end_minus_90.y);
        RCLCPP_INFO(this->get_logger(), "Current yaw of the robot is: %f.", yaw_global_frame);

        // Compute the intersection of half-planes
        std::vector<Point> intersection = hp_intersect(halfplanes);

        // In the startExploration function, before returning the intersection points
        std::ofstream intersection_file;
        intersection_file.open("intersection_points.txt");
        int point_num = 0;
        std::cout << "##################" << std::endl;
        std::cout << "The intersection consists of the points: " << std::endl;
        for (const auto& point : intersection) 
        {
            point_num++;
            std::cout << "Point " << point_num << " : (" << point.x << "," << point.y << ")" << std::endl;
            intersection_file << point.x << " " << point.y << "\n";
        }
        intersection_file.close();
        /*
        For each point in the intersection (which is the convex polygon formed by the intersection of the semi-planes), check if the direction vector keeps the robot inside the intersection.
        This is done using the cross product of the direction vector and the vector from the current position to each point in the intersection. If the cross product is negative (considering a small epsilon value for precision), the point is to the right of the direction vector, indicating that the robot would move outside the intersection if it followed this heading.
        If for any point in the intersection, the cross product is negative, the heading is not valid (i.e., it would lead the robot outside the intersection), and we set the flag inside to false.
        */
        // Find the best heading within the intersection
        if (!intersection.empty())
        {
            double best_heading;
            bool heading_found = false;
            bool atleast1_valid_heading = false;
            //double min_angle_diff = std::numeric_limits<double>::max();

            for (const auto& heading : all_available_headings)
            {
                // double angle_diff = heading + yaw_global_frame;
                // // Normalize the angle to be within pi to -pi
                // if (angle_diff > M_PI) {
                //     angle_diff -= 2 * M_PI;
                // } else if (angle_diff < -M_PI) {
                //     angle_diff += 2 * M_PI;
                // }
                // Point goal_position(
                //     x_global_frame + cos(angle_diff),
                //     y_global_frame + sin(angle_diff)
                // );

                geometry_msgs::msg::PoseStamped goal_pose = calculate_goal_position(heading);
                Point goal_position(
                    goal_pose.pose.position.x,
                    goal_pose.pose.position.y
                );

                std::cout << "Goal point is (" << goal_position.x << "," << goal_position.y << "), for the heading: " << heading << std::endl;

                if (point_in_polygon(goal_position, intersection)) 
                {
                    atleast1_valid_heading = true;
                    // Check if this goal is near any visited waypoints
                    bool near_visited_waypoint = false;
                    for (const auto& wp : *visited_waypoints_) {
                        if (std::fabs(goal_position.x - wp.x) < 0.2 && 
                            std::fabs(goal_position.y - wp.y) < 0.2) {
                            std::cout << "Goal point is near a visisted point, skipping it.." << std::endl;
                            near_visited_waypoint = true;
                            break;
                        }
                    }

                    if (!near_visited_waypoint) {
                        best_heading = heading;
                        heading_found = true;
                        break;
                    }
                } 
            }

            if (!heading_found && atleast1_valid_heading) {
                for (const auto& heading : all_available_headings) {
                    // double angle_diff = heading + yaw_global_frame;
                    // // Normalize the angle to be within pi to -pi
                    // if (angle_diff > M_PI) {
                    //     angle_diff -= 2 * M_PI;
                    // } else if (angle_diff < -M_PI) {
                    //     angle_diff += 2 * M_PI;
                    // }
                    // Point goal_position(
                    //     x_global_frame + cos(angle_diff),
                    //     y_global_frame + sin(angle_diff)
                    // );

                    geometry_msgs::msg::PoseStamped goal_pose = calculate_goal_position(heading);
                    Point goal_position(
                        goal_pose.pose.position.x,
                        goal_pose.pose.position.y
                    );
                    //Calculate the goal yaw
                    double quat_x = goal_pose.pose.orientation.x;
                    double quat_y = goal_pose.pose.orientation.y;
                    double quat_z = goal_pose.pose.orientation.z;
                    double quat_w = goal_pose.pose.orientation.w;

                    double siny_cosp = 2.0 * (quat_w * quat_z + quat_x * quat_y);
                    double cosy_cosp = 1.0 - 2.0 * (quat_y * quat_y + quat_z * quat_z);
                    double angle_diff = atan2(siny_cosp, cosy_cosp);
                    
                    std::cout << "Goal point is (" << goal_position.x << "," << goal_position.y << "), for the heading: " << heading << std::endl;

                    if (point_in_polygon(goal_position, intersection)) {

                        // Find the heading that results in a different yaw degree
                        for (const auto& wp : *visited_waypoints_) {
                            double diff_yaw = atan2(sin(angle_diff - wp.yaw), cos(angle_diff - wp.yaw));
                            double opposite_yaw = atan2(sin(angle_diff - (wp.yaw + M_PI)), cos(angle_diff - (wp.yaw + M_PI)));

                            if ((std::fabs(diff_yaw) > (20 * M_PI / 180) || std::fabs(opposite_yaw) > (20 * M_PI / 180)) &&
                                std::fabs(goal_position.x - wp.x) < 0.2 && 
                                std::fabs(goal_position.y - wp.y) < 0.2) {
                                std::cout << "Goal point is near a visisted point, but with different yaw degree. Goal Selected." << std::endl;
                                best_heading = heading;
                                heading_found = true;
                                break;
                            }
                        }
                        // best_heading = heading;
                        // heading_found = true;
                        // break;
                    }
                    if (heading_found) break;
                }
            }

            if (heading_found) {
                moveTowardsHeading(best_heading);
                RCLCPP_INFO(this->get_logger(), "The heading %f was found at the intersection of ALL semi-planes.", best_heading);
                return;
            } else {
                RCLCPP_WARN(this->get_logger(), "No available headings found in the intersection of the semi-planes.");
            }
        }

        //Find the heading that is available and will cause the visit of unvisited cell
        RCLCPP_WARN(this->get_logger(), "Finding the new exploration direction.");
        double exploration_direction;
        bool exploration_dir_found = false;

        /*
        for (const auto& heading : all_available_headings) {
            // double angle_diff = heading + yaw_global_frame;
            // // Normalize the angle to be within pi to -pi
            // if (angle_diff > M_PI) {
            //     angle_diff -= 2 * M_PI;
            // } else if (angle_diff < -M_PI) {
            //     angle_diff += 2 * M_PI;
            // }
            // Point goal_position(
            //     x_global_frame + cos(angle_diff),
            //     y_global_frame + sin(angle_diff)
            // );

            geometry_msgs::msg::PoseStamped goal_pose = calculate_goal_position(heading);
            Point goal_position(
                goal_pose.pose.position.x,
                goal_pose.pose.position.y
            );

            // Check if this goal is near any visited waypoints
            bool near_visited_waypoint = false;
            for (const auto& wp : *visited_waypoints_) {
                if (std::fabs(goal_position.x - wp.x) < 0.2 && 
                    std::fabs(goal_position.y - wp.y) < 0.2) {
                    near_visited_waypoint = true;
                    break;
                }
            }

            if (!near_visited_waypoint) {
                exploration_direction = heading;
                exploration_dir_found = true;
                break;
            } 
        }
        */
        
        //Perform the rotation and reset the explored planes
        if (exploration_dir_found) {
                RCLCPP_WARN(this->get_logger(), "The new exploration direction is: %f", exploration_direction);
                rotating = true;
                Reset_Exploration_Direction(exploration_direction);
        } else {
                //Make it rotate 180 degrees, regardless 
                RCLCPP_WARN(this->get_logger(), "No new exploration direction found. Rotating 180 degrees");
                rotating = false;
                rotateToHeading(M_PI);
                // Clear all the half-planes from the vector
                halfplanes.clear();
                goal_reached_ = true;
        }
    }

    void Reset_Exploration_Direction(double direction)
    {
        if (rotating) {
                RCLCPP_INFO(this->get_logger(), "Rotating towards %f", direction);
                rotateToHeading(direction);
        } else {
                // Reset the flag 
                goal_reached_ = false;
                // Clear all the half-planes from the vector
                halfplanes.clear();
        }
    }

    void rotateToHeading(double heading)
    {
        //new orientation is heading
        double new_orientation =  heading;
        std::cout << "New orientation is: " << new_orientation << std::endl;

        if (new_orientation > M_PI) {
            new_orientation -= 2 * M_PI;
        } else if (new_orientation < -M_PI) {
            new_orientation += 2 * M_PI;
        }
        // Create the goal pose for the initial position
        geometry_msgs::msg::PoseStamped rotate_goal_pose;
        rotate_goal_pose.header.stamp = this->now();
        rotate_goal_pose.header.frame_id = "LiDar_Link";  

        //keep the current position
        rotate_goal_pose.pose.position.x = x_c;
        rotate_goal_pose.pose.position.y = y_c;
        rotate_goal_pose.pose.position.z = 0.0;

        // Set the initial orientation
        tf2::Quaternion q;
        q.setRPY(0, 0, new_orientation);
        rotate_goal_pose.pose.orientation = tf2::toMsg(q);

        geometry_msgs::msg::PoseStamped transformed_goal_pose;
        // Transform the goal_pose to the "map" frame
        try {
            // Use the same timestamp for the transform lookup
            tf_buffer_->transform(rotate_goal_pose, transformed_goal_pose, "map", tf2::durationFromSec(2.0));

            // Publish the transformed goal_pose
            
            //sendGoal(std::make_shared<geometry_msgs::msg::PoseStamped>(transformed_goal_pose));
            transformed_goal_pose.header.stamp = this-> now();
            //If 180 do not transform to map frame so that we can trigger the frontier points
            if(new_orientation==M_PI)
            {
                tf2::Quaternion q;
                q.setRPY(0, 0, M_PI);
                transformed_goal_pose.pose.orientation = tf2::toMsg(q);
            }
            goal_publisher->publish(transformed_goal_pose);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform goal_pose: %s", ex.what());
        }
    }


    void moveTowardsHeading(double heading)
    {
        //Stop Exploration untill the goal is reached
        double distance = 1.0;  // Define the distance for travel

        // Calculate the goal positions based on the current position and heading
        double x_goal = x_c + distance * cos(heading);
        double y_goal = y_c + distance * sin(heading);

        // Convert heading angle to quaternion
        tf2::Quaternion q;
        q.setRPY(0, 0, heading);

        geometry_msgs::msg::PoseStamped goal_pose;
        goal_pose.header.stamp = this->now();
        goal_pose.header.frame_id = "LiDar_Link";  // Initial frame

        goal_pose.pose.position.x = x_goal;
        goal_pose.pose.position.y = y_goal;
        goal_pose.pose.position.z = 0.0;
        goal_pose.pose.orientation = tf2::toMsg(q);

        geometry_msgs::msg::PoseStamped transformed_goal_pose;

        // Transform the goal_pose to the "map" frame
        try {
            // Use the same timestamp for the transform lookup
            tf_buffer_->transform(goal_pose, transformed_goal_pose, "map", tf2::durationFromSec(2.0));

            // Publish the transformed goal_pose
            //sendGoal(std::make_shared<geometry_msgs::msg::PoseStamped>(transformed_goal_pose));
            transformed_goal_pose.header.stamp = this-> now();
            goal_publisher->publish(transformed_goal_pose);
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform goal_pose: %s", ex.what());
        }
    }

    //Helper function that takes the heading and find the goal position in the map frame
    geometry_msgs::msg::PoseStamped calculate_goal_position(double heading) {

        double distance = 1.0;  // Define the distance for travel

        // Calculate the goal positions based on the current position and heading
        double x_goal = x_c + distance * cos(heading);
        double y_goal = y_c + distance * sin(heading);

        // Convert heading angle to quaternion
        tf2::Quaternion q;
        q.setRPY(0, 0, heading);

        geometry_msgs::msg::PoseStamped goal_pose;
        goal_pose.header.stamp = this->now();
        goal_pose.header.frame_id = "LiDar_Link";  // Initial frame

        goal_pose.pose.position.x = x_goal;
        goal_pose.pose.position.y = y_goal;
        goal_pose.pose.position.z = 0.0;
        goal_pose.pose.orientation = tf2::toMsg(q);

        geometry_msgs::msg::PoseStamped transformed_goal_pose;

        // Transform the goal_pose to the "map" frame
        try {
            // Use the same timestamp for the transform lookup
            tf_buffer_->transform(goal_pose, transformed_goal_pose, "map", tf2::durationFromSec(2.0));
            
        } catch (tf2::TransformException& ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform goal_pose: %s", ex.what());
        }
        // Publish the transformed goal_pose
        return transformed_goal_pose;
    }

    // Algorithm to find the polygon created by the intersection of half-planes
    std::vector<Point> hp_intersect(std::vector<Halfplane>& H) { 

        Point box[4] = {  // Bounding box in CCW order
            Point(inf, inf), 
            Point(-inf, inf), 
            Point(-inf, -inf), 
            Point(inf, -inf) 
        };

        for(int i = 0; i<4; i++) { // Add bounding box half-planes.
            Halfplane aux(box[i], box[(i+1) % 4]);
            H.push_back(aux);
        }

        // Sort by angle and start algorithm
        std::sort(H.begin(), H.end());
        std::deque<Halfplane> dq;
        int len = 0;
        for(int i = 0; i < int(H.size()); i++) {

            // Remove from the back of the deque while last half-plane is redundant
            while (len > 1 && H[i].out(inter(dq[len-1], dq[len-2]))) {
                dq.pop_back();
                --len;
            }

            // Remove from the front of the deque while first half-plane is redundant
            while (len > 1 && H[i].out(inter(dq[0], dq[1]))) {
                dq.pop_front();
                --len;
            }

            // Special case check: Parallel half-planes
            if (len > 0 && fabsl(cross(H[i].pq, dq[len-1].pq)) < eps) {
                // Opposite parallel half-planes that ended up checked against each other.
                if (dot(H[i].pq, dq[len-1].pq) < 0.0)
                    return std::vector<Point>();

                // Same direction half-plane: keep only the leftmost half-plane.
                if (H[i].out(dq[len-1].p)) {
                    dq.pop_back();
                    --len;
                }
                else continue;
            }

            // Add new half-plane
            dq.push_back(H[i]);
            ++len;
        }

        // Final cleanup: Check half-planes at the front against the back and vice-versa
        while (len > 2 && dq[0].out(inter(dq[len-1], dq[len-2]))) {
            dq.pop_back();
            --len;
        }

        while (len > 2 && dq[len-1].out(inter(dq[0], dq[1]))) {
            dq.pop_front();
            --len;
        }

        // Report empty intersection if necessary
        if (len < 3) return std::vector<Point>();

        // Reconstruct the convex polygon from the remaining half-planes.
        std::vector<Point> ret(len);
        for(int i = 0; i+1 < len; i++) {
            ret[i] = inter(dq[i], dq[i+1]);
        }
        ret.back() = inter(dq[len-1], dq[0]);
        return ret;
    }

    bool isWithinSemiPlane(double heading, double center_angle, double range) {
        double lower_bound = center_angle - range;
        double upper_bound = center_angle + range;

        if (lower_bound < -M_PI) lower_bound += 2 * M_PI;
        if (upper_bound > M_PI) upper_bound -= 2 * M_PI;

        if (lower_bound < upper_bound) {
            return heading >= lower_bound && heading <= upper_bound;
        } else {
            return heading >= lower_bound || heading <= upper_bound;
        }
    }

    // Checking if a point is inside a polygon
    bool point_in_polygon(Point point, const std::vector<Point>& polygon) {
        int num_vertices = polygon.size();
        long double x = point.x, y = point.y;
        bool inside = false;

        Point p1 = polygon[0], p2;

        for (int i = 1; i <= num_vertices; i++) {
            p2 = polygon[i % num_vertices];

            if (y > std::min(p1.y, p2.y)) {
                if (y <= std::max(p1.y, p2.y)) {
                    if (x <= std::max(p1.x, p2.x)) {
                        if (p1.y != p2.y) {
                            long double x_intersection = (y - p1.y) * (p2.x - p1.x) / (p2.y - p1.y) + p1.x;
                            if (p1.x == p2.x || x <= x_intersection) {
                                inside = !inside;
                            }
                        }
                    }
                }
            }

            p1 = p2;
        }

        return inside;
    }

    double x_c, y_c, yaw_c;
    int number_of_safest_headings;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    bool goal_reached_;
    bool first_plane_created, rotating;
    std::vector<double> all_available_headings, all_ranges;

    rclcpp::Time last_goal_reached_time;
    // Declare the waypoints container and halfplanes container
    std::vector<Halfplane> halfplanes;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr velodyne_points_subscriber;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr octomap_obstacles_subscriber;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr explore_command_subscriber;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cropped_cloud_publisher;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<std::unordered_set<Waypoint>> visited_waypoints_;
    double x_global_frame, y_global_frame, yaw_global_frame;

    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacles_cropped_cloud; 
    pcl::PointCloud<pcl::PointXYZ>::Ptr combined_cloud; //(new pcl::PointCloud<pcl::PointXYZ>());
    bool no_pcl, no_obstacles;

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GoalPointsGenerator>());
    rclcpp::shutdown();
    return 0;
}
