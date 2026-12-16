// This node calculate the cost of the path from the current position of the robot to every frontier point in the current map by:
// 1. Find the Frontier Points from the current 2d map with its resolution as the distance between each point (as originally there are infinite frontier points)
// 2. Pass every Frontier point to the Nav2 package as a goal point 
// 3. Since the goal from this node is only to calculate the costs, disable the speed commands to the robot by mapping the /cmd_vel topic to a dummy topic (done in navigation launch file) 
// 4. Save the Paths (nav_msgs/Path) generated from the skeleton path planner (or any path planner associated with nav2)
// 5. Calculate the cost for each path 
// 6. Print the goal points associated with the lowest cost, the heighst cost, the intermediate cost. 
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <utility>
#include <numeric>
#include <iostream>
#include <fstream>
#include <string>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/impl/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <iomanip> // for std::setprecision
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"

class PathsCostFinder : public rclcpp::Node
{
public:
    PathsCostFinder() : Node("paths_cost_finder"), 
                            tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
                            tf_listener_(*tf_buffer_)
    {
        // Subscription to the map topic
        map_subscriber_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", 10, std::bind(&PathsCostFinder::mapCallback, this, std::placeholders::_1));

        // Subscription to the planned paths
        //path_subscriber_ = this->create_subscription<nav_msgs::msg::Path>(
        //    "/plan", 10, std::bind(&PathsCostFinder::pathCallback, this, std::placeholders::_1));

        // Subscription to the odom topic
        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/icp_odom", 10, std::bind(&PathsCostFinder::odomCallback, this, std::placeholders::_1));

        // Publisher for goal poses
        goal_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10);

        // Publisher for terminate goal poses
        terminate_goal_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
            "/terminate_goal", 10);

        //Publish the frontier points as markers for depugging
        frontier_points_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>(
            "/frontier_markers", 10);

        // Timer for publishing goals periodically
        //goal_publish_timer_ = this->create_wall_timer(
        //    std::chrono::seconds(1), std::bind(&PathsCostFinder::publishGoal, this));

        // Timer for publishing frontier points periodically
        process_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&PathsCostFinder::Process, this));

        //Publish best path for nav2 to start navigation
        nav2_optimal_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>(
            "/best_pose", 1);

        navigate_to_pose_client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, "navigate_to_pose");
        compute_path_to_pose_client_= rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(this, "compute_path_to_pose");

        RCLCPP_INFO(this->get_logger(), "Frontier Points Node has been initialized.");

        map_received = false;
        path_received_ = false;
        goal_reached_ = true;

        length_mean_ = 0.0;
        length_stddev_ = 0.0;
        deviation_mean_ = 0.0;
        deviation_stddev_ = 0.0;
    }

private:

    // Callback for map updates
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        // Take only the current map
        map_latest_ = msg;
        map_received = true;
    }

    // Callback for receiving paths
    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Path received. Calculating cost...");
        path_received_ = true;
        paths.emplace_back(msg);
        // Terminate the current goal to guarantee that the path will be calculated
        std_msgs::msg::Bool terminate_msg;
        terminate_msg.data = "True";  
        terminate_goal_publisher_->publish(terminate_msg);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {

        geometry_msgs::msg::PoseStamped pose_in1, pose_out1;
        pose_in1.pose = msg->pose.pose;
        pose_in1.header = msg->header;
        //Transform from "odom" frame to map frame
        try {
            tf_buffer_->transform(pose_in1, pose_out1, "map", tf2::durationFromSec(0.0));
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform %s to map: %s", msg->header.frame_id.c_str(), ex.what());
            return;
        }
        //Extract the positions
        global_x = pose_out1.pose.position.x;
        global_y = pose_out1.pose.position.y;

        tf2::Quaternion q_;
        tf2::fromMsg(pose_out1.pose.orientation, q_);
        global_yaw = tf2::impl::getYaw(q_);

    }

    bool sendPath(const geometry_msgs::msg::PoseStamped msg_path)
    {
        //Wait rclcpp action client to connect
        if (!compute_path_to_pose_client_->wait_for_action_server(std::chrono::seconds(10)))
        {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            return false;
        }

        //Assign start/end path to nav2 msg for forwarding to action client
        auto find_path_msg = nav2_msgs::action::ComputePathToPose::Goal();
        find_path_msg.goal.header.frame_id = find_path_msg.start.header.frame_id = "map";
        find_path_msg.goal.pose = msg_path.pose;
        find_path_msg.start.pose.position.x = global_x;
        find_path_msg.start.pose.position.y = global_y;
        tf2::Quaternion q_;
        q_.setRPY(0,0,global_yaw);
        find_path_msg.start.pose.orientation = tf2::toMsg(q_);
        //RCLCPP_INFO(this->get_logger(), "Sending path's goal Pose: (x: %f, y: %f)", find_path_msg.goal.pose.position.x, find_path_msg.goal.pose.position.y);

        //Send action and wait for result
        auto send_path_options = rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SendGoalOptions();
        send_path_options.goal_response_callback =
            [this](auto future) { this->pathResponseCallback(future); };
        send_path_options.feedback_callback =
            [this](auto, auto feedback) { this->pathfeedbackCallback(feedback); };
        send_path_options.result_callback =
            [this](auto result) { this->pathResultCallback(result); };
        
        //Send path and return result
        path_calculated_ = false;
        compute_path_to_pose_client_->async_send_goal(find_path_msg, send_path_options);
        // Wait for a short period of time for the result
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // Small delay to avoid busy-waiting
        return(path_calculated_);
        }

    void pathResponseCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::SharedPtr goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
	        //path_calculated_ = true;
        } else {
            //RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void pathfeedbackCallback(const std::shared_ptr<const nav2_msgs::action::ComputePathToPose::Feedback> feedback)
    {
        //RCLCPP_INFO(this->get_logger(), "Current pose: [%.2f, %.2f]", feedback->, feedback->current_pose.pose.position.y);
        //RCLCPP_INFO(this->get_logger(), "Navigation time: %.2f seconds", feedback->navigation_time.sec + feedback->navigation_time.nanosec / 1e9);
        //RCLCPP_INFO(this->get_logger(), "Estimated time remaining: %.2f seconds", feedback->estimated_time_remaining.sec + feedback->estimated_time_remaining.nanosec / 1e9);
        //RCLCPP_INFO(this->get_logger(), "Number of recoveries: %d", feedback->number_of_recoveries);
        //RCLCPP_INFO(this->get_logger(), "Distance remaining: %.2f meters", feedback->distance_remaining);
    }

    void pathResultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::WrappedResult &result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                //RCLCPP_INFO(this->get_logger(), "Path was calculated");
                paths.emplace_back(std::make_shared<nav_msgs::msg::Path>(result.result->path));
                // Log the number of poses in the path
                //RCLCPP_INFO(this->get_logger(), "Planned path contains %zu poses", result.result->path.poses.size());

                // You can now use the planned_path for further processing
                for (const auto& pose_stamped : result.result->path.poses) {
                    // Access each pose in the path
                    double x = pose_stamped.pose.position.x;
                    double y = pose_stamped.pose.position.y;
                    double z = pose_stamped.pose.position.z;
                    //RCLCPP_INFO(this->get_logger(), "Pose: (x: %f, y: %f)", x, y);
                }
                path_calculated_ = true;
                last_path_reached_time = this->now();
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Path calculation was aborted");
		        path_calculated_ = false;
                last_path_reached_time = this->now();
                return;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Path calculation was canceled");
		        path_calculated_ = false;
                last_path_reached_time = this->now();
                return;
            default:
                path_calculated_ = false;
                last_path_reached_time = this->now();
                RCLCPP_ERROR(this->get_logger(), "Unknown path claculation result code");
                return;
        }
    }

     void sendGoal(const geometry_msgs::msg::PoseStamped goal_pose)
    {
        if (!navigate_to_pose_client_->wait_for_action_server(std::chrono::seconds(10)))
        {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            return;
        }

        auto goal_msg = nav2_msgs::action::NavigateToPose::Goal();
        goal_msg.pose = goal_pose;

        RCLCPP_INFO(this->get_logger(), "Sending goal");

        auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            [this](auto future) { this->goalResponseCallback(future); };
        send_goal_options.feedback_callback =
            [this](auto, auto feedback) { this->feedbackCallback(feedback); };
        send_goal_options.result_callback =
            [this](auto result) { this->resultCallback(result); };

        navigate_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
	    goal_reached_ = false;
    }

    void goalResponseCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
	    //goal_reached_ = true;
        } else {
            RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result");
        }
    }

    void feedbackCallback(const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
    {
        //RCLCPP_INFO(this->get_logger(), "Current pose: [%.2f, %.2f]", feedback->current_pose.pose.position.x, feedback->current_pose.pose.position.y);
        //RCLCPP_INFO(this->get_logger(), "Navigation time: %.2f seconds", feedback->navigation_time.sec + feedback->navigation_time.nanosec / 1e9);
        //RCLCPP_INFO(this->get_logger(), "Estimated time remaining: %.2f seconds", feedback->estimated_time_remaining.sec + feedback->estimated_time_remaining.nanosec / 1e9);
        //RCLCPP_INFO(this->get_logger(), "Number of recoveries: %d", feedback->number_of_recoveries);
        //RCLCPP_INFO(this->get_logger(), "Distance remaining: %.2f meters", feedback->distance_remaining);
    }

    void resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult &result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Goal was reached");
                goal_reached_ = true;
                last_goal_reached_time = this->now();
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
		        goal_reached_ = false;
                last_goal_reached_time = this->now();
                return;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
		        goal_reached_ = false;
                last_goal_reached_time = this->now();
                return;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                return;
        }
    }
    
    void Process()
    {
        if(map_received && goal_reached_){
            //If you have map and you need frontier points
            if(paths.empty() && frontier_points.empty())
            {
                //goal_timestamp = this->now();
                int width = map_latest_->info.width;
                int height = map_latest_->info.height;
                auto map_data = map_latest_->data;
                double resolution = map_latest_->info.resolution;
                double robot_radius = 0.2;
                auto origin_x = map_latest_->info.origin.position.x;
                auto origin_y = map_latest_->info.origin.position.y;

                frontier_points = findFrontierPoints(map_data, width, height, global_x, global_y, global_yaw, resolution, robot_radius, origin_x, origin_y);

                publishFrontierMarkers_viz(frontier_points, map_latest_->info.origin, map_latest_->info.resolution);

                RCLCPP_INFO(this->get_logger(), "Number of Frontiers found is: %zu", frontier_points.size());
            }
            //If you have frontier points and you need equal no of path calculation send one FP for path calc and delete from the list
            else if(frontier_points.size()>0)
            {
                //Send goals
                geometry_msgs::msg::PoseStamped goal_msg;
                goal_msg.header.frame_id = "map";
                goal_msg.pose.position.x = map_latest_->info.origin.position.x + frontier_points[0].second * map_latest_->info.resolution;
                goal_msg.pose.position.y = map_latest_->info.origin.position.x + frontier_points[0].first * map_latest_->info.resolution;
                goal_msg.pose.orientation.w = 1.0;
                bool done = sendPath(goal_msg);
                frontier_points.erase(frontier_points.begin()); // Erase the first element
                //if(!done) RCLCPP_WARN(this->get_logger(), "Path of Frontier %zu not calculated!", paths.size());
        
            }
            //If paths are calculated find the best
            else if(paths.size()>1 && frontier_points.size() == 0)
            {
                RCLCPP_INFO(this->get_logger(), "Finished publishing all goals.");
                RCLCPP_INFO(this->get_logger(), "Number of Paths received: %zu", paths.size());

                // Calculate the cost for multiple values of alpha_1 and show their respective goal points
                double start = pow(10, -3);
                double last = 8 * pow(10, -1);
                int num_points = 100;

                std::vector<double> alpha1_values = logspace(start, last, num_points);
                std::cout << std::fixed << std::setprecision(6);

                // Verify limits
                std::cout << "upper limit of alpha_1 is " << last << " and lower limit is " << start << std::endl;

                // Open the text files for saving data

                std::ofstream BestPaths_File("/home/omninuc/projects/path_cost_finder/log/best_paths.txt");
                if (!BestPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }

                std::ofstream MidPaths_File("/home/omninuc/projects/path_cost_finder/log/mid_paths.txt");
                if (!MidPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }

                 std::ofstream WorstPaths_File("/home/omninuc/projects/path_cost_finder/log/worst_paths.txt");
                if (!WorstPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }


                // Data should be saved in structure:
                // alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev
                // path level: best, mid, worst
                // The respective paths should be also saved in yaml file 
                
                BestPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;
                MidPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;
                WorstPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;
                const double alpha_1 = 0.2;
                //for (const double alpha_1 : alpha1_values) {
                     // Analyze the paths collected to each frontier point
                    double cheapest_cost = std::numeric_limits<double>::infinity();
                    double highest_cost = -std::numeric_limits<double>::infinity();
                    double mid_cost = 0.0;

                    double cheapest_length = 0.0;
                    double highest_length = 0.0;
                    double mid_length = 0.0;

                    double cheapest_length_norm = 0.0;
                    double highest_length_norm = 0.0;
                    double mid_length_norm = 0.0;

                    double cheapest_angledev = 0.0;
                    double highest_angledev = 0.0;
                    double mid_angledev = 0.0;

                    double cheapest_angledev_norm = 0.0;
                    double highest_angledev_norm = 0.0;
                    double mid_angledev_norm = 0.0;

                    nav_msgs::msg::Path::SharedPtr cheapest_path;
                    nav_msgs::msg::Path::SharedPtr highest_path;
                    nav_msgs::msg::Path::SharedPtr mid_path;
                    int cheapest_index = 0;
                    int highest_index = 0;
                    int mid_index = 0;

                    computeNormalizationParameters();

                    // Find the cheapest and highest cost paths
                    for (int i = 0; i < paths.size(); ++i) {

                        auto [cost, total_length, total_heading_deviation, length_normalized, deviation_normalized] = calculatePathCost(paths[i], alpha_1);

                        if (cost < cheapest_cost) {
                            cheapest_cost = cost;
                            cheapest_path = paths[i];
                            cheapest_length = total_length;
                            cheapest_length_norm = length_normalized;
                            cheapest_angledev = total_heading_deviation;
                            cheapest_angledev_norm = deviation_normalized;
                            cheapest_index = i;
                        } 

                        if (cost > highest_cost) {
                            highest_cost = cost;
                            highest_path = paths[i];
                            highest_length = total_length;
                            highest_length_norm = length_normalized;
                            highest_angledev = total_heading_deviation;
                            highest_angledev_norm = deviation_normalized;
                            highest_index = i;
                        }
                    }

                    // Calculate the mid cost (average of cheapest and highest)
                    mid_cost = (cheapest_cost + highest_cost) / 2.0;

                    // Now find the path with the closest cost to the mid cost

                    // Initialize mid_path
                    mid_path = cheapest_path;
                    for (int i = 0; i < paths.size(); ++i) {
                        auto [cost, total_length, total_heading_deviation, length_normalized, deviation_normalized] = calculatePathCost(paths[i], alpha_1);

                        // Check if this path is the one closest to the mid cost
                        if (std::fabs(cost - mid_cost) < std::fabs(mid_cost - std::get<0>(calculatePathCost(mid_path, alpha_1)))) {
                            mid_path = paths[i];
                            mid_length = total_length;
                            mid_length_norm = length_normalized;
                            mid_angledev = total_heading_deviation;
                            mid_angledev_norm = deviation_normalized;
                            mid_index = i;
                        }
                    }

                    // Get the last pose (goal point) for each path
                    auto cheapest_goal_pose = cheapest_path->poses.back().pose; // Last pose in the cheapest path
                    auto highest_goal_pose = highest_path->poses.back().pose; // Last pose in the highest path
                    auto mid_goal_pose = mid_path->poses.back().pose; // Last pose in the mid path

                    // Save data to file
                    // alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev
                    BestPaths_File << alpha_1 << ",best," << cheapest_cost << "," << cheapest_length << "," << cheapest_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << cheapest_length_norm << "," << cheapest_angledev_norm << "," << cheapest_goal_pose.position.x << "," << cheapest_goal_pose.position.y << std::endl;
                    
                    MidPaths_File << alpha_1 << ",mid," << mid_cost << "," << mid_length << "," << mid_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << mid_length_norm << "," << mid_angledev_norm << "," << mid_goal_pose.position.x << "," << mid_goal_pose.position.y << std::endl;

                    WorstPaths_File << alpha_1 << ",worst," << highest_cost << "," << highest_length << "," << highest_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << highest_length_norm << "," << highest_angledev_norm << "," << highest_goal_pose.position.x << "," << highest_goal_pose.position.y << std::endl;

                    RCLCPP_INFO(this->get_logger(), "For Alpha = %.2f :", alpha_1);
                    // Print the goal points associated with the lowest cost, the highest cost, and the intermediate cost
                    RCLCPP_INFO(this->get_logger(), "Cheapest Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                cheapest_goal_pose.position.x, cheapest_goal_pose.position.y, cheapest_cost);
                    RCLCPP_INFO(this->get_logger(), "Highest Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                highest_goal_pose.position.x, highest_goal_pose.position.y, highest_cost);
                    RCLCPP_INFO(this->get_logger(), "Mid Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                mid_goal_pose.position.x, mid_goal_pose.position.y, mid_cost); 
                    for(uint32_t i=0;i<mid_path->poses.size();i++)
                    {
                        //RCLCPP_INFO(this->get_logger(), "Mid Point %d - Position: (%.4f, %.4f)", i, mid_path->poses[i].pose.position.x, mid_path->poses[i].pose.position.y);
                    }
                    RCLCPP_INFO(this->get_logger(), "#####");
                    //paths.clear();
                //}

                //Send goal and wait for completion
                geometry_msgs::msg::PoseStamped msg;
                msg.header.frame_id = "map";
                //msg.header.stamp = this->now();
                msg.pose = mid_goal_pose;
                sendGoal(msg);
                goal_reached_ = false;

                // Close the file
                BestPaths_File.close();
                MidPaths_File.close();
                WorstPaths_File.close();
                std::cout << "Data has been written to the files." << std::endl;
                paths.clear();

                frontier_points.clear();
            }
            //If paths are calculated find the best
            else if(paths.size()==1 && frontier_points.size() == 0)
            {
                paths.clear();
                frontier_points.clear();
            }
            else 
            {
                paths.clear();
                frontier_points.clear(); 
            }
        }
    }

    // Function to find frontier points from the occupancy grid
    /*
    Identifies frontier points in the occupancy grid map.
    Frontier points are boundaries between free (0) and unknown (-1) cells.

    Args:
        map_data (numpy.ndarray): 2D array representing the occupancy grid.
        resolution (float): Resolution of the map (meters per cell).

    Returns:
        list: List of tuples representing the frontier points in (row, col) format.
    */       
    std::vector<std::pair<int, int>> findFrontierPoints(const std::vector<int8_t> &map_data, int width, int height, 
                                                    double global_x, double global_y, double global_yaw, 
                                                    double resolution, double robot_radius, auto origin_x, auto origin_y)
    {
        std::vector<std::pair<int, int>> frontier_points;

        // Temporary vector to store initial frontier points
        std::vector<std::pair<int, int>> initial_frontier_points;

        // Step 1: Identify all frontier points
        for (int row = 0; row < height; ++row)
        {
            for (int col = 0; col < width; ++col)
            {
                int index = row * width + col;

                // Check if the current cell is free space
                if (map_data[index] == 0)
                {
                    // Check its neighbors for unknown space (-1)
                    bool is_frontier = false;

                    // Neighbors: top, bottom, left, right, and diagonals
                    std::vector<std::pair<int, int>> neighbors = {
                        {row - 1, col}, {row + 1, col}, {row, col - 1}, {row, col + 1},
                        {row - 1, col - 1}, {row - 1, col + 1}, {row + 1, col - 1}, {row + 1, col + 1}};

                    for (const auto &[n_row, n_col] : neighbors)
                    {
                        // Bounds check
                        if (n_row >= 0 && n_row < height && n_col >= 0 && n_col < width)
                        {
                            int neighbor_index = n_row * width + n_col;
                            if (map_data[neighbor_index] == -1)
                            {
                                is_frontier = true;
                                break;
                            }
                        }
                    }

                    // Add the point to the initial frontier list if it is a frontier
                    if (is_frontier)
                    {
                        initial_frontier_points.emplace_back(row, col);
                    }
                }
            }
        }

        // Step 2: Filter frontier points based on connected frontier cluster size
        for (const auto &[row, col] : initial_frontier_points)
        {
            int connected_count = 0;

            // Use a queue for BFS to explore the connected cluster
            std::queue<std::pair<int, int>> queue;
            std::set<std::pair<int, int>> visited;
            queue.emplace(row, col);
            visited.emplace(row, col);

            while (!queue.empty())
            {
                auto [current_row, current_col] = queue.front();
                queue.pop();
                ++connected_count;

                // Neighbors: top, bottom, left, right, and diagonals
                std::vector<std::pair<int, int>> neighbors = {
                    {current_row - 1, current_col}, {current_row + 1, current_col},
                    {current_row, current_col - 1}, {current_row, current_col + 1},
                    {current_row - 1, current_col - 1}, {current_row - 1, current_col + 1},
                    {current_row + 1, current_col - 1}, {current_row + 1, current_col + 1}};

                for (const auto &[n_row, n_col] : neighbors)
                {
                    // Bounds check and ensure the neighbor is a frontier point
                    if (n_row >= 0 && n_row < height && n_col >= 0 && n_col < width &&
                        std::find(initial_frontier_points.begin(), initial_frontier_points.end(),
                                std::make_pair(n_row, n_col)) != initial_frontier_points.end() &&
                        visited.find(std::make_pair(n_row, n_col)) == visited.end())
                    {
                        queue.emplace(n_row, n_col);
                        visited.emplace(n_row, n_col);
                    }
                }
            }

            // Add the point to the final frontier list if it is part of a sufficiently large cluster
            if (connected_count >= 20)
            {
                frontier_points.emplace_back(row, col);
            }
        }

        // Step 3: Filter out redundant frontier points
        std::vector<std::pair<int, int>> reduced_frontier_points;
        std::set<std::pair<int, int>> seen;

        for (const auto &[row, col] : frontier_points)
        {
            // Take one point out of every 4 in a square pattern
            if (((row % 2 == 0) || (col % 2 == 0)) && seen.find({row, col}) == seen.end())
            {
                reduced_frontier_points.emplace_back(row, col);
                seen.insert({row, col});
            }
        }

        // Step 4: Map any point behind the robot to be on the line of the robot
        std::vector<std::pair<int, int>> final_frontier_points;
        for (auto &[row, col] : reduced_frontier_points)
        {
            
            double point_x = origin_x + col * resolution; // Convert grid index to real-world x-coordinate
            double point_y = origin_y + row * resolution; // Convert grid index to real-world y-coordinate

            // Check if the point is behind the robot
            double dx = point_x - global_x;
            double dy = point_y - global_y;
            double angle_to_point = atan2(dy, dx);
            double relative_angle = angle_to_point - global_yaw;

            // Normalize relative_angle to [-PI, PI]
            while (relative_angle > M_PI) relative_angle -= 2 * M_PI;
            while (relative_angle < -M_PI) relative_angle += 2 * M_PI;

            if (relative_angle > M_PI / 2 || relative_angle < -M_PI / 2)
            {
                 // Calculate the perpendicular orientation (global_yaw ± 90°)
                double yaw_perpendicular = global_yaw + M_PI_2; // Use -M_PI_2 for the opposite direction

                // Project the point onto the perpendicular line
                double projection_length = dx * cos(yaw_perpendicular) + dy * sin(yaw_perpendicular);
                double mapped_x = global_x + projection_length * cos(yaw_perpendicular);
                double mapped_y = global_y + projection_length * sin(yaw_perpendicular);


                // Check if the mapped point is within the ignore radius
                double distance_to_robot = sqrt(pow(mapped_x - global_x, 2) + pow(mapped_y - global_y, 2));
                if (distance_to_robot <= robot_radius)
                {
                    continue; // Ignore the point
                }

                // Correct conversion from real-world to grid indices
                col = static_cast<int>(std::round((mapped_x - origin_x) / resolution));
                row = static_cast<int>(std::round((mapped_y - origin_y) / resolution));

            }

            // Step 5: Check if the point is inside the free region (0 = free space, -1 = unknown, 100 = occupied)
            int index = row * width + col;
            if (map_data[index] == 0) // Not free space
            {
                final_frontier_points.emplace_back(row, col);
            }

            // Add the valid point to the final list
            
        }

        return final_frontier_points;
    }

    /*
    void publishFrontiers()
    {
        if (!frontier_queue_.empty()){

            geometry_msgs::msg::PoseStamped frontier_pt_msg = frontier_queue_.front();
            frontier_queue_.pop(); // Remove the goal after publishing

            //Assign 

            if (!path_received_){
                // Wait for the path of the current goal to be received
                RCLCPP_INFO(this->get_logger(), "Waiting for the path to be received...");
                return; // Skip this cycle until the path is received
            }

            //auto goal_msg = goal_queue_.front();
            //goal_queue_.pop(); // Remove the goal after publishing

            // Terminate the current goal to guarantee that the path will be calculated
            //std_msgs::msg::Bool terminate_msg;
            //terminate_msg.data = true;
            //terminate_goal_publisher_->publish(terminate_msg);

            //Send the goal for path to be calculated asynchronously
            sendPath(frontier_pt_msg);
            //Wait for the result asynchronously

            // Publish the goal
            //goal_publisher_->publish(goal_msg);
            //RCLCPP_INFO(this->get_logger(), "Published goal at (%f, %f)", goal_msg.pose.position.x, goal_msg.pose.position.y);

            path_received_ = false;

        } 
        else 
        {
            if (!paths.empty()) {
                paths.clear();
                    
                RCLCPP_INFO(this->get_logger(), "Finished publishing all goals.");
                RCLCPP_INFO(this->get_logger(), "Number of Paths received: %zu", paths.size());

                // Calculate the cost for multiple values of alpha_1 and show their respective goal points
                double start = pow(10, -3);
                double last = 8 * pow(10, -1);
                int num_points = 100;

                std::vector<double> alpha1_values = logspace(start, last, num_points);
                std::cout << std::fixed << std::setprecision(6);

                // Verify limits
                std::cout << "upper limit of alpha_1 is " << last << " and lower limit is " << start << std::endl;

                // Open the text files for saving data

                std::ofstream BestPaths_File("data/best_paths.txt");
                if (!BestPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }

                std::ofstream MidPaths_File("data/mid_paths.txt");
                if (!MidPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }

                 std::ofstream WorstPaths_File("data/worst_paths.txt");
                if (!WorstPaths_File.is_open()) {
                    std::cerr << "Error opening file!" << std::endl;
                    return;
                }


                // Data should be saved in structure:
                // alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev
                // path level: best, mid, worst
                // The respective paths should be also saved in yaml file 
                
                BestPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;
                MidPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;
                WorstPaths_File << "alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev, goal_x, goal_y" << std::endl;

                for (const double alpha_1 : alpha1_values) {
                     // Analyze the paths collected to each frontier point
                    double cheapest_cost = std::numeric_limits<double>::infinity();
                    double highest_cost = -std::numeric_limits<double>::infinity();
                    double mid_cost = 0.0;

                    double cheapest_length = 0.0;
                    double highest_length = 0.0;
                    double mid_length = 0.0;

                    double cheapest_length_norm = 0.0;
                    double highest_length_norm = 0.0;
                    double mid_length_norm = 0.0;

                    double cheapest_angledev = 0.0;
                    double highest_angledev = 0.0;
                    double mid_angledev = 0.0;

                    double cheapest_angledev_norm = 0.0;
                    double highest_angledev_norm = 0.0;
                    double mid_angledev_norm = 0.0;

                    nav_msgs::msg::Path::SharedPtr cheapest_path;
                    nav_msgs::msg::Path::SharedPtr highest_path;
                    nav_msgs::msg::Path::SharedPtr mid_path;
                    int cheapest_index = 0;
                    int highest_index = 0;
                    int mid_index = 0;

                    computeNormalizationParameters();

                    // Find the cheapest and highest cost paths
                    for (int i = 0; i < paths.size(); ++i) {

                        auto [cost, total_length, total_heading_deviation, length_normalized, deviation_normalized] = calculatePathCost(paths[i], alpha_1);

                        if (cost < cheapest_cost) {
                            cheapest_cost = cost;
                            cheapest_path = paths[i];
                            cheapest_length = total_length;
                            cheapest_length_norm = length_normalized;
                            cheapest_angledev = total_heading_deviation;
                            cheapest_angledev_norm = deviation_normalized;
                            cheapest_index = i;
                        } 

                        if (cost > highest_cost) {
                            highest_cost = cost;
                            highest_path = paths[i];
                            highest_length = total_length;
                            highest_length_norm = length_normalized;
                            highest_angledev = total_heading_deviation;
                            highest_angledev_norm = deviation_normalized;
                            highest_index = i;
                        }
                    }

                    // Calculate the mid cost (average of cheapest and highest)
                    mid_cost = (cheapest_cost + highest_cost) / 2.0;

                    // Now find the path with the closest cost to the mid cost

                    // Initialize mid_path
                    mid_path = cheapest_path;
                    for (int i = 0; i < paths.size(); ++i) {
                        auto [cost, total_length, total_heading_deviation, length_normalized, deviation_normalized] = calculatePathCost(paths[i], alpha_1);

                        // Check if this path is the one closest to the mid cost
                        if (std::fabs(cost - mid_cost) < std::fabs(mid_cost - std::get<0>(calculatePathCost(mid_path, alpha_1)))) {
                            mid_path = paths[i];
                            mid_length = total_length;
                            mid_length_norm = length_normalized;
                            mid_angledev = total_heading_deviation;
                            mid_angledev_norm = deviation_normalized;
                            mid_index = i;
                        }
                    }

                    // Get the last pose (goal point) for each path
                    auto cheapest_goal_pose = cheapest_path->poses.back().pose; // Last pose in the cheapest path
                    auto highest_goal_pose = highest_path->poses.back().pose; // Last pose in the highest path
                    auto mid_goal_pose = mid_path->poses.back().pose; // Last pose in the mid path

                    // Save data to file
                    // alpha1_value, path_level, cost, total_length, total angl_dev, length_mean, lenght_stddev, angle_dev_mean, angle_dev_stddev, normalized total_length, normalized angl_dev
                    BestPaths_File << alpha_1 << ",best," << cheapest_cost << "," << cheapest_length << "," << cheapest_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << cheapest_length_norm << "," << cheapest_angledev_norm << "," << cheapest_goal_pose.position.x << "," << cheapest_goal_pose.position.y << std::endl;
                    
                    MidPaths_File << alpha_1 << ",mid," << mid_cost << "," << mid_length << "," << mid_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << mid_length_norm << "," << mid_angledev_norm << "," << mid_goal_pose.position.x << "," << mid_goal_pose.position.y << std::endl;

                    WorstPaths_File << alpha_1 << ",worst," << highest_cost << "," << highest_length << "," << highest_angledev << "," << length_mean_ << "," << length_stddev_ 
                            << "," << deviation_mean_ << "," << deviation_stddev_ << "," << highest_length_norm << "," << highest_angledev_norm << "," << highest_goal_pose.position.x << "," << highest_goal_pose.position.y << std::endl;

                    RCLCPP_INFO(this->get_logger(), "For Alpha = %.2f :", alpha_1);
                    // Print the goal points associated with the lowest cost, the highest cost, and the intermediate cost
                    RCLCPP_INFO(this->get_logger(), "Cheapest Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                cheapest_goal_pose.position.x, cheapest_goal_pose.position.y, cheapest_cost);
                    RCLCPP_INFO(this->get_logger(), "Highest Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                highest_goal_pose.position.x, highest_goal_pose.position.y, highest_cost);
                    RCLCPP_INFO(this->get_logger(), "Mid Path - Goal Point: (%.2f, %.2f) with cost: %.2f", 
                                mid_goal_pose.position.x, mid_goal_pose.position.y, mid_cost);    
                    RCLCPP_INFO(this->get_logger(), "#####");
                    //Send goal and wait for completion
                    geometry_msgs::msg::PoseStamped msg;
                    msg.header.frame_id = "base_footprint";
                    msg.header.stamp = this->now();
                    msg.pose = mid_goal_pose;
                    sendGoal(msg);
                    paths.clear();
                }

                // Close the file
                BestPaths_File.close();
                MidPaths_File.close();
                WorstPaths_File.close();
                std::cout << "Data has been written to the files." << std::endl;
            }
        }
    }
    */

    // Function to publish frontier points as markers
    void publishFrontierMarkers_viz(const std::vector<std::pair<int, int>> &frontier_points,
                                const geometry_msgs::msg::Pose &origin,
                                double resolution)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = this->get_clock()->now();
        marker.ns = "frontiers";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::POINTS;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // Set marker scale
        marker.scale.x = 0.05; // Size of the points
        marker.scale.y = 0.05;
        marker.scale.z = 0.05;

        // Set marker color (e.g., red points)
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0; // Alpha (transparency)

        // Convert frontier points to world coordinates and add to marker
        for (const auto &point : frontier_points)
        {
            geometry_msgs::msg::Point p;
            p.x = origin.position.x + point.second * resolution;
            p.y = origin.position.y + point.first * resolution;
            p.z = 0.0;
            marker.points.push_back(p);
        }

        // Publish the marker
        frontier_points_publisher_->publish(marker);

        RCLCPP_INFO(this->get_logger(), "Published %zu frontier points as markers.", frontier_points.size());
    }

    // Function to calculate the cost of a path
    std::tuple<double, double, double, double, double> calculatePathCost(const nav_msgs::msg::Path::SharedPtr path, double alpha_1)
    {
        if (path->poses.empty())
        {
            std::cerr << "Path is empty, cost cannot be calculated." << std::endl;
            return std::make_tuple(0,0,0,0,0);
        }

        double total_length = 0.0;
        double max_heading_deviation = -std::numeric_limits<double>::infinity();

        // Parameters
        //double alpha_1 = 0.5;  // Weight for length vs heading deviation
        //double epsilon = 1e-6; // Small value to avoid division by zero

        // Define the length of the non-convex boundary to be explored
        double l_n = 10.05;

        // Find desired orientation (the angle of the straight line between robot's initial position and the frontier point)
        const auto &last_pose = path->poses[path->poses.size()-1].pose;
        double frontier_x = last_pose.position.x;
        double frontier_y = last_pose.position.y;

        // Compute desired angle using atan2
        double delta_x = frontier_x - global_x;
        double delta_y = frontier_y - global_y;
        double desired_angle = atan2(delta_y, delta_x); // Angle in radians, range [-pi, pi]

        // Initialize previous position and yaw
        double prev_x = global_x;
        double prev_y = global_y;
        double prev_yaw = global_yaw;

        // Initialize the max heading deviation
        max_heading_deviation = (global_yaw - desired_angle);
        max_heading_deviation =  normalize_to_pi(max_heading_deviation);
        max_heading_deviation = fabs(max_heading_deviation);
        //max_heading_deviation = normalize_0_2pi(max_heading_deviation);
        //std::cout << "Initial max heading is " << max_heading_deviation << std::endl;

        //std::cout << "####" << std::endl;
        // Iterate through the path poses
        for (size_t i = 0; i < path->poses.size()-1; ++i)
        {
            const auto &current_pose = path->poses[i].pose;

            // Get current position
            double current_x = current_pose.position.x;
            double current_y = current_pose.position.y;

            // Calculate segment length
            double dx = current_x - prev_x;
            double dy = current_y - prev_y;
            double segment_length = std::sqrt(dx * dx + dy * dy);
            total_length += segment_length;

            // Get current yaw from orientation
            tf2::Quaternion q(
                current_pose.orientation.x,
                current_pose.orientation.y,
                current_pose.orientation.z,
                current_pose.orientation.w);
            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw); // Extract yaw from quaternion

            // Calculate raw heading deviation
            double raw_heading_deviation = yaw - desired_angle;

            // Normalize to the range (-pi, pi]
            double heading_deviation = normalize_to_pi(raw_heading_deviation);

            // Ensure the deviation is positive if required (e.g., for max heading deviation in cost)
            double norm_heading_dev = fabs(heading_deviation);

            // Normalize heading deviation to be between 0 and 2pi
            //double norm_heading_dev = normalize_0_2pi(heading_deviation);

            if (norm_heading_dev > max_heading_deviation) {
                max_heading_deviation = norm_heading_dev;
                // For debugging
                //std::cout << "Desired angle is " << desired_angle << ", current point's angle is " << yaw << ", difference is " << heading_deviation << ", norm diff is " << max_heading_deviation << std::endl;
            }

            // Update previous position and yaw
            prev_x = current_x;
            prev_y = current_y;
            prev_yaw = yaw;
        }

        // Normalize the values using precomputed means and standard deviations
        double length_normalized = (total_length)/(l_n);

        // Compute total cost
        double cost = alpha_1 * 1/(length_normalized) + (1.0 - alpha_1) * max_heading_deviation;

        // Output the results
        // std::cout << "Total Length: " << total_length << std::endl;
        // std::cout << "Total Heading Deviation: " << total_heading_deviation << std::endl;
        // std::cout << "Path Cost: " << cost << std::endl;

        return std::make_tuple(cost, total_length, max_heading_deviation, length_normalized, max_heading_deviation);
    }

    // Function to calculate the mean of a vector
    double calculateMean(const std::vector<double> &values) {
        if (values.empty()) return 0.0;
        return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    }

    // Function to calculate the standard deviation of a vector
    double calculateStdDev(const std::vector<double> &values, double mean) {
        if (values.size() <= 1) return 0.0;
        double variance = std::accumulate(values.begin(), values.end(), 0.0,
                                        [mean](double sum, double value) {
                                            return sum + (value - mean) * (value - mean);
                                        }) / (values.size() - 1);
        return std::sqrt(variance);
    }

    // function to precompute means and standard deviations of path lengths and angle deviations
    void computeNormalizationParameters() {
        std::vector<double> lengths, deviations;

        for (const auto &path : paths) {
            double total_length = 0.0;
            double total_heading_deviation = 0.0;

            double prev_x = global_x;
            double prev_y = global_y;
            double prev_yaw = global_yaw;

            for (const auto &pose : path->poses) {
                // Compute segment length
                double dx = pose.pose.position.x - prev_x;
                double dy = pose.pose.position.y - prev_y;
                total_length += std::sqrt(dx * dx + dy * dy);

                // Compute heading deviation
                tf2::Quaternion q(
                    pose.pose.orientation.x,
                    pose.pose.orientation.y,
                    pose.pose.orientation.z,
                    pose.pose.orientation.w);
                tf2::Matrix3x3 m(q);
                double roll, pitch, yaw;
                m.getRPY(roll, pitch, yaw);
                total_heading_deviation += std::fabs(yaw - prev_yaw);

                prev_x = pose.pose.position.x;
                prev_y = pose.pose.position.y;
                prev_yaw = yaw;
            }

            lengths.push_back(total_length);
            deviations.push_back(total_heading_deviation);
        }

        // Compute mean and standard deviation
        length_mean_ = calculateMean(lengths);
        length_stddev_ = calculateStdDev(lengths, length_mean_);
        deviation_mean_ = calculateMean(deviations);
        deviation_stddev_ = calculateStdDev(deviations, deviation_mean_);

        //RCLCPP_INFO(this->get_logger(), "Length Mean: %.2f, StdDev: %.2f", length_mean_, length_stddev_);
        //RCLCPP_INFO(this->get_logger(), "Deviation Mean: %.2f, StdDev: %.2f", deviation_mean_, deviation_stddev_);

        return;
    }

    // Define logspace function to try different values of alpha_1
    std::vector<double> logspace(double startExp, double endExp, int numPoints) {
        std::vector<double> result;
        double logStart = std::log10(startExp);
        double logEnd = std::log10(endExp);
        double step = (logEnd - logStart) / (numPoints - 1);
        
        for (int i = 0; i < numPoints; ++i) {
            double exponent = logStart + i * step;
            result.push_back(std::pow(10, exponent));
        }
        return result;
    }

    // Normalize an angle to [0, 2pi)
    double normalize_to_pi(double angle) {
        angle = fmod(angle + M_PI, 2 * M_PI);
        if (angle < 0) {
            angle += 2 * M_PI;
        }
        return angle - M_PI;
    }



    // Subscribers and publishers
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr terminate_goal_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr nav2_optimal_path_publisher_;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigate_to_pose_client_;
    rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr compute_path_to_pose_client_;
    nav_msgs::msg::OccupancyGrid::SharedPtr map_latest_;

    rclcpp::Time last_goal_reached_time, last_path_reached_time, goal_timestamp;
    bool goal_reached_, path_calculated_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr frontier_points_publisher_;
    rclcpp::TimerBase::SharedPtr goal_publish_timer_, process_timer_; // Timer for periodic goal publishing
    std::queue<geometry_msgs::msg::PoseStamped> frontier_queue_; // Queue to hold goal points


    // Data
    std::vector<double> path_costs_; // To store path costs
    std::vector<std::pair<int, int>> frontier_points; // To store frontier points
    std::vector<nav_msgs::msg::Path::SharedPtr> paths;
    double global_x, global_y, global_yaw;

    // Booleans for conditions
    bool map_received;
    bool path_received_;

    // TF
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    tf2_ros::TransformListener tf_listener_;


    // Z-Norm
    double length_mean_;
    double length_stddev_;
    double deviation_mean_;
    double deviation_stddev_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathsCostFinder>());
    rclcpp::shutdown();
    return 0;
}
