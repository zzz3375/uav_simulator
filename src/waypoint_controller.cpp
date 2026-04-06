#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Bool.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>
#include <string>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <nav_msgs/Odometry.h>

// 辅助函数：将roll, pitch, yaw转换为四元数
geometry_msgs::Quaternion quaternion_from_rpy(double roll, double pitch, double yaw) {
    tf2::Quaternion quaternion_tf2;
    quaternion_tf2.setRPY(roll, pitch, yaw);
    geometry_msgs::Quaternion quaternion = tf2::toMsg(quaternion_tf2);
    return quaternion;
}

class WaypointController {
private:
    ros::NodeHandle nh;
    ros::Publisher pose_pub;
    ros::Publisher takeoff_pub;
    ros::Publisher land_pub;
    ros::Publisher posctrl_pub;
    ros::Subscriber odom_sub;
    
    std::vector<geometry_msgs::Pose> waypoints;
    geometry_msgs::Pose home_pose;
    int current_waypoint;
    bool mission_started;
    bool mission_completed;
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        if (!mission_started) {
            // 记录起飞点作为 home 位置
            home_pose = msg->pose.pose;
        }
        
        if (mission_started && !mission_completed) {
            // 检查是否到达当前航点
            double distance = sqrt(
                pow(msg->pose.pose.position.x - waypoints[current_waypoint].position.x, 2) +
                pow(msg->pose.pose.position.y - waypoints[current_waypoint].position.y, 2) +
                pow(msg->pose.pose.position.z - waypoints[current_waypoint].position.z, 2)
            );
            
            if (distance < 0.5) { // 到达航点的阈值
                current_waypoint++;
                if (current_waypoint >= waypoints.size()) {
                    // 所有航点完成，返回 home 位置
                    ROS_INFO("All waypoints completed, returning home");
                    publishWaypoint(home_pose);
                    mission_completed = true;
                } else {
                    // 发布下一个航点
                    ROS_INFO("Reached waypoint %d, moving to waypoint %d", current_waypoint-1, current_waypoint);
                    publishWaypoint(waypoints[current_waypoint]);
                }
            }
        } else if (mission_completed) {
            // 检查是否返回 home 位置
            double distance = sqrt(
                pow(msg->pose.pose.position.x - home_pose.position.x, 2) +
                pow(msg->pose.pose.position.y - home_pose.position.y, 2) +
                pow(msg->pose.pose.position.z - home_pose.position.z, 2)
            );
            
            if (distance < 0.5) {
                // 到达 home 位置，降落
                ROS_INFO("Returned home, landing");
                std_msgs::Empty land_msg;
                land_pub.publish(land_msg);
                mission_started = false;
            }
        }
    }
    
    void publishWaypoint(const geometry_msgs::Pose& pose) {
        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "map";
        pose_stamped.header.stamp = ros::Time::now();
        pose_stamped.pose = pose;
        pose_pub.publish(pose_stamped);
    }
    
    void loadWaypoints(const std::string& yaml_file) {
        try {
            YAML::Node config = YAML::LoadFile(yaml_file);
            
            if (config["waypoints"]) {
                for (size_t i = 0; i < config["waypoints"].size(); i++) {
                    geometry_msgs::Pose waypoint;
                    
                    // 相对位置（相对于起飞点）
                    if (config["waypoints"][i]["relative"]) {
                        waypoint.position.x = home_pose.position.x + config["waypoints"][i]["position"]["x"].as<double>();
                        waypoint.position.y = home_pose.position.y + config["waypoints"][i]["position"]["y"].as<double>();
                        waypoint.position.z = home_pose.position.z + config["waypoints"][i]["position"]["z"].as<double>();
                    } else {
                        // 绝对位置
                        waypoint.position.x = config["waypoints"][i]["position"]["x"].as<double>();
                        waypoint.position.y = config["waypoints"][i]["position"]["y"].as<double>();
                        waypoint.position.z = config["waypoints"][i]["position"]["z"].as<double>();
                    }
                    
                    // 姿态：roll和pitch为0，yaw由用户定义（度数）
                    double yaw_deg = 0.0;
                    if (config["waypoints"][i]["yaw"]) {
                        yaw_deg = config["waypoints"][i]["yaw"].as<double>();
                    }
                    // 转换为弧度
                    double yaw_rad = yaw_deg * M_PI / 180.0;
                    waypoint.orientation = quaternion_from_rpy(0.0, 0.0, yaw_rad);
                    
                    waypoints.push_back(waypoint);
                    ROS_INFO("Loaded waypoint %zu: (%.2f, %.2f, %.2f), yaw: %.2f degrees (%.2f radians)", i, 
                             waypoint.position.x, waypoint.position.y, waypoint.position.z, yaw_deg, yaw_rad);
                }
            }
        } catch (const YAML::Exception& e) {
            ROS_ERROR("Error loading waypoints: %s", e.what());
        }
    }

public:
    WaypointController() : current_waypoint(0), mission_started(false), mission_completed(false) {
        // 初始化发布者
        pose_pub = nh.advertise<geometry_msgs::PoseStamped>("/CERLAB/quadcopter/setpoint_pose", 10);
        takeoff_pub = nh.advertise<std_msgs::Empty>("/CERLAB/quadcopter/takeoff", 10);
        land_pub = nh.advertise<std_msgs::Empty>("/CERLAB/quadcopter/land", 10);
        posctrl_pub = nh.advertise<std_msgs::Bool>("/CERLAB/quadcopter/posctrl", 10);
        
        // 订阅 odometry
        odom_sub = nh.subscribe("/CERLAB/quadcopter/odom_raw", 10, &WaypointController::odomCallback, this);
        
        // 启用位置控制
        std_msgs::Bool posctrl_msg;
        posctrl_msg.data = true;
        posctrl_pub.publish(posctrl_msg);
        ROS_INFO("Position control enabled");
    }
    
    void startMission(const std::string& yaml_file) {
        // 起飞
        std_msgs::Empty takeoff_msg;
        takeoff_pub.publish(takeoff_msg);
        ROS_INFO("Takeoff command sent");
        
        // 等待起飞稳定
        ros::Duration(3.0).sleep();
        
        // 加载航点
        loadWaypoints(yaml_file);
        
        if (waypoints.empty()) {
            ROS_ERROR("No waypoints loaded, mission aborted");
            return;
        }
        
        // 开始任务
        mission_started = true;
        mission_completed = false;
        current_waypoint = 0;
        
        // 发布第一个航点
        publishWaypoint(waypoints[current_waypoint]);
        ROS_INFO("Mission started, moving to first waypoint");
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_controller");
    
    if (argc != 2) {
        ROS_ERROR("Usage: rosrun uav_simulator waypoint_controller <waypoints.yaml>");
        return 1;
    }
    
    WaypointController controller;
    
    // 启动任务
    controller.startMission(argv[1]);
    
    ros::spin();
    return 0;
}