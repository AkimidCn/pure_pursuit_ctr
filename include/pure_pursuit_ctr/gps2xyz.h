#ifndef GPS2XYZ_H
#define GPS2XYZ_H

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/Geocentric.hpp>

#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h> //发布轨迹用
#include <geometry_msgs/Twist.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <chrono>  

#include <thread>  
class GPS2XYZ_Node
{
public:
    // 构造函数，接受节点名称作为参数
    GPS2XYZ_Node(ros::NodeHandle &nh); // 使用节点名称初始化NodeHandle
    // 订阅 GPS 话题
    void gpsFixCallback(const sensor_msgs::NavSatFix &msg);
    void gpsHeadingCallback(const geometry_msgs::QuaternionStamped &head_msg);

    void Traj_init();
    void traj_pub_callback(const ros::TimerEvent &event);

private:
    ros::NodeHandle nh_; // NodeHandle对象，用于与ROS系统交互
                         // std::string nodeName_; // 节点名称
    ros::Publisher odom_publisher;
    ros::Publisher path_publisher;
    ros::Publisher trj_marker_pub;

    ros::Subscriber GPS_sub;   // 经纬度
    ros::Subscriber Heading_sub;  // 航向
    geometry_msgs::Quaternion heading_qua;
    geometry_msgs::Quaternion heading_quat_xy;

    GeographicLib::LocalCartesian localCartesian;

    ros::Timer timer_traj;
    visualization_msgs::Marker trj_line; // 离线轨迹 可视化

    nav_msgs::Odometry odom;
    nav_msgs::Path path;

    geometry_msgs::TransformStamped transform;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif
