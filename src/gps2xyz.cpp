/*
 * 文件名: gps2xyz.cpp
 * 作者: Ziyang Liu
 * 创建日期: 2024-11-7
 * 描述: 用于纯跟踪控制器 离线轨迹跟踪
 *       发布：GNSS里程计(GNSS_odom)，离线轨迹
 *       订阅：GNSS的NMEA经纬度（/fix）、高度（/heading）
 */
#include <ros/ros.h>
#include "pure_pursuit_ctr/gps2xyz.h"
// #include <Eigen/Dense>
//  using Eigen::MatrixXd;
GPS2XYZ_Node::GPS2XYZ_Node(ros::NodeHandle &nh) : nh_(nh) // 使用节点名称初始化NodeHandle
{
    setlocale(LC_CTYPE, "zh_CN.utf8");
    trj_marker_pub = nh.advertise<visualization_msgs::Marker>("trj_goal", 1);
    odom_publisher = nh_.advertise<nav_msgs::Odometry>("GNSS_odom", 50);
    path_publisher = nh_.advertise<nav_msgs::Path>("GNSS_path", 1);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();
    Traj_init();

    ROS_INFO("Wait GNSS message ......");

    timer_traj = nh_.createTimer(ros::Duration(1), &GPS2XYZ_Node::traj_pub_callback, this); // 离线轨迹发布
    GPS_sub = nh_.subscribe("/fix", 10, &GPS2XYZ_Node::gpsFixCallback, this); // GNSS 经纬度 话题订阅
    Heading_sub = nh_.subscribe("/heading", 10, &GPS2XYZ_Node::gpsHeadingCallback, this); // GNSS 航向 话题订阅

}

// 离线轨迹初始化
void GPS2XYZ_Node::Traj_init()
{
    double trj_goal_x = 0;
    double trj_goal_y = 0;
    double trj_goal_z = 0;

    // double latitude1 = 36.5353943521;
    // double longitude1 = 116.7870265765;
    // double altitude1 = 63.058485077950984;

    double latitude1 = 36.53847365;
    double longitude1 = 116.78258650;
    double altitude1 = 63.058485077950984;
    // double latitude2 = 36.5353942542;
    // double longitude2 = 116.7876932146;
    // double altitude2 = 63.058485077950984;
    
    double latitude2 = 36.53856127;
    double longitude2 = 116.78264614;
    double altitude2 = 63.058485077950984;

    localCartesian.Reset(latitude1, longitude1, altitude1);
    // 经纬度 -> 当地坐标
    localCartesian.Forward(latitude2, longitude2, altitude2, trj_goal_x, trj_goal_y, trj_goal_z);

    ROS_INFO("receive x_s = %.10f  receive y_s = %.10f", trj_goal_x, trj_goal_y);
    ROS_INFO("receive x_s = %.10f  receive y_s = %.10f", trj_goal_x, trj_goal_y);

    // <<<<<<<<<<<<<<     离线轨迹 初始化    >>>>>>>>>>>>>>>>>
    trj_line.lifetime = ros::Duration();                    //  ros::Duration();   永远不会被删除
    trj_line.type = visualization_msgs::Marker::LINE_STRIP; //  形状为线
    trj_line.action = visualization_msgs::Marker::ADD;
    trj_line.header.frame_id = "odom";
    trj_line.ns = "lane";
    trj_line.id = 1;
    trj_line.scale.x = 0.1;
    trj_line.header.stamp = ros::Time::now();
    trj_line.color.r = 241;
    trj_line.color.g = 196;
    trj_line.color.b = 15;
    trj_line.color.a = 1.0; // 不透明
    trj_line.pose.orientation.w = 1;

    
    for (int i = 0; i<500; i++)
    {
        geometry_msgs::Point p;
        p.x = i/500.0*trj_goal_x*5;
        p.y = i/500.0*trj_goal_y*5;
        p.z = trj_goal_z;
        trj_line.points.push_back(p);
    }
    // 发布图形用
    // plot_img_ = Mat::zeros(600, 1500, CV_8UC3);
    // line(plot_img_, Point(50, 550), Point(750, 550), Scalar(255, 0, 0), 2); // x轴
    // line(plot_img_, Point(50, 550), Point(50, 50), Scalar(0, 255, 0), 2);   // y轴
    // putText(plot_img_, "X Axis (Cycles)", Point(700, 570), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(255, 0, 0), 2);
    // putText(plot_img_, "Y Axis (Error)", Point(20, 480), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 255, 0), 2);
    
    ROS_INFO("离线轨迹发布x0 = %f,x1 =%f ",trj_line.points[0].x, trj_line.points[499].x);
    ROS_INFO("离线轨迹发布y0 = %f,y1 =%f ",trj_line.points[0].y, trj_line.points[499].y);
}


void GPS2XYZ_Node::traj_pub_callback(const ros::TimerEvent &event)
{
    trj_marker_pub.publish(trj_line);
}
// 订阅 NavSatFix 并发布里程计信息
void GPS2XYZ_Node::gpsFixCallback(const sensor_msgs::NavSatFix &msg)
{
    double cartesian_x = 0;
    double cartesian_y = 0;
    double cartesian_z = 0;

    // 经纬度 -> 当地坐标
    localCartesian.Forward(msg.latitude, msg.longitude, msg.altitude, cartesian_x, cartesian_y, cartesian_z);
    //ROS_INFO("receive x_s = %.10f  receive y_s = %.10f", cartesian_x, cartesian_y);

    // tf2::Quaternion quaternion;
    // quaternion.setRPY(0.0, 0.0, 0.0);
    // geometry_msgs::Quaternion odom_quat = tf2::toMsg(quaternion);
    geometry_msgs::Quaternion odom_quat = heading_quat_xy;

    odom.header.stamp = ros::Time::now();
    odom.header.frame_id = "odom";

    // 机器人在轴上的平移量
    odom.pose.pose.position.x = cartesian_x;
    odom.pose.pose.position.y = cartesian_y;
    odom.pose.pose.position.z = cartesian_z;
    // 旋转信息
    odom.pose.pose.orientation = odom_quat;
    
    odom.child_frame_id = "base_link";

    // odom.twist.twist.linear.x = 0; // X方向前进速度
    // odom.twist.twist.linear.y = 0; // y方向前进速度
    // odom.twist.twist.angular.z = 0;          // 角速度

    odom_publisher.publish(odom);
    //  <<<<<<<<<<<<<<     Odom  tf2变换发布    >>>>>>>>>>>>>>>>>
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    transform.header.stamp = odom.header.stamp;

    transform.transform.translation.x = odom.pose.pose.position.x;
    transform.transform.translation.y = odom.pose.pose.position.y;
    transform.transform.translation.z = odom.pose.pose.position.z;
    transform.transform.rotation = odom_quat;
    // transform.transform.rotation.x = odom.pose.pose.orientation.x;
    // transform.transform.rotation.y = odom.pose.pose.orientation.y;
    // transform.transform.rotation.z = odom.pose.pose.orientation.z;
    // transform.transform.rotation.w = odom.pose.pose.orientation.w;
    tf_broadcaster_->sendTransform(transform);

     // <<<<<<<<<<<<<<     Path 发布（GNSS轨迹可视化）    >>>>>>>>>>>>>>>>>
    geometry_msgs::PoseStamped pose_stamped;

    pose_stamped.header.stamp = odom.header.stamp;
    pose_stamped.header.frame_id = "odom";
    pose_stamped.pose.position.x = odom.pose.pose.position.x;
    pose_stamped.pose.position.y = odom.pose.pose.position.y;
    pose_stamped.pose.position.z = odom.pose.pose.position.z;
    pose_stamped.pose.orientation = odom_quat;


    path.header.stamp = odom.header.stamp;
    path.poses.push_back(pose_stamped);
    path.header.frame_id = "odom";
    path_publisher.publish(path);

}
void GPS2XYZ_Node::gpsHeadingCallback(const geometry_msgs::QuaternionStamped &head_msg)
{
    //ROS_INFO("航向信息%f",head_msg.quaternion.z);
    heading_qua = head_msg.quaternion;
    
    // 转换为姿态角
    tf2::Quaternion tf2_qua;
    tf2::fromMsg(heading_qua, tf2_qua);
    // 获取 RPY 角（以弧度为单位）
    //tf2::Vector3 rpy;
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2_qua).getRPY(roll, pitch, yaw);
    
    // std::cout << "原始:Yaw: " << yaw << " rad" << std::endl;
    // std::cout << "原始:Yaw: " << yaw* 180.0 / M_PI << " deg" << std::endl;

    // 将航向角转换为 东北天导航坐标系
    double yaw_xy = M_PI/2 - yaw; 
        //ROS_INFO("航向信息%f",head_msg.quaternion.z);

    // 转换为四元数
    tf2::Quaternion quaternion_xy;
    quaternion_xy.setRPY(roll, pitch, yaw_xy);
    heading_quat_xy = tf2::toMsg(quaternion_xy);
    
    // 转换为姿态角（testing）
    // tf2::Quaternion tf2_qua_test;
    // tf2::fromMsg(odom_quat_xy, tf2_qua_test);

    // tf2::Matrix3x3(tf2_qua_test).getRPY(roll, pitch, yaw);
    // std::cout << "修正后:Yaw: " << yaw << " rad" << std::endl;
    // std::cout << "修正后:Yaw: " << yaw* 180.0 / M_PI << " deg" << std::endl;
}