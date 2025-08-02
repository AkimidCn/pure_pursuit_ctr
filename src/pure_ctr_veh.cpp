/*
 * 文件名: pure_ctr_veh.cpp
 * 作者: Ziyang Liu
 * 创建日期: 2024-11-7
 * 描述: 用于纯跟踪控制器 离线轨迹跟踪
 *       发布：跟踪轨迹、控制（cmd_vel）
 *       订阅：GNSS里程计(veh_odom)
 */
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/Marker.h>
#include <GeographicLib/LocalCartesian.hpp>
#include <geometry_msgs/Twist.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>
// #include <opencv2/highgui/highgui.hpp>
// #include <opencv2/opencv.hpp>
// #include <cv_bridge/cv_bridge.h>
// #include <sensor_msgs/Image.h>
// using namespace cv;

class Pure_ctr_Node
{
public:
    Pure_ctr_Node(ros::NodeHandle &nh) : nh_(nh) // 使用节点名称初始化NodeHandle
    {
        setlocale(LC_CTYPE, "zh_CN.utf8");
        // path_piblisher = nh_.advertise<nav_msgs::Path>("veh_path", 1);
        // image_pub_ = nh_.advertise<sensor_msgs::Image>("error_plot", 1);
        _time_now = ros::Time::now();
        _time_last = ros::Time::now();

        cmd_vel_piblisher = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);

        gps_odom = nh_.subscribe("GNSS_odom", 50, &Pure_ctr_Node::gnss_odom_callback, this); // GNSS里程计话题订阅

        trj_line = nh_.subscribe("trj_goal", 50, &Pure_ctr_Node::trj_goal_callback, this); // 离线轨迹 话题订阅
    }

    // main
    void gnss_odom_callback(const nav_msgs::Odometry &odom)
    {
        _time_now = ros::Time::now();
        double sampling_time = (_time_now - _time_last).toSec();
        //ROS_INFO("时间间隔 t = %f",sampling_time);

        // 1. 订阅当前位置、航向
        veh_state.x = odom.pose.pose.position.x;
        veh_state.y = odom.pose.pose.position.y;

        double roll, pitch, yaw;
        tf2::Quaternion tf2_qua_test;
        tf2::fromMsg(odom.pose.pose.orientation, tf2_qua_test);
        tf2::Matrix3x3(tf2_qua_test).getRPY(roll, pitch, yaw);
        ROS_INFO("当前航向角 = %f", yaw);
        veh_state.yaw = yaw;
                ROS_INFO("当前位置 = %f,%f", veh_state.x,veh_state.y);

        //ROS_INFO("GNSS_Odom receive x_s = %.10f  receive y_s = %.10f", veh_state.x, veh_state.y);
        int idx_ = trj_goal.size(); // 计算points中 点数
        //ROS_INFO("success轨迹点个数 = %d", idx_);
        // 2. 找最近点
        float cx;
        float cy;
        calc_target_index(veh_state.x, veh_state.y, trj_goal, idx, cx, cy);
        ROS_INFO("目标点 x = %f  y = %f",cx,cy);
        // 3. 纯跟踪计算角速度
        float w = pure_pursuit_control(veh_state.x, veh_state.y, veh_state.yaw, cx, cy, veh_state.l, veh_state.current_v);
        if (w > 0.2)
        {
            w = 0.2;
        }
        //ROS_INFO("角速度 w = %f",w);

        // 4. 发布cmd_vel控制
        cmd_vel.linear.x = veh_state.current_v;
        cmd_vel.linear.y = 0;
        cmd_vel.linear.z = 0;
        cmd_vel.angular.x = 0;
        cmd_vel.angular.y = 0;
        cmd_vel.angular.z = w;
        cmd_vel_piblisher.publish(cmd_vel);

        double a = veh_state.Kp * (veh_state.goal_v - veh_state.current_v);
        ROS_INFO("线速度 v = %f",veh_state.current_v);
        ROS_INFO("角速度 w = %f",w);

        veh_state.current_v = veh_state.current_v + a * sampling_time;
        _time_last = _time_now; // 记录时间

        // 图像发布用
        // plot_points.push_back(Point(-odom.pose.pose.position.x*10, odom.pose.pose.position.y));
        // polylines(plot_img_, plot_points, true, Scalar(0, 0, 255), 2);
        // sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", plot_img_).toImageMsg();;

        // image_pub_.publish(img_msg);
    }

    void trj_goal_callback(const visualization_msgs::Marker &msg)
    {
        trj_goal = msg.points;
    }

    // 查找最近的跟踪点
    // points包含多个geometry_msgs::Point类型，所以这里采用std::vector<geometry_msgs::Point>
    void calc_target_index(float x_real, float y_real, const std::vector<geometry_msgs::Point> &points, int &idx, float &cx, float &cy)
    {
        int idx_ = points.size();                               // 计算points中 点数
        float min_distance = std::numeric_limits<float>::max(); // 初始化一个较大的值
                            ROS_INFO("索引idx = %d",idx);
                    ROS_INFO("总idx_ = %d",idx_);
        for (int i = idx; i < idx_; i++)
        {


            float distance = sqrt((x_real - points[i].x) * (x_real - points[i].x) + (y_real - points[i].y) * (y_real - points[i].y));
            if (distance < min_distance)
            {
                idx = i;
                if (i + 20 < idx_)
                {
                    cx = points[i + 20].x;
                    cy = points[i + 20].y;
                }
                else
                {
                    cx = points[idx_ - 1].x;
                    cy = points[idx_ - 1].y;
                }
                min_distance = distance; // 替换最小值
            }
        }
    }

    float pure_pursuit_control(float x_real, float y_real, float yaw_real, float cx, float cy, float l, float v)
    {
        float alpha = atan2((cy - y_real), (cx - x_real)) - yaw_real;                   // 角度
        float lf = sqrt((x_real - cx) * (x_real - cx) + (y_real - cy) * (y_real - cy)); // 距离
        float w = 2.0 * v * sin(alpha) / lf;
        ROS_INFO("delatx = %f",cx - x_real);
        ROS_INFO("delaty = %f",cy - y_real);

        ROS_INFO("目标航向角 = %f",atan2((cy - y_real), (cx - x_real)));
        ROS_INFO("alpha = %f",alpha);

        return w;
    }

private:
    ros::NodeHandle nh_;
    // ros::Publisher image_pub_;
    // std::vector<Point> plot_points;
    ros::Publisher cmd_vel_piblisher;

    ros::Subscriber gps_odom;
    ros::Subscriber trj_line;
    geometry_msgs::Twist cmd_vel;
    ros::Time _time_now, _time_last;


    std::vector<geometry_msgs::Point> trj_goal; // 离线轨迹
                                                // Mat plot_img_;
        int idx;

    struct Pure_data  //车辆状态
    {
        float x;
        float y;
        float yaw;
        float dt = 0.1;
        float l = 0.5; // 轮距
        float goal_v = 0.4; // 目标车速
        float current_v = 0.0;
        float Kp = 0.1;  // 加速度

    };
    Pure_data veh_state;
};

int main(int argc, char **argv)
{
    // 初始化ROS系统，并指定节点名称（这里也可以不指定，但在构造函数中需要显式传递）
    ros::init(argc, argv, "veh_ctr_node");
    ros::NodeHandle nh; // NodeHandle对象，用于与ROS系统交互

    Pure_ctr_Node Pure_ctr_Node(nh);

    ros::spin(); // 处理回调函数队列中的一次回调

    return 0;
}
