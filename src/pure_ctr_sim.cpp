// 纯跟踪 仿真程序

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h> //发布轨迹用
#include <geometry_msgs/Twist.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <tf2/utils.h>
// #include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>
#include <chrono>  

#include <thread>  
class Pure_Node
{
public:
    // 构造函数，接受节点名称作为参数
    Pure_Node(ros::NodeHandle &nh) : nh_(nh) // 使用节点名称初始化NodeHandle
    {
                setlocale(LC_CTYPE, "zh_CN.utf8");

        marker_pub = nh.advertise<visualization_msgs::Marker>("trj_goal", 1);  
        Traj_init(); // 规划轨迹初始化
        timer_traj = nh_.createTimer(ros::Duration(1), &Pure_Node::traj_pub_callback, this); // 规划轨迹发布
        _time_now = ros::Time::now();
        _time_last = ros::Time::now();
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();

        odom_piblisher = nh_.advertise<nav_msgs::Odometry>("veh_odom", 50);
        path_piblisher = nh_.advertise<nav_msgs::Path>("veh_path", 1);
        timer_Odom = nh_.createTimer(ros::Duration(0.1), &Pure_Node::Odom_callback, this); // Odom发布
    }

    // 轨迹初始化
    void Traj_init()
    {
        // <<<<<<<<<<<<<<     规划轨迹 发布    >>>>>>>>>>>>>>>>>
        line.lifetime = ros::Duration();        //  ros::Duration();   永远不会被删除
        line.type = visualization_msgs::Marker::LINE_STRIP; //  形状为线
        line.action = visualization_msgs::Marker::ADD;
        line.header.frame_id = "odom";
        line.ns = "lane";
        line.id = 1;
        line.scale.x = 0.03;
        line.header.stamp = ros::Time::now();
        line.color.r = 160;
        line.color.g = 82;
        line.color.b = 45;  // 红色
        line.color.a = 1.0; // 不透明
        line.pose.orientation.w = 1;

        for (int i = 0; i < 500 ; i++)
        {
            geometry_msgs::Point p;
            p.x =  0.1*i;
            p.y =  sin(p.x/5)*p.x/2 -1;
            p.z =  0 ;
            line.points.push_back(p);
            //marker_pub.publish(line); 
        }
    }
    // 轨迹持续发布
    void traj_pub_callback(const ros::TimerEvent &event)
    {
       marker_pub.publish(line); 
    }

    // 查找最近的跟踪点
    // points包含多个geometry_msgs::Point类型，所以这里采用std::vector<geometry_msgs::Point>
    void calc_target_index(float x_real, float y_real, const std::vector<geometry_msgs::Point>& points, int &idx, float &cx, float &cy)
    {
        int idx_ = points.size(); // 计算points中 点数
        float min_distance = std::numeric_limits<float>::max();  //初始化一个较大的值
        for (int i = idx; i < idx_; i++)
        {
            float distance =  sqrt((x_real-points[i].x)*(x_real-points[i].x) + (y_real-points[i].y)*(y_real-points[i].y));
            if (distance < min_distance)
            {
                idx = i;
                if (i + 10 < idx_)
                {
                    cx = points[i+10].x;
                    cy = points[i+10].y;
                }
                else
                {
                    cx = points[idx_-1].x;
                    cy = points[idx_-1].y;
                }

                min_distance = distance; //替换最小值 
            }
        }
    }

    float pure_pursuit_control(float x_real, float y_real, float yaw_real, float cx, float cy, float l, float v)
    {
        float alpha = atan2((cy - y_real),(cx - x_real)) - yaw_real;   // 角度
        float lf = sqrt((x_real-cx)*(x_real-cx) + (y_real-cy)*(y_real-cy)); //距离
        float w = 2*v*sin(alpha)/lf;
        return w;
    }
    // 里程计发布 仿真差速车实际轨迹
    void Odom_callback(const ros::TimerEvent &event)
    {
        // 纯跟踪找最近点
        //int idx;
        Pure_data.x = Robot_Pos.X;
        Pure_data.y = Robot_Pos.Y;
        Pure_data.yaw = Robot_Angle.Z;
        float cx;
        float cy;
        calc_target_index(Pure_data.x, Pure_data.y, line.points, idx, cx ,cy);
        // ROS_INFO("最近点 idx = %d",idx);
        double Kp = 0.05;
        double a = Kp * (Pure_data.goal_v - Pure_data.current_v);
        // 纯跟踪计算角速度
        float w = pure_pursuit_control(Pure_data.x, Pure_data.y, Pure_data.yaw, cx, cy, Pure_data.l, Pure_data.current_v);
        ROS_INFO("线速度 v = %f",Pure_data.current_v);
        ROS_INFO("角速度 w = %f",w);



        //  <<<<<<<<<<<<<<     Odom发布    >>>>>>>>>>>>>>>>>
        _time_now = ros::Time::now();
        double sampling_time = (_time_now - _time_last).toSec();
        // 速度和角速度
        double V = Pure_data.current_v;
        double W = w;
        Pure_data.current_v = Pure_data.current_v+sampling_time*a;
        Robot_Pos.X += sampling_time * V * cos(Robot_Angle.Z);
        Robot_Pos.Y += sampling_time * V * sin(Robot_Angle.Z);
        Robot_Pos.Z = 0;
        Robot_Angle.Z += sampling_time * W; // 航向

        tf2::Quaternion quaternion;
        quaternion.setRPY(0.0, 0.0, Robot_Angle.Z);
        // geometry_msgs::msg::Quaternion odom_quat = tf2::toMsg(quaternion);
        geometry_msgs::Quaternion odom_quat = tf2::toMsg(quaternion);
        odom.header.stamp = _time_now;
        odom.header.frame_id = "odom";

        // 机器人在轴上的平移量
        odom.pose.pose.position.x = Robot_Pos.X;
        odom.pose.pose.position.y = Robot_Pos.Y;
        odom.pose.pose.position.z = 0.0;

        odom.pose.pose.orientation = odom_quat;
        // 旋转信息
        odom.child_frame_id = "base_link";
        Robot_Vel.X = V;
        Robot_Vel.Y = 0;
        Robot_Vel.Z = 0;
        odom.twist.twist.linear.x = Robot_Vel.X; // X方向前进速度
        odom.twist.twist.linear.y = Robot_Vel.Y; // y方向前进速度
        odom.twist.twist.angular.z = W;          // 角速度

        odom_piblisher.publish(odom);
        //  <<<<<<<<<<<<<<     Odom  tf2变换发布    >>>>>>>>>>>>>>>>>
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        transform.header.stamp = _time_now;

        transform.transform.translation.x = odom.pose.pose.position.x;
        transform.transform.translation.y = odom.pose.pose.position.y;
        transform.transform.translation.z = odom.pose.pose.position.z;
        transform.transform.rotation.x = odom.pose.pose.orientation.x;
        transform.transform.rotation.y = odom.pose.pose.orientation.y;
        transform.transform.rotation.z = odom.pose.pose.orientation.z;
        transform.transform.rotation.w = odom.pose.pose.orientation.w;
        tf_broadcaster_->sendTransform(transform);
            // ROS_INFO("电机3速度模式指令发送");

        // <<<<<<<<<<<<<<     Path 发布    >>>>>>>>>>>>>>>>>
        geometry_msgs::PoseStamped pose_stamped;

        pose_stamped.header.stamp = _time_now;
        pose_stamped.header.frame_id = "odom";
        pose_stamped.pose.position.x = Robot_Pos.X;
        pose_stamped.pose.position.y = Robot_Pos.Y;
        pose_stamped.pose.position.z = 0.0;
        pose_stamped.pose.orientation = odom_quat;

        path.header.stamp = _time_now;
        path.poses.push_back(pose_stamped);
        ROS_INFO("path=%f",path.poses[0].pose.position.x);
        path.header.frame_id = "odom";
        path_piblisher.publish(path);
        
        _time_last = _time_now; // 记录时间
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher odom_piblisher;
    ros::Publisher path_piblisher;
    ros::Publisher marker_pub;

    nav_msgs::Odometry odom;
    nav_msgs::Path path;

    geometry_msgs::TransformStamped transform;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    ros::Timer timer_Odom;
    ros::Timer timer_traj;

    typedef struct __Vel_Pos_Data_
    {
        double X;
        double Y;
        double Z;
    } Vel_Pos_Data;
    Vel_Pos_Data Robot_Pos; // 机器人的位置
    Vel_Pos_Data Robot_Angle;
    Vel_Pos_Data Robot_Vel; // 机器人的速度
    // double sampling_time;   // 采样时间
    ros::Time _time_now, _time_last;

    visualization_msgs::Marker line ;
    double trj_t[10000];
    double trj_x[10000];
    double trj_y[10000];
    int idx = 0;
    struct Pure_data
    {
        float x;
        float y;
        float yaw;
        float dt = 0.1;
        float l = 0.5; //轮距
        float goal_v = 0.5; //车速
        float current_v = 0;
    };
    Pure_data Pure_data;
};

int main(int argc, char **argv)
{
    // 初始化ROS系统，并指定节点名称（这里也可以不指定，但在构造函数中需要显式传递）
    ros::init(argc, argv, "veh_ctr_node");
    ros::NodeHandle nh; // NodeHandle对象，用于与ROS系统交互

    Pure_Node Pure_Node(nh);

    ros::spin(); // 处理回调函数队列中的一次回调

    return 0;
}
