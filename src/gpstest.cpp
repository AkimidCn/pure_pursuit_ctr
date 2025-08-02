// GPS经纬度转换到当地坐标系节点 WGS84
#include <ros/ros.h>
#include "pure_pursuit_ctr/gps2xyz.h"

int main(int argc, char **argv)
{
    // 初始化ROS系统，并指定节点名称（这里也可以不指定，但在构造函数中需要显式传递）
    ros::init(argc, argv, "gps2xyz_node");
    ros::NodeHandle nh; // NodeHandle对象，用于与ROS系统交互

    GPS2XYZ_Node gps_node(nh);

    ros::spin(); // 处理回调函数队列中的一次回调

    return 0;
}
