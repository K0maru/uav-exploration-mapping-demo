/**
 * @file tf_broadcaster_node.cpp
 */
#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseStamped.h>

void stereoPoseCallbackA(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    static tf2_ros::TransformBroadcaster br;
    geometry_msgs::TransformStamped trans_map_base;

    trans_map_base.header.stamp = msg->header.stamp;
    trans_map_base.header.frame_id = msg->header.frame_id; // 父坐标系
    trans_map_base.child_frame_id = "iris_0/base_link"; // 子坐标系
    trans_map_base.transform.translation.x = msg->pose.position.x;
    trans_map_base.transform.translation.y = msg->pose.position.y;
    trans_map_base.transform.translation.z = msg->pose.position.z;
    trans_map_base.transform.rotation = msg->pose.orientation;

    br.sendTransform(trans_map_base);
}

void relativePoseCallbackB(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    static tf2_ros::TransformBroadcaster br;
    geometry_msgs::TransformStamped trans_map_base;

    trans_map_base.header.stamp = msg->header.stamp;
    trans_map_base.header.frame_id = msg->header.frame_id; // 父坐标系
    trans_map_base.child_frame_id = "iris_1/base_link"; // 子坐标系
    trans_map_base.transform.translation.x = msg->pose.position.x;
    trans_map_base.transform.translation.y = msg->pose.position.y;
    trans_map_base.transform.translation.z = msg->pose.position.z;
    trans_map_base.transform.rotation = msg->pose.orientation;

    br.sendTransform(trans_map_base);
}

// void AinBPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
//     static tf2_ros::TransformBroadcaster br;
//     geometry_msgs::TransformStamped trans_A_in_B;
//     trans_A_in_B.header.stamp = msg->header.stamp;
//     trans_A_in_B.header.frame_id = "iris_1/base
// }

int main(int argc, char** argv)
{
    ros::init(argc, argv, "multi_static_tf");
    ros::NodeHandle nh;

    static tf2_ros::StaticTransformBroadcaster static_broadcaster;

    std::vector<geometry_msgs::TransformStamped> transforms;

    tf2::Quaternion q;
    //q.setRPY(M_PI, M_PI/2, M_PI/2);  // Roll(X)=180°, Pitch(Y)=90°, Yaw(Z)=90°
    //q.setRPY(3*M_PI/2,0, 3*M_PI/2); 
    q.setRPY(0,0, 0); 
    geometry_msgs::Quaternion q_msg = tf2::toMsg(q);

    // // UAV body -> 左相机
    // geometry_msgs::TransformStamped t1;
    // t1.header.stamp = ros::Time::now();
    // t1.header.frame_id = "iris_0/base_link";
    // t1.child_frame_id = "left_camera_link";
    // t1.transform.translation.x = 0.1;
    // t1.transform.translation.y = 0.0;
    // t1.transform.translation.z = 0.0;
    // t1.transform.rotation = q_msg;
    // transforms.push_back(t1);

    // // 左相机 -> 右相机
    // geometry_msgs::TransformStamped t2;
    // t2.header.stamp = ros::Time::now();
    // t2.header.frame_id = "left_camera_link";
    // t2.child_frame_id = "right_camera_link";
    // t2.transform.translation.x = 0.06;
    // t2.transform.translation.y = 0.0;
    // t2.transform.translation.z = 0.0;
    // t2.transform.rotation = q_msg;
    // transforms.push_back(t2);

    // base_link -> stereo_camera_frame
    geometry_msgs::TransformStamped t3;
    t3.header.stamp = ros::Time::now();
    t3.header.frame_id = "iris_0/base_link";
    t3.child_frame_id = "iris_0/stereo_camera_frame";
    t3.transform.translation.x = 0.1;
    t3.transform.translation.y = 0.0;
    t3.transform.translation.z = 0.0;
    t3.transform.rotation = q_msg;
    transforms.push_back(t3);

        // base_link -> stereo_camera_frame
    geometry_msgs::TransformStamped t4;
    t4.header.stamp = ros::Time::now();
    t4.header.frame_id = "iris_1/base_link";
    t4.child_frame_id = "iris_1/stereo_camera_frame";
    t4.transform.translation.x = 0.1;
    t4.transform.translation.y = 0.0;
    t4.transform.translation.z = 0.0;
    t4.transform.rotation = q_msg;
    transforms.push_back(t4);

    // 发布所有静态 TF
    static_broadcaster.sendTransform(transforms);

    ROS_INFO("All static TFs published");

    ros::Subscriber A_stereo_pose_sub = nh.subscribe("/iris_0/mavros_iris_0/vision_pose/pose", 10, stereoPoseCallbackA);
    ros::Subscriber B_relative_pose_sub = nh.subscribe("/iris_1/mavros_iris_1/relative_pose/pose", 10, relativePoseCallbackB);
    //ros::Subscriber A_in_B_pose_sub = nh.subscribe("/iris_1/mavros_iris_1/A_in_B_pose/pose", 10, AinBPoseCallback);

    ros::spin(); // 保持节点活着
    return 0;
}
