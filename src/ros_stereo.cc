/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/


#include<iostream>
#include<algorithm>
#include<fstream>
#include<chrono>

#include<ros/ros.h>
#include<geometry_msgs/PoseStamped.h>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <std_msgs/Float32MultiArray.h>

#include<opencv2/core/core.hpp>

#include"../../../include/System.h"

using namespace std;

class ImageGrabber
{
public:
    ImageGrabber(ORB_SLAM3::System* pSLAM):mpSLAM(pSLAM){}

    void GrabStereo(const sensor_msgs::ImageConstPtr& msgLeft,const sensor_msgs::ImageConstPtr& msgRight);
    ros::Publisher stereo_pub_pose;
    //ros::Publisher MapPoints_pub;
    ORB_SLAM3::System* mpSLAM;
    bool do_rectify;
    cv::Mat M1l,M2l,M1r,M2r;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "RGBD");
    ros::start();

    if(argc != 4)
    {
        cerr << endl << "Usage: rosrun ORB_SLAM3 Stereo path_to_vocabulary path_to_settings do_rectify" << endl;
        ros::shutdown();
        return 1;
    }    

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    ORB_SLAM3::System SLAM(argv[1],argv[2],ORB_SLAM3::System::STEREO,false);

    ImageGrabber igb(&SLAM);

    stringstream ss(argv[3]);
	ss >> boolalpha >> igb.do_rectify;

    if(igb.do_rectify)
    {      
        // Load settings related to stereo calibration
        cv::FileStorage fsSettings(argv[2], cv::FileStorage::READ);
        if(!fsSettings.isOpened())
        {
            cerr << "ERROR: Wrong path to settings" << endl;
            return -1;
        }

        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
        fsSettings["LEFT.K"] >> K_l;
        fsSettings["RIGHT.K"] >> K_r;

        fsSettings["LEFT.P"] >> P_l;
        fsSettings["RIGHT.P"] >> P_r;

        fsSettings["LEFT.R"] >> R_l;
        fsSettings["RIGHT.R"] >> R_r;

        fsSettings["LEFT.D"] >> D_l;
        fsSettings["RIGHT.D"] >> D_r;

        int rows_l = fsSettings["LEFT.height"];
        int cols_l = fsSettings["LEFT.width"];
        int rows_r = fsSettings["RIGHT.height"];
        int cols_r = fsSettings["RIGHT.width"];

        if(K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() || R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
                rows_l==0 || rows_r==0 || cols_l==0 || cols_r==0)
        {
            cerr << "ERROR: Calibration parameters to rectify stereo are missing!" << endl;
            return -1;
        }

        cv::initUndistortRectifyMap(K_l,D_l,R_l,P_l.rowRange(0,3).colRange(0,3),cv::Size(cols_l,rows_l),CV_32F,igb.M1l,igb.M2l);
        cv::initUndistortRectifyMap(K_r,D_r,R_r,P_r.rowRange(0,3).colRange(0,3),cv::Size(cols_r,rows_r),CV_32F,igb.M1r,igb.M2r);
    }

    ros::NodeHandle nh;

    message_filters::Subscriber<sensor_msgs::Image> left_sub(nh, "/camera/left/image_raw", 1);
    message_filters::Subscriber<sensor_msgs::Image> right_sub(nh, "/camera/right/image_raw", 1);
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> sync_pol;
    message_filters::Synchronizer<sync_pol> sync(sync_pol(10), left_sub,right_sub);
    sync.registerCallback(boost::bind(&ImageGrabber::GrabStereo,&igb,_1,_2));


    //先写死再说
    igb.stereo_pub_pose = nh.advertise<geometry_msgs::PoseStamped>("/orbslam3/vision_pose/pose", 10);
    //igb.MapPoints_pub = nh.advertise<std_msgs::Float32MultiArray>("/orbslam3/mappoints", 10);

    ros::spin();

    // Stop all threads
    SLAM.Shutdown();

    // Save camera trajectory
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory_TUM_Format.txt");
    SLAM.SaveTrajectoryTUM("FrameTrajectory_TUM_Format.txt");
    SLAM.SaveTrajectoryKITTI("FrameTrajectory_KITTI_Format.txt");

    ros::shutdown();

    return 0;
}

void ImageGrabber::GrabStereo(const sensor_msgs::ImageConstPtr& msgLeft,const sensor_msgs::ImageConstPtr& msgRight)
{
    // Copy the ros image message to cv::Mat.
    cv_bridge::CvImageConstPtr cv_ptrLeft;
    try
    {
        cv_ptrLeft = cv_bridge::toCvShare(msgLeft);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    cv_bridge::CvImageConstPtr cv_ptrRight;
    try
    {
        cv_ptrRight = cv_bridge::toCvShare(msgRight);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    Sophus::SE3f Tcw;

    if(do_rectify)
    {
        cv::Mat imLeft, imRight;
        cv::remap(cv_ptrLeft->image,imLeft,M1l,M2l,cv::INTER_LINEAR);
        cv::remap(cv_ptrRight->image,imRight,M1r,M2r,cv::INTER_LINEAR);
        Tcw = mpSLAM->TrackStereo(imLeft,imRight,cv_ptrLeft->header.stamp.toSec());
    }
    else
    {
        Tcw = mpSLAM->TrackStereo(cv_ptrLeft->image,cv_ptrRight->image,cv_ptrLeft->header.stamp.toSec());
    }
    
    if(!Tcw.matrix().isZero(0))
    {
        // 发布位姿（修正 ORB-SLAM -> ROS/Gazebo 坐标系）
        geometry_msgs::PoseStamped pose_stereo;
        pose_stereo.header = cv_ptrLeft->header;
        pose_stereo.header.frame_id = "map";

        // --- 从 Sophus Tcw 得到 Rwc (camera->world) 和 twc (camera position in world) ---
        Eigen::Matrix3f Rcw = Tcw.rotationMatrix();      // Tcw.rotationMatrix() : R_c_w (camera wrt world)
        Eigen::Vector3f tcw = Tcw.translation();         // t_c_w
        Eigen::Matrix3f Rwc_orb = Rcw.transpose();       // R_w_c (world -> camera)'s transpose = camera->world
        Eigen::Vector3f twc_orb = -Rwc_orb * tcw;        // camera position in world (world coords), in ORB/OpenCV axes

        // --- 定义从 ORB/OpenCV 相机坐标系 到 ROS/Gazebo 坐标系 的变换矩阵 P ---
        // ORB/OpenCV: x = right, y = down,  z = forward
        // Want (ROS/Gazebo convention you use): x = forward, y = right/left (depends), z = up
        // This P maps vectors expressed in ORB (camera world coords) to ROS world coords:
        Eigen::Matrix3f P;
        P << 0,  0,  1,   // new_x = z_orb
            -1,  0,  0,   // new_y = -x_orb
             0, -1,  0;   // new_z = -y_orb

        // --- 应用坐标轴重映射到旋转与位移（change of basis: R' = P * R * P^T; t' = P * t） ---
        Eigen::Matrix3f Rwc_ros = P * Rwc_orb * P.transpose();
        Eigen::Vector3f twc_ros = P * twc_orb;

        // --- 初始帧对齐：把第一帧作为 map 原点，避免 ORB-SLAM 初始化朝向/位置偏移影响 ---
        static bool first_frame = true;
        static Eigen::Matrix3f R_init = Eigen::Matrix3f::Identity();
        static Eigen::Vector3f t_init = Eigen::Vector3f::Zero();
        if (first_frame) {
            R_init = Rwc_ros;
            t_init = twc_ros;
            first_frame = false;
        }
        // 将当前 pose 转为相对于第一帧的 pose（如果你不想做初始对齐，可以注释下面两行）
        Eigen::Matrix3f R_rel = R_init.transpose() * Rwc_ros;
        Eigen::Vector3f t_rel = R_init.transpose() * (twc_ros - t_init);

        // --- 5) 发布（把 R_rel/t_rel 转为四元数并发布） ---
        Eigen::Quaternionf q_rel(R_rel);
        pose_stereo.pose.position.x = t_rel[0];
        pose_stereo.pose.position.y = t_rel[1];
        pose_stereo.pose.position.z = t_rel[2];
        pose_stereo.pose.orientation.x = q_rel.x();
        pose_stereo.pose.orientation.y = q_rel.y();
        pose_stereo.pose.orientation.z = q_rel.z();
        pose_stereo.pose.orientation.w = q_rel.w();

        stereo_pub_pose.publish(pose_stereo);
    }

}


