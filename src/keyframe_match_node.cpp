/**
 * @file keyframe_match_node.cpp
 * @brief B UAV subscribes A UAV keyframe (3D + descriptors) and matches with its own ORB keypoints
 */

#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/UInt8MultiArray.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <geometry_msgs/PoseStamped.h>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include <eigen3/Eigen/Dense>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

class KeyframeMatcher
{
public:
    KeyframeMatcher(ros::NodeHandle& nh)
    {
        // 订阅 B 机 keyframe
        //image_sub_ = it_.subscribe("/iris_1/stereo_camera/left/image_raw", 1, &KeyframeMatcher::imageCallback, this);
        points_B_sub_ = nh.subscribe("/iris_1/keyframe_points", 1, &KeyframeMatcher::pointsCallback_B, this);
        desc_B_sub_   = nh.subscribe("/iris_1/keyframe_descriptors", 1, &KeyframeMatcher::descCallback_B, this);
        // 订阅 A 机 keyframe
        points_A_sub_ = nh.subscribe("/iris_0/keyframe_points", 1, &KeyframeMatcher::pointsCallback_A, this);
        desc_A_sub_   = nh.subscribe("/iris_0/keyframe_descriptors", 1, &KeyframeMatcher::descCallback_A, this);
        
        map_points_sub_ = nh.subscribe("/iris_0/mappoints", 1, &KeyframeMatcher::mapPointsCallback, this);
        vision_pose_A_sub_ = nh.subscribe("/iris_0/mavros_iris_0/vision_pose/pose", 1, &KeyframeMatcher::visionPoseCallback, this);

        relative_pose_B_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/iris_1/mavros_iris_1/relative_pose/pose", 1);
        pose_A_in_B_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/iris_1/mavros_iris_1/A_in_B_pose/pose", 1);

        T_A_in_map = Eigen::Matrix4d::Identity();
        //orb_ = cv::ORB::create(500);
    }
    std::vector<cv::DMatch> matches;
    cv::Mat descriptorsB_;
    cv::Mat descriptorsA_;
    std::vector<cv::KeyPoint> keypointsB_;
    std::vector<cv::KeyPoint> keypointsA_;
    std::vector<cv::Point3f> mappoints_;
    std::vector<cv::Point3f> pts3d;
    std::vector<cv::Point2f> pts2d;
    cv::Mat cameraMatrix = (cv::Mat_<double>(3,3) << 376.0, 0, 375.87198639,
                                                  0, 376.0, 240.0,
                                                  0,  0,  1);
    cv::Mat distCoeffs = (cv::Mat_<double>(1,5) << 0, 0, 0, 0, 0);
    cv::Mat rvec, tvec; // 输出旋转向量和平移向量
    Eigen::Matrix4d T_A_in_map;
    ros::Publisher relative_pose_B_pub_;
    ros::Publisher pose_A_in_B_pub_;

    bool new_keyframeA = false;
    bool new_keyframeB = false;
    bool new_keypointsA = false;
    bool new_keypointsB = false;

    ros::Time last_desc_A_time, last_desc_B_time;
private:
    //image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    ros::Subscriber desc_A_sub_,points_A_sub_;
    ros::Subscriber desc_B_sub_,points_B_sub_;
    ros::Subscriber map_points_sub_;
    ros::Subscriber vision_pose_A_sub_;

    void pointsCallback_A(const std_msgs::Float32MultiArray::ConstPtr& msg)
    {
        keypointsA_.clear();
        for (size_t i = 0; i < msg->data.size(); i += 2)
        {
            keypointsA_.emplace_back(cv::Point2f(msg->data[i], msg->data[i+1]), 1.0f);
        }
        new_keypointsA = true;
    }

    void descCallback_A(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        // descriptors 每行 32 byte (ORB 默认)
        descriptorsA_.release();
        size_t num_desc = msg->data.size() / 32;
        descriptorsA_ = cv::Mat(num_desc, 32, CV_8U);
        memcpy(descriptorsA_.data, msg->data.data(), msg->data.size());
        new_keyframeA = true;
        last_desc_A_time = ros::Time::now();
    }

    void pointsCallback_B(const std_msgs::Float32MultiArray::ConstPtr& msg)
    {
        keypointsB_.clear();
        for (size_t i = 0; i < msg->data.size(); i += 2)
        {
            keypointsB_.emplace_back(cv::Point2f(msg->data[i], msg->data[i+1]), 1.0f);
        }
        new_keypointsB = true;

    }

    void descCallback_B(const std_msgs::UInt8MultiArray::ConstPtr& msg)
    {
        // descriptors 每行 32 byte (ORB 默认)
        descriptorsB_.release();
        size_t num_desc = msg->data.size() / 32;
        descriptorsB_ = cv::Mat(num_desc, 32, CV_8U);
        memcpy(descriptorsB_.data, msg->data.data(), msg->data.size());
        new_keyframeB = true;
        last_desc_B_time = ros::Time::now();
    }
    

    void mapPointsCallback(const sensor_msgs::PointCloud2::ConstPtr& msg)
    {
        // 每次替换为最新的 mappoints（避免无限累加）
        mappoints_.clear();
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
        {
            float X = *iter_x;
            float Y = *iter_y;
            float Z = *iter_z;
            if (!std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(Z)) continue;
            mappoints_.emplace_back(X, Y, Z);
        }
        if (mappoints_.size() > 200) {
            mappoints_.erase(mappoints_.begin() + 200, mappoints_.end());
        }
    }
    void visionPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
         //T_A_in_map = Eigen::Matrix4d::Identity();

        // 旋转四元数 → 旋转矩阵
        tf2::Quaternion qA(msg->pose.orientation.x,
                        msg->pose.orientation.y,
                        msg->pose.orientation.z,
                        msg->pose.orientation.w);
        tf2::Matrix3x3 m(qA);
        for(int i=0;i<3;i++)
            for(int j=0;j<3;j++)
                T_A_in_map(i,j) = m[i][j];

        // 平移
        T_A_in_map(0,3) = msg->pose.position.x;
        T_A_in_map(1,3) = msg->pose.position.y;
        T_A_in_map(2,3) = msg->pose.position.z;
        

        // ROS_INFO("A UAV vision pose: [%.2f, %.2f, %.2f]", 
        //          msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "b_keyframe_match_node");
    ros::Time::init();
    ros::Rate rate(10);
    ros::NodeHandle nh;
    KeyframeMatcher keyframe_matcher(nh);

    // params (可根据需要调)
    const int MIN_MATCHES_FOR_PNP = 10;        // 要求的最小 3D-2D 对数（用于尝试 PnP）
    const int MIN_INLIERS = 6;                 // 最小内点数
    const double MIN_INLIER_RATIO = 0.2;       // 最小内点比例
    const double REPROJ_THRESHOLD = 9.0;       // solvePnPRansac 重投影阈值 (像素)
    const double MAX_TRANSLATION_JUMP = 20;   // m，跳变判定阈值
    const double MAX_ROTATION_JUMP_DEG = 60.0; // deg，跳变判定阈值
    const double SMOOTH_ALPHA = 1;          // 平滑系数 (0..1)
    const int MAX_CONSECUTIVE_FAIL = 8;        // 连续失败多少帧后冻结发布
    const float ratio_thresh = 0.75f; // Lowe ratio（可调）
    // 持久态量（置于 main 作用域）
    bool have_last_pose_0 = false;
    bool have_last_pose_1 = false;
    geometry_msgs::PoseStamped last_published_pose_for_map;
    geometry_msgs::PoseStamped last_published_pose_A_in_B;
    Eigen::Vector3d smoothed_t(0,0,0);
    Eigen::Quaterniond smoothed_q(1,0,0,0);
    Eigen::Vector3d smoothed_t_A_in_B(0,0,0);
    Eigen::Quaterniond smoothed_q_A_in_B(1,0,0,0);
    int consecutive_fail = 0;

    ROS_INFO("B UAV keyframe matcher started.");
    while (ros::ok()) {
        // 如果 AB 机 keyframe 已收到
        ros::spinOnce();
        // --- PARAMETERS you can tune ---

        // 1) Matching: use knn + ratio test (less strict than crossCheck=true)
        keyframe_matcher.matches.clear();
        keyframe_matcher.pts2d.clear();
        keyframe_matcher.pts3d.clear();

                // -- 0) 只有在同时收到 A/B 的 descriptors（新的 keyframe）时做匹配（一次）
        if(keyframe_matcher.new_keyframeA && keyframe_matcher.new_keyframeB){
            keyframe_matcher.new_keyframeA = false;
            keyframe_matcher.new_keyframeB = false;
            if (fabs((keyframe_matcher.last_desc_A_time - keyframe_matcher.last_desc_B_time).toSec()) > 0.1) {
                ROS_WARN_THROTTLE(5.0, "Descriptors A/B time difference too large: %.3f s", 
                                  (keyframe_matcher.last_desc_A_time - keyframe_matcher.last_desc_B_time).toSec());
                continue; // 暂停这一帧
            }   
            // 匹配准备
            keyframe_matcher.matches.clear();

            if(!keyframe_matcher.descriptorsB_.empty() && !keyframe_matcher.descriptorsA_.empty()){
                try {
                    cv::BFMatcher matcher(cv::NORM_HAMMING);
                    std::vector<std::vector<cv::DMatch>> knn_matches;
                    matcher.knnMatch(keyframe_matcher.descriptorsB_, keyframe_matcher.descriptorsA_, knn_matches, 2);

                    int good_matches = 0;
                    for (const auto &km : knn_matches) {
                        if (km.size() < 2) continue;
                        const cv::DMatch &m0 = km[0];
                        const cv::DMatch &m1 = km[1];
                        if (m0.distance < ratio_thresh * m1.distance) {
                            keyframe_matcher.matches.push_back(m0);
                            good_matches++;
                        }
                    }
                    ROS_INFO("KNN+Ratio good matches: %d / %d", good_matches, (int)knn_matches.size());
                    ROS_INFO("KNN+Ratio matched: %lu", keyframe_matcher.matches.size());
                } catch (const cv::Exception &e) {
                    ROS_ERROR("BFMatcher exception: %s", e.what());
                    keyframe_matcher.matches.clear();
                }
            } else {
                ROS_WARN_THROTTLE(5.0, "Descriptors empty for matching.");
            }
        }
                // -- 1) 当同时收到 A/B 的 keypoints（2D）并且已有 matches 时，构建 3D-2D 对并尝试 PnP
        if(keyframe_matcher.new_keypointsA && keyframe_matcher.new_keypointsB){
            // 清理 keypoints 标志
            keyframe_matcher.new_keypointsA = false;
            keyframe_matcher.new_keypointsB = false;

            // 清 pts 列表以免累加历史
            keyframe_matcher.pts3d.clear();
            keyframe_matcher.pts2d.clear();

            // 构建对应点（跳过非法索引与 NaN)
            for (const auto &m : keyframe_matcher.matches) {
                //ROS_INFO("Match: B_idx=%d -> A_idx=%d", m.queryIdx, m.trainIdx);
                int idx_A = m.trainIdx; // A descriptor/keypoint index
                int idx_B = m.queryIdx; // B descriptor/keypoint index
                if (idx_A < 0 || idx_A >= (int)keyframe_matcher.mappoints_.size()) continue;
                if (idx_B < 0 || idx_B >= (int)keyframe_matcher.keypointsB_.size()) continue;

                const cv::Point3f &P3 = keyframe_matcher.mappoints_[idx_A];
                const cv::Point2f &p2 = keyframe_matcher.keypointsB_[idx_B].pt;

                if (!std::isfinite(P3.x) || !std::isfinite(P3.y) || !std::isfinite(P3.z)) continue;
                if (std::abs(P3.z) < 1e-6) continue;
                if (!std::isfinite(p2.x) || !std::isfinite(p2.y)) continue;
                keyframe_matcher.pts3d.push_back(P3);
                keyframe_matcher.pts2d.push_back(p2);
                // ROS_INFO("3D: %.2f %.2f %.2f -> 2D: %.2f %.2f", 
                //     P3.x, P3.y, P3.z,
                //     p2.x, p2.y);
            }

            size_t n3 = keyframe_matcher.pts3d.size();
            if (n3 < (size_t)MIN_MATCHES_FOR_PNP) {
                ROS_WARN_THROTTLE(5.0, "Not enough valid 3D-2D correspondences for PnP: %lu (need %d)", n3, MIN_MATCHES_FOR_PNP);
                // 增加失败计数并跳过本帧估计
                consecutive_fail++;
            } else {
                // 运行 PnP（带 inliers 输出）
                cv::Mat inliers;
                bool success = false;
                try {
                    success = cv::solvePnPRansac(
                        keyframe_matcher.pts3d,
                        keyframe_matcher.pts2d,
                        keyframe_matcher.cameraMatrix,
                        keyframe_matcher.distCoeffs,
                        keyframe_matcher.rvec,
                        keyframe_matcher.tvec,
                        false,
                        100,
                        REPROJ_THRESHOLD,
                        0.99,
                        inliers,
                        cv::SOLVEPNP_ITERATIVE
                    );
                } catch (const cv::Exception &e) {
                    ROS_ERROR("solvePnPRansac exception: %s", e.what());
                    success = false;
                }

                if (!success) {
                    ROS_WARN_THROTTLE(5.0, "solvePnPRansac failed.");
                    keyframe_matcher.matches.clear();
                    keyframe_matcher.pts3d.clear();
                    keyframe_matcher.pts2d.clear();
                    consecutive_fail++;
                } else {
                    int inlier_count = inliers.empty() ? 0 : inliers.rows;
                    double inlier_ratio = (double)inlier_count / (double)n3;
                    //ROS_INFO("PnP inliers=%d/%lu (ratio=%.2f)", inlier_count, n3, inlier_ratio);

                    // 质量检查
                    if (inlier_count < MIN_INLIERS || inlier_ratio < MIN_INLIER_RATIO) {
                        ROS_WARN("PnP rejected: inliers(%d) < %d or ratio < %.2f", inlier_count, MIN_INLIERS, MIN_INLIER_RATIO);
                        keyframe_matcher.matches.clear();
                        keyframe_matcher.pts3d.clear();
                        keyframe_matcher.pts2d.clear();
                        consecutive_fail++;
                    } else {
                        // 转换为 Eigen pose（T_B_in_map）
                        cv::Mat R_for_map;
                        cv::Rodrigues(keyframe_matcher.rvec, R_for_map);
                        Eigen::Matrix4d T_B_in_A_for_map = Eigen::Matrix4d::Identity();
                        ROS_INFO("PnP tvec: x=%.3f y=%.3f z=%.3f",
                            keyframe_matcher.tvec.at<double>(0),
                            keyframe_matcher.tvec.at<double>(1),
                            keyframe_matcher.tvec.at<double>(2));
                        for (int i = 0; i < 3; ++i)
                            for (int j = 0; j < 3; ++j)
                                T_B_in_A_for_map(i, j) = R_for_map.at<double>(i, j);
                        T_B_in_A_for_map(0,3) = keyframe_matcher.tvec.at<double>(0);
                        T_B_in_A_for_map(1,3) = keyframe_matcher.tvec.at<double>(1);
                        T_B_in_A_for_map(2,3) = keyframe_matcher.tvec.at<double>(2);
                        
                        Eigen::Matrix4d T_B_in_map = keyframe_matcher.T_A_in_map * T_B_in_A_for_map;
                        Eigen::Vector3d trans_B_in_map(T_B_in_map(0,3), T_B_in_map(1,3), T_B_in_map(2,3));
                        Eigen::Matrix3d R_B_in_map = T_B_in_map.block<3,3>(0,0);
                        Eigen::Quaterniond q_B_in_map(R_B_in_map);

                        // 跳变检测
                        bool accept_relative_pose_B = true;
                        if (have_last_pose_0) {
                            Eigen::Vector3d last_t(last_published_pose_for_map.pose.position.x,
                                                   last_published_pose_for_map.pose.position.y,
                                                   last_published_pose_for_map.pose.position.z);
                            double dist = (trans_B_in_map - last_t).norm();
                            double cosd = std::abs(smoothed_q.dot(q_B_in_map));
                            cosd = std::min(1.0, std::max(0.0, cosd));
                            double angle_deg = 2.0 * std::acos(cosd) * 180.0 / M_PI; // approx
                            if (dist > MAX_TRANSLATION_JUMP || angle_deg > MAX_ROTATION_JUMP_DEG) {
                                ROS_WARN("Pose jump detected: dist=%.2f m angle=%.1f deg -> reject", dist, angle_deg);
                                accept_relative_pose_B = false;
                            }
                        }

                        if (!accept_relative_pose_B) {
                            consecutive_fail++;
                        } else {
                            // 平滑：EMA translation + slerp rotation
                            if (!have_last_pose_0) {
                                smoothed_t = trans_B_in_map;
                                smoothed_q = q_B_in_map;
                            } else {
                                smoothed_t = SMOOTH_ALPHA * trans_B_in_map + (1.0 - SMOOTH_ALPHA) * smoothed_t;
                                smoothed_q = smoothed_q.slerp(SMOOTH_ALPHA, q_B_in_map);
                                smoothed_q.normalize();
                            }

                            geometry_msgs::PoseStamped poseB;
                            poseB.header.stamp = ros::Time::now();
                            poseB.header.frame_id = "map";
                            poseB.pose.position.x = smoothed_t.x();
                            poseB.pose.position.y = smoothed_t.y();
                            poseB.pose.position.z = smoothed_t.z();
                            poseB.pose.orientation.x = smoothed_q.x();
                            poseB.pose.orientation.y = smoothed_q.y();
                            poseB.pose.orientation.z = smoothed_q.z();
                            poseB.pose.orientation.w = smoothed_q.w();

                            keyframe_matcher.relative_pose_B_pub_.publish(poseB);
                            last_published_pose_for_map = poseB;
                            have_last_pose_0 = true;
                            consecutive_fail = 0;
                            //ROS_INFO("Published smoothed B pose.");
                        }

                        cv::Mat R;
                        cv::Rodrigues(keyframe_matcher.rvec, R);
                        Eigen::Matrix4d T_B_in_A = Eigen::Matrix4d::Identity();
                        for (int i = 0; i < 3; ++i)
                            for (int j = 0; j < 3; ++j)
                                T_B_in_A(i, j) = R.at<double>(i, j);
                        T_B_in_A(0,3) = keyframe_matcher.tvec.at<double>(0);
                        T_B_in_A(1,3) = keyframe_matcher.tvec.at<double>(1);
                        T_B_in_A(2,3) = keyframe_matcher.tvec.at<double>(2);
                        ROS_INFO("T_B_in_A translation: %.2f %.2f %.2f", 
                                keyframe_matcher.tvec.at<double>(0), 
                                keyframe_matcher.tvec.at<double>(1), 
                                keyframe_matcher.tvec.at<double>(2));

                        Eigen::Matrix4d T_A_in_B = T_B_in_A.inverse();
                        //Eigen::Matrix4d T_B_in_map = keyframe_matcher.T_A_in_map * T_B_in_A;
                        Eigen::Vector3d trans(T_A_in_B(0,3), T_A_in_B(1,3), T_A_in_B(2,3));
                        Eigen::Matrix3d R_B = T_A_in_B.block<3,3>(0,0);
                        Eigen::Quaterniond q_B(R_B);

                        // 跳变检测
                        bool accept = true;
                        if (have_last_pose_1) {
                            Eigen::Vector3d last_t(last_published_pose_A_in_B.pose.position.x,
                                                   last_published_pose_A_in_B.pose.position.y,
                                                   last_published_pose_A_in_B.pose.position.z);
                            double dist = (trans - last_t).norm();
                            double cosd = std::abs(smoothed_q_A_in_B.dot(q_B));
                            cosd = std::min(1.0, std::max(0.0, cosd));
                            double angle_deg = 2.0 * std::acos(cosd) * 180.0 / M_PI; // approx
                            if (dist > MAX_TRANSLATION_JUMP || angle_deg > MAX_ROTATION_JUMP_DEG) {
                                ROS_WARN("Pose jump detected: dist=%.2f m angle=%.1f deg -> reject", dist, angle_deg);
                                accept = false;
                            }
                        }

                        if (!accept) {
                            consecutive_fail++;
                        } else {
                            // 平滑：EMA translation + slerp rotation
                            if (!have_last_pose_1) {
                                smoothed_t_A_in_B = trans;
                                smoothed_q_A_in_B = q_B;
                            } else {
                                smoothed_t_A_in_B = SMOOTH_ALPHA * trans + (1.0 - SMOOTH_ALPHA) * smoothed_t_A_in_B;
                                smoothed_q_A_in_B = smoothed_q_A_in_B.slerp(SMOOTH_ALPHA, q_B);
                                smoothed_q_A_in_B.normalize();
                            }

                            geometry_msgs::PoseStamped poseB;
                            poseB.header.stamp = ros::Time::now();
                            poseB.header.frame_id = "iris_1/base_link";
                            poseB.pose.position.x = smoothed_t_A_in_B.x();
                            poseB.pose.position.y = smoothed_t_A_in_B.y();
                            poseB.pose.position.z = smoothed_t_A_in_B.z();
                            poseB.pose.orientation.x = smoothed_q_A_in_B.x();
                            poseB.pose.orientation.y = smoothed_q_A_in_B.y();
                            poseB.pose.orientation.z = smoothed_q_A_in_B.z();
                            poseB.pose.orientation.w = smoothed_q_A_in_B.w();

                            //keyframe_matcher.relative_pose_B_pub_.publish(poseB);
                            keyframe_matcher.pose_A_in_B_pub_.publish(poseB);
                            last_published_pose_A_in_B = poseB;
                            have_last_pose_1 = true;
                            consecutive_fail = 0;
                            //ROS_INFO("Published smoothed B pose.");
                            //ROS_INFO("Published smoothed A in B pose.");
                        }
                    }
                }
            }
        }

        // 如果连续失败超过阈值，保持上次发布的 pose（不清空 last_published_pose）
        if (consecutive_fail > MAX_CONSECUTIVE_FAIL) {
            ROS_WARN_THROTTLE(5.0, "Consecutive PnP failures: %d. Holding last published pose.", consecutive_fail);
            // 这里可以考虑额外动作：减小匹配阈值、发警报或请求更多数据
        }
        rate.sleep();
    }
    return 0;
}
