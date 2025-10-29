/**
 * @file keyframe_pub_node.cpp
 */
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/UInt8MultiArray.h>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/calib3d.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>

class KeyframePublisher{
    public:
    KeyframePublisher(ros::NodeHandle& nh)
        : it_(nh)
    {
        // 发布 3D 点和 descriptors
        pub_points_ = nh.advertise<std_msgs::Float32MultiArray>("/iris_0/keyframe_points", 1);
        pub_desc_   = nh.advertise<std_msgs::UInt8MultiArray>("/iris_0/keyframe_descriptors", 1);
        pub_mappoints_ = nh.advertise<sensor_msgs::PointCloud2>("/iris_0/mappoints", 1);
        // 订阅左右图像
        sub_left_.subscribe(nh, "/iris_0/stereo_camera/left/image_raw", 1);
        sub_right_.subscribe(nh, "/iris_0/stereo_camera/right/image_raw", 1);

        // create StereoSGBM once and reuse
        int minDisparity = 0;
        int numDisparities = 128; // must be multiple of 16
        int blockSize = 5;
        sgbm_ = cv::StereoSGBM::create(minDisparity, numDisparities, blockSize);
        sgbm_->setP1(8 * 3 * blockSize * blockSize);
        sgbm_->setP2(32 * 3 * blockSize * blockSize);
        sgbm_->setPreFilterCap(63);
        sgbm_->setMode(cv::StereoSGBM::MODE_SGBM);

        // use ApproximateTimeSynchronizer for robustness
        typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
        syncApprox_.reset(new message_filters::Synchronizer<SyncPolicy>(SyncPolicy(10), sub_left_, sub_right_));
        syncApprox_->registerCallback(boost::bind(&KeyframePublisher::stereoCallback, this, _1, _2));

        orb_ = cv::ORB::create(500); // ORB 最大500个关键点
        // 相机参数（示意，实际从yaml加载或ROS参数）
        fx_ = 376.0f; fy_ = 376.0f; cx_ = 375.87198639f; cy_ = 240.0f;
        baseline_ = 0.12f; // 
    }

private:
    image_transport::ImageTransport it_;
    message_filters::Subscriber<sensor_msgs::Image> sub_left_, sub_right_;
    std::shared_ptr<message_filters::TimeSynchronizer<sensor_msgs::Image, sensor_msgs::Image>> sync_;

    ros::Publisher pub_points_;
    ros::Publisher pub_desc_;
    ros::Publisher pub_mappoints_;

    cv::Ptr<cv::ORB> orb_;
    float fx_, fy_, cx_, cy_, baseline_;
    cv::Ptr<cv::StereoSGBM> sgbm_;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image>>> syncApprox_;
    void stereoCallback(const sensor_msgs::ImageConstPtr& left_msg,
                        const sensor_msgs::ImageConstPtr& right_msg)
    {
        cv_bridge::CvImagePtr cv_left, cv_right;
        try {
            cv_left = cv_bridge::toCvCopy(left_msg, "bgr8");
            cv_right = cv_bridge::toCvCopy(right_msg, "bgr8");
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat grayL, grayR;
        cv::cvtColor(cv_left->image, grayL, cv::COLOR_BGR2GRAY);
        cv::cvtColor(cv_right->image, grayR, cv::COLOR_BGR2GRAY);

        // 1. 生成 disparity
        cv::Mat disp16, disp;
        sgbm_->compute(grayL, grayR, disp16);
        disp16.convertTo(disp, CV_32F, 1.0 / 16.0);

        int rows = disp.rows;
        int cols = disp.cols;

        // 2. 构造稠密 PCL 点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl_cloud->reserve(rows * cols);

        for (int v = 0; v < rows; ++v) {
            for (int u = 0; u < cols; ++u) {
                float d = disp.at<float>(v, u);
                if (d <= 0.0f || !std::isfinite(d))
                    continue;

                float Z_cam = fx_ * baseline_ / d;
                float X_cam = (u - cx_) * Z_cam / fx_;
                float Y_cam = (v - cy_) * Z_cam / fy_;

                float X = Z_cam;    // 前
                float Y = -X_cam;   // 左
                float Z = -Y_cam;   // 上
                pcl_cloud->push_back(pcl::PointXYZ(X, Y, Z));
            }
        }

        // 3. VoxelGrid 下采样
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(pcl_cloud);
        voxel.setLeafSize(0.05f, 0.05f, 0.05f); // 10cm 栅格
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_voxel(new pcl::PointCloud<pcl::PointXYZ>);
        voxel.filter(*cloud_voxel);

        // 4. 去除离群点
        pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
        sor.setInputCloud(cloud_voxel);
        sor.setMeanK(50);
        sor.setStddevMulThresh(1.0);
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
        sor.filter(*cloud_filtered);

        // 5. 转回 PointCloud2 并发布
        sensor_msgs::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud_filtered, cloud_msg);
        cloud_msg.header.stamp = ros::Time::now();
        cloud_msg.header.frame_id = "iris_0/stereo_camera_frame";
        pub_mappoints_.publish(cloud_msg);

        ROS_INFO("Published filtered cloud with %zu points.", cloud_filtered->size());
    }

    // void stereoCallback(const sensor_msgs::ImageConstPtr& left_msg,
    //                     const sensor_msgs::ImageConstPtr& right_msg)
    // {
    //     cv_bridge::CvImagePtr cv_left, cv_right;
    //     try {
    //         cv_left = cv_bridge::toCvCopy(left_msg, "bgr8");
    //         cv_right = cv_bridge::toCvCopy(right_msg, "bgr8");
    //     } catch (cv_bridge::Exception& e) {
    //         ROS_ERROR("cv_bridge exception: %s", e.what());
    //         return;
    //     }

    //     cv::Mat img_left = cv_left->image;
    //     cv::Mat img_right = cv_right->image;

    //     // 灰度图
    //     cv::Mat grayL, grayR;
    //     cv::cvtColor(img_left, grayL, cv::COLOR_BGR2GRAY);
    //     cv::cvtColor(img_right, grayR, cv::COLOR_BGR2GRAY);

    //     // StereoSGBM
    //     cv::Mat disp16, disp;
    //     sgbm_->compute(grayL, grayR, disp16);
    //     disp16.convertTo(disp, CV_32F, 1.0 / 16.0);

    //     // 生成 PointCloud2
    //     int rows = disp.rows;
    //     int cols = disp.cols;
    //     int total_pts = rows * cols;

    //     sensor_msgs::PointCloud2 cloud_msg;
    //     cloud_msg.header.stamp = ros::Time::now();
    //     cloud_msg.header.frame_id = "iris_0/stereo_camera_frame";
    //     cloud_msg.height = 1;
    //     cloud_msg.width = total_pts;
    //     cloud_msg.is_dense = false;

    //     sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    //     modifier.setPointCloud2FieldsByString(1, "xyz");
    //     modifier.resize(total_pts);

    //     sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    //     sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    //     sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");

    //     for (int v = 0; v < rows; ++v) {
    //         for (int u = 0; u < cols; ++u, ++iter_x, ++iter_y, ++iter_z) {
    //             float d = disp.at<float>(v, u);
    //             if (d <= 0.0f || !std::isfinite(d)) {
    //                 *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
    //                 continue;
    //             }

    //             float Z = fx_ * baseline_ / d;
    //             float X = (u - cx_) * Z / fx_;
    //             float Y = (v - cy_) * Z / fy_;

    //             *iter_x = X;  // 正确顺序
    //             *iter_y = Y;
    //             *iter_z = Z;
    //         }
    //     }

    //     pub_mappoints_.publish(cloud_msg);
    // }
};


int main(int argc, char** argv)
{
    ros::init(argc, argv, "key_frame_pub_node");
    ros::NodeHandle nh;
    KeyframePublisher kf_pub(nh);
    
    ROS_INFO("keyframe_pub_node started.");

    ros::spin();
    return 0;
}