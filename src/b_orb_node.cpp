/**
 * @file b_orb_node.cpp
 * @author k0maru3
 * 
 * @brief A simple ROS node that initializes and spins.
 */

#include<ros/ros.h>
#include<image_transport/image_transport.h>
#include<image_transport/publisher.h>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/features2d.hpp>
#include<sensor_msgs/Image.h>
#include<std_msgs/Float32MultiArray.h>
#include<std_msgs/UInt8MultiArray.h>

class B_ORB{
    public:
        B_ORB(ros::NodeHandle& nh) : it_(nh) {
            image_sub_ = it_.subscribe("/iris_1/stereo_camera/left/image_raw", 1, &B_ORB::imageCallback, this);
            image_pub_ = it_.advertise("/iris_1/stereo_camera/orb_image", 1);

            points_pub_ = nh.advertise<std_msgs::Float32MultiArray>("/iris_1/keyframe_points", 1);
            desc_pub_   = nh.advertise<std_msgs::UInt8MultiArray>("/iris_1/keyframe_descriptors", 1);

            orb_ = cv::ORB::create(1000); // 初始化 ORB 检测器，最多检测500个关键点
        }
    private:
        image_transport::ImageTransport it_;
        image_transport::Subscriber image_sub_;
        image_transport::Publisher image_pub_;

        ros::Publisher points_pub_;
        ros::Publisher desc_pub_;

        cv::Ptr<cv::ORB> orb_;
        void imageCallback(const sensor_msgs::ImageConstPtr& msg);

};

void B_ORB::imageCallback(const sensor_msgs::ImageConstPtr& msg){
    //cv::Mat img = cv_bridge::toCvCopy(msg, "bgr8")->image;
    cv::Mat img;
    cv_bridge::CvImagePtr cv_ptr;
    try{
        cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    }catch(cv_bridge::Exception& e){
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }
    img = cv_ptr->image;
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    orb_->detectAndCompute(img, cv::noArray(), keypoints, descriptors);

    //std_msgs::Float32MultiArray msg_kp;
    
    std_msgs::UInt8MultiArray msg_desc;
    if(!descriptors.empty() && descriptors.isContinuous()){
        // prepend rows and cols as 4-byte little-endian uint32
        uint32_t rows = static_cast<uint32_t>(descriptors.rows);
        uint32_t cols = static_cast<uint32_t>(descriptors.cols);
        // push rows, cols (as bytes)
        uint8_t* p_rows = reinterpret_cast<uint8_t*>(&rows);
        uint8_t* p_cols = reinterpret_cast<uint8_t*>(&cols);
        msg_desc.data.insert(msg_desc.data.end(), p_rows, p_rows + sizeof(rows));
        msg_desc.data.insert(msg_desc.data.end(), p_cols, p_cols + sizeof(cols));
        // then push raw descriptor bytes
        msg_desc.data.insert(msg_desc.data.end(), descriptors.data, descriptors.data + descriptors.total()*descriptors.elemSize());
    } else {
        ROS_WARN("No descriptors extracted.");
    }
    desc_pub_.publish(msg_desc);
    
    std_msgs::Float32MultiArray msg_pts;
    for(const auto& kp : keypoints){
        msg_pts.data.push_back(kp.pt.x);
        msg_pts.data.push_back(kp.pt.y);
    }
    points_pub_.publish(msg_pts);
    
    cv::Mat img_with_keypoints;
    cv::drawKeypoints(img, keypoints, img_with_keypoints, cv::Scalar(0,255,0));

    cv_bridge::CvImage out_msg;
    out_msg.header = msg->header;
    out_msg.encoding = "bgr8";
    out_msg.image = img_with_keypoints;
    image_pub_.publish(out_msg.toImageMsg());
    //ROS_INFO("Published ORB keypoints image with %lu keypoints.", keypoints.size());
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "b_orb_node");
    ros::NodeHandle nh;
    B_ORB b_orb(nh);
    ROS_INFO("b_orb_node started.");

    ros::spin();
    return 0;
}