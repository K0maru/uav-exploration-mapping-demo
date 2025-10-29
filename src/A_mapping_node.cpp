#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

class ORB2Octomap {
    public:
        ORB2Octomap(ros::NodeHandle& nh){
            pointcloud2_sub_ = nh.subscribe("/iris_0/mappoints", 1, &ORB2Octomap::pointcloud2Callback, this);
            octomap_pub_ = nh.advertise<octomap_msgs::Octomap>("/iris_0/octomap", 1);
        }
        ros::Publisher octomap_pub_;
    private:
        ros::Subscriber pointcloud2_sub_;
        
        void pointcloud2Callback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
            {
                // 转 PCL 点云
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::fromROSMsg(*cloud_msg, *cloud);

                // 下采样点云
                pcl::VoxelGrid<pcl::PointXYZ> voxel;
                voxel.setLeafSize(0.1f, 0.1f, 0.1f); // 可调
                voxel.setInputCloud(cloud);
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
                voxel.filter(*cloud_filtered);

                // 创建 OctoMap
                double resolution = 0.1;
                octomap::OcTree tree(resolution);

                for (auto& pt : cloud_filtered->points)
                {
                    tree.updateNode(octomap::point3d(pt.x, pt.y, pt.z), true);
                }
                tree.updateInnerOccupancy();

                // 发布 OctoMap ROS 消息
                octomap_msgs::Octomap octo_msg;
                octomap_msgs::fullMapToMsg(tree, octo_msg);
                octo_msg.header.frame_id = "/iris_0/stereo_camera_frame";
                octo_msg.header.stamp = ros::Time::now();
                octomap_pub_.publish(octo_msg);

                ROS_INFO("Published OctoMap with %zu points", cloud_filtered->size());
            }

};

int main(int argc,char **argv){
    ros::init(argc, argv, "a_mapping");
    ros::NodeHandle nh;
    ORB2Octomap orb2octomap(nh);
    ros::Rate rate(10);
    ROS_INFO("A UAV mapping node started.");
    rate.sleep();
    ros::spin();
    return 0;
}