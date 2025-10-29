/**
 * @file exploration_planner_node.cpp
 */
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <octomap/octomap.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <random>
#include <algorithm>
#include <limits>

class Exploration_planning {
    public:
        Exploration_planning(ros::NodeHandle& nh) : nh_(nh){
            octomap_sub_ = nh.subscribe("/octomap_full", 1, &Exploration_planning::octomapCallback, this);
            path_pub_ = nh.advertise<nav_msgs::Path>("/iris_0/exploration_path", 10);
            pose_sub_ = nh.subscribe("/iris_0/mavros_iris_0/local_position/pose", 1,&Exploration_planning::poseCallback, this);
            //pose_sub_ = nh.subscribe("/iris_0/mavros_iris_0/vision_pose/pose", 1,&Exploration_planning::poseCallback, this);
            tree_ = nullptr;
            // 参数
            min_height_ = 0.5;
            bridge_step_ = 0.5;
            publish_gain_margin_ = 5; // 新目标信息增益必须比上次高出该值才立即替换
            last_published_gain_ = -1;
        }
        ros::Publisher path_pub_;
    private:
        ros::Subscriber octomap_sub_;
        ros::Subscriber pose_sub_;
        geometry_msgs::PoseStamped current_pose_;
        octomap::OcTree* tree_;
        ros::NodeHandle nh_;
        // 参数
        double min_height_;
        double bridge_step_;
        int publish_gain_margin_;
        int last_published_gain_;

        void octomapCallback(const octomap_msgs::Octomap::ConstPtr& msg) {
            // 处理 OctoMap 数据的逻辑
            ROS_INFO("Received OctoMap with id: %s", msg->id.c_str());
            octomap::AbstractOcTree* tree = octomap_msgs::fullMsgToMap(*msg);
            if (tree) {
                ROS_INFO("OctoMap resolution: %f", tree->getResolution());
                if(tree_) delete tree_; // 释放内存
                tree_ = dynamic_cast<octomap::OcTree*>(tree);
                explore();
            } else {
                ROS_WARN("Failed to convert OctoMap message to OcTree");
            }
        }

        void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){current_pose_ = *msg;};


        void explore() {
            if(!tree_) {
                ROS_INFO("There is no tree_.\n");
                return;
            }
            ROS_INFO("Frontier extraction start");

            ROS_INFO("Exploration planning using OctoMap with %zu nodes", tree_->size());
            octomap::point3d current_pos(current_pose_.pose.position.x,
                             current_pose_.pose.position.y,
                             current_pose_.pose.position.z);
            std::vector<octomap::point3d> frontiers = extractFrontiers(tree_, current_pos, 10.0);

            //ROS_INFO("Frontier extraction done. size=%zu", frontiers.size());
            if (frontiers.empty())
            {
                ROS_INFO("No frontiers found.");
                return;
            }

            octomap::point3d best_goal;
            int max_gain = -1;
            for (const auto& frontier : frontiers) {
                //int gain = computeInformationGain(frontier);
                int gain = computeInformationGainFast(tree_, frontier);
                if (gain > max_gain) {
                    max_gain = gain;
                    best_goal = frontier;
                }
            }

            ROS_INFO("Best goal at (%f, %f, %f) with gain %d",
                    best_goal.x(), best_goal.y(), best_goal.z(), max_gain);
            // 简单的阈值策略：如果新 gain 不比上次好 enough，则仍然可以发布，但我们可以记录 last_published_gain_
            bool force_publish = (max_gain >= last_published_gain_ + publish_gain_margin_);
            // RRT 规划路径
            
            std::vector<geometry_msgs::PoseStamped> path = planRRT(current_pose_, best_goal);
            
            if (path.empty()) {
                ROS_WARN("RRT failed to find path to goal");
                return;
            }
            // --- 下采样路径，最多保留 max_points 个 ---
            const size_t max_points = 50;
            if(path.size() > max_points){
                std::vector<geometry_msgs::PoseStamped> sampled_path;
                double step = static_cast<double>(path.size()) / max_points;
                for(size_t i=0; i<max_points; ++i){
                    sampled_path.push_back(path[std::min(static_cast<size_t>(path.size()-1), static_cast<size_t>(std::floor(i*step)))]);
                }
                path = sampled_path;
            }
            
            // --- 高度保护 ---
            for(auto &p : path){
                if(p.pose.position.z < min_height_) p.pose.position.z = min_height_;
            }
            // 为保证平滑性：若 path 第一个点与当前 pose 差别较大，插入过渡段
            double dx = path.front().pose.position.x - current_pose_.pose.position.x;
            double dy = path.front().pose.position.y - current_pose_.pose.position.y;
            double dz = path.front().pose.position.z - current_pose_.pose.position.z;
            double dist_to_start = std::sqrt(dx*dx + dy*dy + dz*dz);

            std::vector<geometry_msgs::PoseStamped> final_path;
            if (dist_to_start > 0.8) { // 阈值可调：若 >0.8m 就插入过渡
                std::vector<geometry_msgs::PoseStamped> bridge = makeBridge(current_pose_, path.front(), bridge_step_);
                final_path.reserve(bridge.size() + path.size());
                for(auto &p: bridge) final_path.push_back(p);
                for(auto &p: path) final_path.push_back(p);
                ROS_INFO("Inserted bridge of %lu points (dist %.2f)", bridge.size(), dist_to_start);
            } else {
                final_path = path;
            }

            // 发布路径
            nav_msgs::Path path_msg;
            path_msg.header.stamp = ros::Time::now();
            path_msg.header.frame_id = "map";
            path_msg.poses = final_path;
            path_pub_.publish(path_msg);
            last_published_gain_ = max_gain;
            ROS_INFO("Publish path size : %lu (gain=%d) %s", path_msg.poses.size(), max_gain, force_publish ? "(forced publish)" : "");
            //ROS_INFO("Pub path\n");
        }

        std::vector<octomap::point3d> extractFrontiers(octomap::OcTree* tree, 
                                                    const octomap::point3d& current_pos,
                                                    double max_distance = 10.0)
        {
            std::vector<octomap::point3d> frontiers;

            // 只遍历叶子节点
            for (auto it = tree->begin_leafs(), end = tree->end_leafs(); it != end; ++it)
            {
                if (tree->isNodeOccupied(*it)) continue;

                octomap::point3d pt = it.getCoordinate();

                // 离无人机太远的忽略
                if ((pt - current_pos).norm() > max_distance) continue;

                bool is_frontier = false;
                // 遍历 6 邻居即可（x/y/z 正负方向），比 26 邻居快得多
                static const int dirs[6][3] = {
                    {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
                };
                double s = it.getSize();
                for (int i=0; i<6; i++) {
                    octomap::point3d neighbor(pt.x() + dirs[i][0]*s,
                                            pt.y() + dirs[i][1]*s,
                                            pt.z() + dirs[i][2]*s);
                    octomap::OcTreeNode* n = tree->search(neighbor);
                    if(!n) { is_frontier = true; break; } // 有未知邻居 -> frontier
                }

                if (is_frontier) frontiers.push_back(pt);
            }

            ROS_INFO("Frontier extraction done. size=%lu", frontiers.size());
            return frontiers;
        }


        int computeInformationGain(const octomap::point3d& pt)
        {
            double service_radius = 1.0; // Example radius
            int gain = countUnknownVoxels(tree_, pt, service_radius);
            return gain;
        }

        // 快速信息增益，只统计 frontier 六邻居或少量随机采样点
        int computeInformationGainFast(octomap::OcTree* tree, const octomap::point3d& pt)
        {
            if(!tree) return 0;

            int gain = 0;

            // 1. 六邻居方向（x/y/z 正负方向）
            double s = tree->getResolution(); // 用 voxel 分辨率作为步长
            static const int dirs[6][3] = {
                {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
            };

            for(int i=0; i<6; ++i){
                octomap::point3d neighbor(pt.x() + dirs[i][0]*s,
                                        pt.y() + dirs[i][1]*s,
                                        pt.z() + dirs[i][2]*s);
                octomap::OcTreeNode* node = tree->search(neighbor);
                if(!node) gain++; // 邻居未知 -> 增加信息增益
            }

            // 2. 随机采样少量邻域点（可选，增加估计精度）
            int N_samples = 10;
            double r = 1.0; // radius
            std::random_device rd;
            std::mt19937 gen(rd());
            std::uniform_real_distribution<double> dis(-r, r);
            for(int i=0;i<N_samples;++i){
                octomap::point3d sample(pt.x()+dis(gen), pt.y()+dis(gen), pt.z()+dis(gen));
                octomap::OcTreeNode* node = tree->search(sample);
                if(!node) gain++;
            }

            return gain;
        }

        int countUnknownVoxels(octomap::OcTree* tree, const octomap::point3d& center, double radius)
        {
            if (!tree)
            {
                ROS_ERROR("There is no Tree to count.");
                return 0;
            }
            
            // 计算边界立方体
            octomap::point3d min(center.x() - radius,
                                center.y() - radius,
                                center.z() - radius);
            octomap::point3d max(center.x() + radius,
                                center.y() + radius,
                                center.z() + radius);

            int count = 0;
            // 遍历边界内所有叶子节点
            for (octomap::OcTree::leaf_bbx_iterator 
                it = tree->begin_leafs_bbx(min, max),
                end=tree->end_leafs_bbx();
                it != end; ++it)
            {
                // leaf 状态未知
                if (!tree->isNodeOccupied(*it))
                {
                    count++;
                }
            }
            return count;
        }
            // RRT 规划（示意）
        std::vector<geometry_msgs::PoseStamped> planRRT(const geometry_msgs::PoseStamped& start, const octomap::point3d& goal)
        {
            if (!tree_) return {}; // 没有 OctoMap

            struct Node3D {
                octomap::point3d pos;
                int parent_idx; // 父节点索引
            };

            std::vector<Node3D> nodes;
            nodes.push_back({octomap::point3d(start.pose.position.x, start.pose.position.y, start.pose.position.z), -1});

            std::random_device rd;
            std::mt19937 gen(rd());

            // 根据你的地图范围调整
            std::uniform_real_distribution<float> dis_x(-50.0, 50.0);
            std::uniform_real_distribution<float> dis_y(-50.0, 50.0);
            std::uniform_real_distribution<float> dis_z(0.5, 5.0);

            const float step_size = 0.25;       // 每次扩展步长
            const int max_iter = 500;
            const float goal_threshold = 0.5;  // 目标判断阈值

            int goal_idx = -1;

            for (int iter = 0; iter < max_iter; ++iter)
            {
                octomap::point3d sample;
                if (iter % 10 == 0) sample = goal; // 10%概率直接采样目标点
                else sample = octomap::point3d(dis_x(gen), dis_y(gen), dis_z(gen));

                // 找最近节点
                int nearest_idx = -1;
                float min_dist = std::numeric_limits<float>::max();
                for (int i = 0; i < nodes.size(); i++)
                {
                    float dist = (nodes[i].pos - sample).norm();
                    if (dist < min_dist) { min_dist = dist; nearest_idx = i; }
                }

                // 生成新节点
                octomap::point3d dir = sample - nodes[nearest_idx].pos;
                float len = dir.norm();
                if (len < 1e-6) continue;
                dir /= len;
                octomap::point3d new_pos = nodes[nearest_idx].pos + dir * std::min(step_size, len);

                // 检查碰撞

                bool collision = false;
                int steps = std::ceil((new_pos - nodes[nearest_idx].pos).norm() / 0.1); // 每0.1m检查一次
                for (int s = 1; s <= steps; s++)
                {
                    octomap::point3d p = nodes[nearest_idx].pos + dir * 0.1 * s;
                    octomap::OcTreeNode* node = tree_->search(p);
                    if (node && tree_->isNodeOccupied(node))
                    {
                        collision = true;
                        break;
                    }
                }
                if (collision) continue;

                // 添加节点
                nodes.push_back({new_pos, nearest_idx});

                // 检查是否到达目标
                if ((new_pos - goal).norm() < goal_threshold)
                {
                    goal_idx = nodes.size() - 1;
                    break;
                }
            }

            // 回溯生成路径
            std::vector<geometry_msgs::PoseStamped> path;
            if (goal_idx == -1) return path; // 没找到路径
            int idx = goal_idx;
            while (idx != -1)
            {
                geometry_msgs::PoseStamped p;
                p.header.frame_id = "map";
                p.header.stamp = ros::Time::now();
                p.pose.position.x = nodes[idx].pos.x();
                p.pose.position.y = nodes[idx].pos.y();
                p.pose.position.z = std::max(nodes[idx].pos.z(), 0.5f); // 最低地面
                p.pose.orientation.w = 1.0; // 简化，方向保持不变
                path.push_back(p);
                idx = nodes[idx].parent_idx;
            }

            std::reverse(path.begin(), path.end());
             // --- 计算朝向 (yaw) ---
            for (size_t i = 0; i < path.size() - 1; i++) {
                double dx = path[i+1].pose.position.x - path[i].pose.position.x;
                double dy = path[i+1].pose.position.y - path[i].pose.position.y;
                double yaw = atan2(dy, dx);
                tf2::Quaternion q;
                q.setRPY(0, 0, yaw); // roll=0, pitch=0
                path[i].pose.orientation = tf2::toMsg(q);
            }
            // 最后一个点保持和倒数第二个一致
            if (path.size() >= 2)
                path.back().pose.orientation = path[path.size()-2].pose.orientation;
            return path;
        }
        // 从 a -> b 插值（线性），返回包含 a 和 b 的点序列
        std::vector<geometry_msgs::PoseStamped> makeBridge(const geometry_msgs::PoseStamped& a,
                                                        const geometry_msgs::PoseStamped& b,
                                                        double step) {
            std::vector<geometry_msgs::PoseStamped> res;
            double dx = b.pose.position.x - a.pose.position.x;
            double dy = b.pose.position.y - a.pose.position.y;
            double dz = b.pose.position.z - a.pose.position.z;
            double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
            if (dist < 1e-6) {
                res.push_back(b);
                return res;
            }
            int n_steps = std::max(1, static_cast<int>(std::ceil(dist / step)));
            for (int i = 0; i <= n_steps; ++i) {
                double t = static_cast<double>(i) / n_steps;
                geometry_msgs::PoseStamped p;
                p.header.frame_id = a.header.frame_id.empty() ? b.header.frame_id : a.header.frame_id;
                p.header.stamp = ros::Time::now();
                p.pose.position.x = a.pose.position.x + dx * t;
                p.pose.position.y = a.pose.position.y + dy * t;
                p.pose.position.z = std::max(min_height_, a.pose.position.z + dz * t);
                p.pose.orientation = b.pose.orientation;
                res.push_back(p);
            }
            return res;
        }
};

int main(int argc,char **argv){
    ros::init(argc, argv, "a_planning");
    ros::NodeHandle nh; 
    Exploration_planning Expp(nh);
    ROS_INFO("A UAV planning node started.");
    ros::spin();
    return 0;
}