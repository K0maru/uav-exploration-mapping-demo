/**
 * @file A_offb_node.cpp
 */
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/State.h>
#include <vector>

class OffboardFollower {
public:
    OffboardFollower(ros::NodeHandle& nh) : nh_(nh), current_idx_(0) {
        path_sub_ = nh_.subscribe("/iris_0/exploration_path", 10, &OffboardFollower::pathCallback, this);
        local_pos_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/iris_0/mavros_iris_0/setpoint_position/local", 10);
        state_sub_ = nh_.subscribe("/iris_0/mavros_iris_0/state", 10, &OffboardFollower::stateCallback, this);
        current_pose_sub_ = nh_.subscribe("/iris_0/mavros_iris_0/local_position/pose", 10, &OffboardFollower::currentPoseCallback, this);
        //current_pose_sub_ = nh_.subscribe("/iris_0/mavros_iris_0/vision_pose/pose", 10, &OffboardFollower::currentPoseCallback, this);
        armed_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/iris_0/mavros_iris_0/cmd/arming");
        set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/iris_0/mavros_iris_0/set_mode");
        offb_set_mode.request.custom_mode = "OFFBOARD";
        arm_cmd.request.value = true;

        min_height = 0.5; // 最低飞行高度
        bridging_max_step = 0.5; // 插值步长（m），越小过渡越平滑但点数越多
        accept_start_threshold = 0.6; // 若新path头点与当前位姿距离小于该阈值则直接替换

    }
    void spin() {
        ros::Rate rate(20.0);

        // 等待连接和 pose 可用
        ROS_INFO("Waiting for FCU connection and pose...");
        while (ros::ok() && (!current_state_.connected || !have_pose_)) {
            ros::spinOnce();
            ROS_INFO_THROTTLE(5, "connected: %d, have_pose: %d, mode: %s, armed: %d",
                            current_state_.connected, have_pose_,
                            current_state_.mode.c_str(), current_state_.armed);
            rate.sleep();
        }

        // 连上并且有 pose 后，连续发送若干个稳定的 setpoint（MAVROS 要求）
        for (int i = 0; i < 50 && ros::ok(); ++i) {
            local_pos_pub_.publish(current_pose_);
            ros::spinOnce();
            rate.sleep();
        }

        ros::Time last_mode_request = ros::Time::now();
        ros::Time last_arm_request = ros::Time::now();

        while (ros::ok()) {
            // debug 信息（便于排查）
            ROS_DEBUG_THROTTLE(2, "connected:%d mode:%s armed:%d have_pose:%d idx:%zu path_len:%lu",
                            current_state_.connected, current_state_.mode.c_str(),
                            current_state_.armed, have_pose_,
                            current_idx_, current_path_.size());

            // 1) 如果尚未是 OFFBOARD，尝试切为 OFFBOARD（每 5s 尝试一次）
            if (current_state_.mode != "OFFBOARD" &&
                (ros::Time::now() - last_mode_request > ros::Duration(5.0))) {
                if (set_mode_client_.call(offb_set_mode) && offb_set_mode.response.mode_sent) {
                    ROS_INFO("Offboard enabled (request sent)");
                } else {
                    ROS_WARN("Failed to send OFFBOARD set_mode request");
                }
                last_mode_request = ros::Time::now();
            }

            // 2) 如果是 OFFBOARD 且未解锁，则尝试解锁（每 5s 尝试一次）
            if (current_state_.mode == "OFFBOARD" &&
                !current_state_.armed &&
                (ros::Time::now() - last_arm_request > ros::Duration(5.0))) {
                if (armed_client_.call(arm_cmd) && arm_cmd.response.success) {
                    ROS_INFO("Vehicle armed");
                } else {
                    ROS_WARN("Arming request failed");
                }
                last_arm_request = ros::Time::now();
            }

            // 3) 跟随路径点发布目标
            if (!current_path_.empty() && current_idx_ < current_path_.size()) {
                // 确保高度
                enforceMinHeight(current_path_[current_idx_]);
                if(!need_fresh_) need_fresh_ = true;
                local_pos_pub_.publish(current_path_[current_idx_]);
                double dx = current_path_[current_idx_].pose.position.x - current_pose_.pose.position.x;
                double dy = current_path_[current_idx_].pose.position.y - current_pose_.pose.position.y;
                double dz = current_path_[current_idx_].pose.position.z - current_pose_.pose.position.z;
                double dist = sqrt(dx*dx + dy*dy + dz*dz);
                if (dist < 0.3) current_idx_++;
            } else {
                // 若没有路径，保持当前位置 setpoint（避免发送空 setpoint）
                geometry_msgs::PoseStamped hold;
                if(need_fresh_) {
                    hold = current_pose_;
                    need_fresh_ = false;
                }
                enforceMinHeight(hold);
                local_pos_pub_.publish(hold);
                //ROS_INFO("There is no path,pub current pose\n");
            }

            ros::spinOnce();
            rate.sleep();
        }
    }

    geometry_msgs::PoseStamped current_pose_;
    ros::Publisher local_pos_pub_;
    double min_height = 0.5;
private:
    ros::NodeHandle nh_;
    ros::Subscriber path_sub_;
    ros::Subscriber state_sub_;
    ros::Subscriber current_pose_sub_;
    ros::ServiceClient armed_client_;
    ros::ServiceClient set_mode_client_;
    mavros_msgs::SetMode offb_set_mode;
    mavros_msgs::CommandBool arm_cmd;
    bool have_pose_ = false;
    bool need_fresh_ = true;
    std::vector<geometry_msgs::PoseStamped> current_path_;
    size_t current_idx_;

    mavros_msgs::State current_state_;

    // 参数
    double bridging_max_step;
    double accept_start_threshold;

    void pathCallback(const nav_msgs::Path::ConstPtr& msg){
        if (msg->poses.empty()) {
            ROS_WARN("Received empty path -> ignored");
            return;
        }

        std::vector<geometry_msgs::PoseStamped> new_path = msg->poses;

        // 确保每点不低于最小高度
        for (auto &p : new_path) {
            if (p.pose.position.z < min_height) p.pose.position.z = min_height;
        }

        // 若当前没有正在跟随的 path（或 idx 到尾），直接接入
        if (current_path_.empty() || current_idx_ >= current_path_.size()) {
            current_path_ = new_path;
            current_idx_ = 0;
            ROS_INFO("Accepted new path (no active path). size=%lu", current_path_.size());
            return;
        }

        // 计算当前位姿到新 path 起点的距离
        geometry_msgs::PoseStamped start_new = new_path.front();
        double dx = start_new.pose.position.x - current_pose_.pose.position.x;
        double dy = start_new.pose.position.y - current_pose_.pose.position.y;
        double dz = start_new.pose.position.z - current_pose_.pose.position.z;
        double dist_to_new_start = std::sqrt(dx*dx + dy*dy + dz*dz);

        if (dist_to_new_start <= accept_start_threshold) {
            // 接受替换（无需过渡）
            current_path_ = new_path;
            current_idx_ = 0;
            ROS_INFO("Accepted new path (start close). size=%lu", current_path_.size());
            return;
        }

        // 否则：构建平滑过渡段（从当前 pose 到新 path 的起点），再拼接
        std::vector<geometry_msgs::PoseStamped> bridge = makeBridge(current_pose_, start_new, bridging_max_step);
        std::vector<geometry_msgs::PoseStamped> combined;
        // 先把 bridge 从当前_idx_ 之前的剩余路径保留一部分
        // 这里选择保留当前剩余 path 的当前位置到末尾的一小段，再拼接 bridge + new_path
        // 但为了简单，我们直接从当前 pose 开始接 bridge
        combined.reserve(bridge.size() + new_path.size());
        for (auto &p : bridge) combined.push_back(p);
        for (auto &p : new_path) combined.push_back(p);

        current_path_ = combined;
        current_idx_ = 0;
        ROS_WARN("New path start far (%.2f m) -> inserted bridge (%lu points). final size=%lu",
                 dist_to_new_start, bridge.size(), current_path_.size());
    }

    void stateCallback(const mavros_msgs::State::ConstPtr& msg){
        current_state_ = *msg;
    }
    void currentPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
        have_pose_ = true;
        current_pose_ = *msg;
    }
    void enforceMinHeight(geometry_msgs::PoseStamped& p) {
        if (p.pose.position.z < min_height) p.pose.position.z = min_height;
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
            p.pose.position.z = std::max(min_height, a.pose.position.z + dz * t);
            // 简化：朝向使用 b 的朝向（或保持水平）
            p.pose.orientation = b.pose.orientation;
            res.push_back(p);
        }
        return res;
    }
};

int main(int argc, char** argv){
    ros::init(argc, argv, "offboard_follower");
    ros::NodeHandle nh;
    OffboardFollower follower(nh);
    follower.spin();
    return 0;
}
