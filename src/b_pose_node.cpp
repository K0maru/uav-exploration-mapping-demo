#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

class B_Pose{
    public:
        B_Pose(ros::NodeHandle& nh)
        {
            target_pose_sub_ = nh.subscribe("/iris_1/mavros_iris_1/A_in_B_pose/pose", 1, &B_Pose::targetPoseCallback, this);
            current_state_sub_ = nh.subscribe("/iris_1/mavros_iris_1/state", 10, &B_Pose::stateCallback,this);
            current_pose_sub_ = nh.subscribe("/iris_1/mavros_iris_1/relative_pose/pose", 10, &B_Pose::currentPoseCallback,this);
            arming_client_ = nh.serviceClient<mavros_msgs::CommandBool>("/iris_1/mavros_iris_1/cmd/arming");
            set_mode_client_ = nh.serviceClient<mavros_msgs::SetMode>("iris_1/mavros_iris_1/set_mode");
            offb_set_mode.request.custom_mode = "OFFBOARD";
            arm_cmd.request.value = true;
        }

        bool is_at_target(const geometry_msgs::PoseStamped& target, double threshold){
            double dx = target.pose.position.x - current_pose_.pose.position.x;
            double dy = target.pose.position.y - current_pose_.pose.position.y;
            //double dz = target.pose.position.z - current_pose_.pose.position.z;
            double distance = sqrt(dx*dx + dy*dy);
            return distance < threshold;
        }

        geometry_msgs::PoseStamped current_pose_;
        geometry_msgs::PoseStamped target_pose_;

        mavros_msgs::State current_state;
        mavros_msgs::SetMode offb_set_mode;

        ros::Publisher target_pose_pub_;

        ros::ServiceClient arming_client_;
        ros::ServiceClient set_mode_client_;
        mavros_msgs::CommandBool arm_cmd;
        bool pre_to_land = false;
    private:
        ros::Subscriber target_pose_sub_;
        ros::Subscriber current_state_sub_;
        ros::Subscriber current_pose_sub_;


        void targetPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
        {
            target_pose_ = *msg;
            if(target_pose_.header.frame_id != "iris_1/base_link") {
                ROS_WARN("Received target pose with unexpected frame_id: %s", target_pose_.header.frame_id.c_str());
                return;
            }
            // Here you would add code to command the B UAV to move to target_pose_
        }

        void stateCallback(const mavros_msgs::State::ConstPtr& msg){
            current_state = *msg;
        }

        void currentPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
            current_pose_ = *msg;
        }



};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "b_pose_node");
    ros::NodeHandle nh;
    ros::Rate rate(20.0);
    B_Pose b_pose(nh);





    ros::Time last_request = ros::Time::now();

    while(ros::ok()){
        ros::spinOnce();
        if(b_pose.current_state.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(5.0))){
            if(b_pose.set_mode_client_.call(b_pose.offb_set_mode) &&
                b_pose.offb_set_mode.response.mode_sent){
                ROS_INFO("Offboard enabled");
            }
            last_request = ros::Time::now();
        } else {
            if( !b_pose.current_state.armed &&
                (ros::Time::now() - last_request > ros::Duration(5.0))){
                if( b_pose.arming_client_.call(b_pose.arm_cmd) &&
                    b_pose.arm_cmd.response.success){
                    ROS_INFO("Vehicle armed");
                }
                last_request = ros::Time::now();
            }
        }

        b_pose.target_pose_pub_.publish(b_pose.current_state);

        while(ros::ok() && !b_pose.pre_to_land) {
            ros::spinOnce();
            if(!b_pose.is_at_target(b_pose.target_pose_, 1.5)) {
                b_pose.target_pose_pub_.publish(b_pose.current_pose_);
            } else {
                b_pose.target_pose_pub_.publish(b_pose.target_pose_);
                // ROS_INFO("Moving to x: %.2f y: %.2f z: %.2f",
                //          b_pose.target_pose_.pose.position.x, b_pose.target_pose_.pose.position.y, b_pose.target_pose_.pose.position.z);
            }
            rate.sleep();
        }
        //ROS_INFO("All waypoints reached, preparing to land");
        
        rate.sleep();
    }

    return 0;
}