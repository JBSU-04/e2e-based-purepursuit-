#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf/transform_datatypes.h>
#include <nav_msgs/Odometry.h>

#include <fstream>
#include <string>
#include <math.h>

using namespace std;

class WaypointSaver {
protected:
	ros::NodeHandle nh_;
	ros::Subscriber pose_sub_; // odom을 sub 위함

	ofstream os_; // CSV 파일형식으로 현재 waypoint 저장 
	
	double dist_;
	float min_dist_; // waypoint 간격

	double ex_xpos_; // 
	double ex_ypos_;
	
	double xpos_; // 현재 waypoint 좌표 
	double ypos_;
	
	double cur_vel_; // 

	int count_;

	geometry_msgs::Point state_switching_point_[8];//?
	
public:
	WaypointSaver() { //생성자
		ROS_INFO("WAYPOINT SAVER INITIALIZED.");	
		initSetup();
	}
	
	~WaypointSaver() { //소멸자
		os_.close();
		ROS_INFO("WAYPOINT SAVER TERMAINATED.");
	}
	
	void initSetup() {//노드 실행 준비
		//min_dist_ = 1.0f;
		nh_.getParam("/waypoint_saver/min_dist_", min_dist_);//min_dist 불러오기
		ex_xpos_ = 0;
		ex_ypos_ = 0;

		count_ = 0;

		pose_sub_ = nh_.subscribe("/odometry/filtered", 10, &WaypointSaver::PoseCallback, this); //odom->ekf을 sub 
	
		os_.open("/home/kuuve/data.csv", ios::app); //.open(csv파일경로, 이어쓰기) 
		os_<<setprecision(numeric_limits<double>::digits10+2); //setprecision(ns::digits10 + 2) 정밀도설정
		//double의 10진수 최대 유효숫자에 2 더함 
	}
	
	void PoseCallback(const nav_msgs::Odometry::ConstPtr &odom_msg) {//callback
		xpos_ = odom_msg->pose.pose.position.x; //odom으로 현재 위치
		ypos_ = odom_msg->pose.pose.position.y;
	
		geometry_msgs::Point cur_pose;
		cur_pose.x = xpos_;
		cur_pose.y = ypos_;

		if(ex_xpos_ == 0 && ex_ypos_ ==0) {//첫 번쨰 waypoint(loader에서 처음 위치에서 가장 가까운 waypoint 찾기 위해??)
			ex_xpos_ = xpos_;
			ex_ypos_ = ypos_;
		
			ROS_INFO("ADD STARTING POINT XPOS = %f, YPOS = %f", xpos_, ypos_);	
			os_<<count_<<","<<(double)xpos_<<","<<(double)ypos_<<","<<"\n";
			count_++;
			return;
		}
		
		dist_ = sqrtf(powf(ex_xpos_ - xpos_, 2) + powf(ex_ypos_ - ypos_, 2));
	
		// ROS_INFO("CURRENT XPOS = %f", xpos_);
		// ROS_INFO("CURRENT YPOS = %f", ypos_);
	
		if(dist_ > min_dist_) {//waypoint 간격 충족시 값 저장
			ex_xpos_ = xpos_;
			ex_ypos_ = ypos_;
			ROS_INFO("ADD NEW WAYPOINT XPOS = %f, YPOS = %f", xpos_, ypos_);
			os_<<count_<<","<<(double)xpos_<<","<<(double)ypos_<<","<<"\n";
			count_++;
		}
	}

	double calcPlaneDist(const geometry_msgs::Point pos1, const geometry_msgs::Point pos2) {//이전 waypoint-현재위치 거리  
		double dist = sqrtf(powf(pos1.x - pos2.x, 2) + powf(pos1.y - pos2.y, 2));
		return dist;
	}
};

int main(int argc, char** argv) {
	ros::init(argc, argv, "waypoint_saver");

	WaypointSaver ws;
	ros::spin();

	return 0;	
}
