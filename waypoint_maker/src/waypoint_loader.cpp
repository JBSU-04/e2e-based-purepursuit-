#include <ros/ros.h>
#include <waypoint_maker/Lane.h> //For Parking Mission
#include <waypoint_maker/Waypoint.h> // Waypoints
#include <waypoint_maker/State.h> //For Mission (미션에 필요한 msg 헤더 모음)
#include <std_msgs/Header.h>
//For 자료형
#include <geometry_msgs/PoseStamped.h> 
#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>
#include <vector>
#include <string>

// For CSV file loading
#include <fstream>
#include <sys/types.h> // 시스템 자료형 타입 정리용 헤더
#include <dirent.h> // 디렉토리 다루기 위한 헤더

using namespace std;

class WaypointLoader 
{
private:
	const double MAX_SEARCH_DIST = 10.0;
	const char* CSV_PATH = "/home/kuuve/catkin_ws/src/data/";

	ros::NodeHandle nh_;

	// publisher	
	ros::Publisher waypoint_pub_;
	ros::Publisher state_pub_;
	
	// subscriber
	ros::Subscriber pose_sub_;
	
	//CSV Loading variables
	ifstream is_;
	std::vector<std::string> all_csv_;
	vector<vector<waypoint_maker::Waypoint>> all_new_waypoints_;    // 모든 경로의 wp들 저장
	vector<waypoint_maker::Waypoint> new_waypoints_;                // 한 경로의 wp들 저장
	vector<int> lane_size_; //Waypoints                             // 한 경로의 wp들 수 저장
	vector< vector<int> > all_state_index_;                         // 모든 경로의 mission변화 저장
	vector<int> state_index_;                                       // 한 경로의 mission 변화 저장

	
	//Vector size
	int size_;
	int final_size_;
	
	//State용 변수
	int state_inspection_;	
	int current_mission_state_;
	
	//Final Waypoint
	
	vector<waypoint_maker::Waypoint> final_waypoints_;

	//Closest Waypoint용 변수들 
	vector<int> closest_waypoint_candidates;

	float dist_;
	int closest_waypoint_;
	
	//For Parking
	int parking_state_;
	int lane_number_;
	
	bool is_state_;//middle start

	//msg들
	geometry_msgs::PoseStamped current_pose; //지역 변수 -> 전역 변수로 변경
	waypoint_maker::Lane lane_msg_;
	waypoint_maker::State state_msg_;
	// ******************************* LANE_CHANGE
	int cur_lane_index;
	bool using_lane_1;
	// *******************************

	
public:
	bool is_pose_;
	
	WaypointLoader() // 생정자
	{
		initSetup();
		ROS_INFO("WAYPOINT LOADER INITIALIZED.");
	}
	
	~WaypointLoader() // 소멸자 
	{
		new_waypoints_.clear(); // 초기화
		all_new_waypoints_.clear();
		final_waypoints_.clear();
		ROS_INFO("WAYPOINT LOADER TERMINATED.");
	}
	
	void initSetup() 
	{
		nh_.getParam("/waypoint_loader_node/state_inspection", state_inspection_); // 미션 상태
		nh_.getParam("/waypoint_loader_node/parking_count", parking_state_); // 주차 상태

		final_size_ = 50; // closest waypoint 기준 앞으로 50개의 waypoint 추종 
		current_mission_state_ = state_inspection_; // 현재 미션 상태
		closest_waypoint_ = 0;
		
		get_csvs_inDirectory(); // csv 파일
		getNewWaypoints(); // csv파일 내부 데이터를 waypoint형으로 변환
		
		// publosher
		waypoint_pub_ = nh_.advertise<waypoint_maker::Lane>("final_waypoints", 1);
		state_pub_ = nh_.advertise<waypoint_maker::State>("gps_state", 1);
		
		// subscriber
		// *********************************************************************************************** ##MORAI topic:"odom"##
		pose_sub_ = nh_.subscribe("/odometry/filtered", 10, &WaypointLoader::poseCallback, this); 
		// *********************************************************************************************** ##TURTLEBOT3 topic:"/odometry/filtered"##

		lane_number_ = 0;

		is_state_ = false; //middle start 

		// ********************
		cur_lane_index = 0;
		using_lane_1 = false;
		// ********************


	}

	// ************************************************ lnae1->lane0 closest wp index in lane0
	bool IsCurrentPathFinshed()
	{
		return closest_waypoint_ >= (size_ - 2);
	}
    // ************************************************
	// int	FindClosestWaypointLane0(
	// 	const geometry_msgs::PoseStamped& cur_pose,
	// 	const vector<waypoint_maker::waypoint>& waypoints)
	// {
	// 	double min_dist = 1e9;
	// 	int closest_index_lane0 = 0;

	// 	for (int i = 0; i < waypoints.size(); i++)
	// 	{
	// 		double dist = calcPlaneDist(cur_pose, waypoints[i].pose);
	// 		if (dist < min_dist)
	// 		{
	// 			min_dist = dist;
	// 			closest_index_lane0 = i;
	// 		}
	// 	}

	// 	return closest_index_lane0;	
	// }
	// ***************************************************

	/*
	수정 계획
	1. poseCallback 안에서는 current_pose와 lang_msg_header만 수신한다
	2. Callback 수신 알림용 bool 자료형 하나 만든다.
	2. 나머지 과정은 모두 main문으로 뺀다
	*/
	void poseCallback(const nav_msgs::Odometry::ConstPtr &msg) 
	{
		current_pose.pose.position = msg->pose.pose.position; // odom msg로 현위치 저장
		lane_msg_.header = msg->header;
	}
	
	void poseProcess()
	{
		final_waypoints_.clear(); // 초기화
			
		getClosestWaypoint(current_pose); // 현위치에서 closest waypoint 탐색
		getFinalWaypoint(); // closest wp부터 final_size 만큼 wp 

		nh_.getParam("/waypoint_loader_node/parking_count",parking_state_); // 상태
	   	if(parking_state_ > -2)
			current_mission_state_ = parking_state_ + 19;
		else
			current_mission_state_ = final_waypoints_[0].mission_state; // final_wp로부터 현재 미션 상태 결정
		
	    // current_mission_state_ = final_waypoints_[0].mission_state;
		if(!is_state_ && closest_waypoint_candidates.empty()) // state 예외 처리
		    current_mission_state_ = state_inspection_; 

		closest_waypoint_candidates.clear(); // 초기화
		
		// 현 위치, 미션상태에서 미션상태가 변하는 wp 까지의 거리 
		dist_ = calcPlaneDist(current_pose, new_waypoints_[all_state_index_[cur_lane_index][current_mission_state_ +1]].pose); // ###changed### 0->cur_lane_index
		
		// state_msg에 저장
		state_msg_.dist = dist_;
		state_msg_.current_state = current_mission_state_;

		state_msg_.header.stamp = ros::Time::now();
		
		state_pub_.publish(state_msg_); // state_pub이 state_msg pub
		
		lane_msg_.waypoints = final_waypoints_;
		
		waypoint_pub_.publish(lane_msg_); // wp_pub이 lane_msg_ pub
		
		int final_waypoints_size = lane_msg_.waypoints.size();
		ROS_INFO("FINAL WAYPOINTS NUMBER=%d PUBLISHED.", final_waypoints_size); 

	    //********************************************************************* LANE_CHANGE
		if (!using_lane_1 && current_mission_state_ == 3)
		{
			cur_lane_index = 1;
			using_lane_1 = true;

			// new_waypoints_.assign(all_new_waypoints_[1].begin(), all_new_waypoints_[1].end());

			// size_ = lane_size_[1];
			closest_waypoint_ = 0;
		}

		if (using_lane_1 && IsCurrentPathFinshed())
		{
			using_lane_1 = false;
			cur_lane_index = 0;
            closest_waypoint_ = 0;
			// new_waypoints_.assign(all_new_waypoints_[0].begin(), all_new_waypoints_[0].end());

			// size_ = lane_size_[0];
			// closest_waypoint_ = FindClosestWaypointLane0(current_pose, new_waypoints_);

		}
		//********************************************************************
	}
	
	//Functions in initSetup (코드 시작하면 실행되는 함수들)
	void get_csvs_inDirectory() // /home/kuuve/data/ 안에 있는 csv파일 전부 가져옴
	{
	
		DIR* dirp = opendir(CSV_PATH); // CSV_PATH 경로에 있는 csv 폴더 열기
		
		if (dirp == NULL) // 오류 처리
		{
			perror("UNABLE TO OPEN FOLDER");
			return;
		}

		struct dirent* dp; // opendir한 폴더 내부 파일 readdir
		while((dp = readdir(dirp)) != NULL) // NULL일 때까지 readdir 반복(PATH 폴더 내 모든 파일 읽기)
		{
			string address(CSV_PATH);
			string filename (dp->d_name);

			address.append(filename); // 주소(CSV_PATH)에 파일 이름 이어쓰기
			if (filename.size() > 2) 
			{	
				all_csv_.emplace_back(address); // all_csv에 주소 추가
				ROS_INFO("SAVED CSV");
			}
		} 
		
		sort(all_csv_.begin(), all_csv_.end()); // 정렬
		closedir(dirp); // 폴더 닫기
	}

	// 가져온 여러개의 csv파일 내의 데이터를 2차원 벡터로 정리
	void getNewWaypoints() 
	{
	     string str_buf; // csv파일 한 줄을 string으로 저장
		int pos; // 해당 줄 , 위치 저장

		vector<int> state_index_; // 미션 상태가 바뀌는 wp index 목록
		vector<waypoint_maker::Waypoint> temp_new_waypoints; // csv 하나에서 읽은 wp들
		waypoint_maker::Waypoint temp_waypoint; // csv 한 줄을 담는 임시 구조체

		int temp_size = all_csv_.size(); // 모든 csv 파일 수 저장

		for (auto i = 0; i < temp_size; i++)
		{ // 파일 갯수만큼

			state_index_.emplace_back(5); // current_mission_state 0번 시작 : 반드시 5
	    							             // 이유 : getClosestWaypoint()의 조사 시작 범위를 위해
										  // ctrl+f --> void getClosestWaypoint()
                                                        // ????
			is_.open(all_csv_[i]); // 파일 열기

			cout << "OPEN CSV" << all_csv_[i] << endl;

			temp_waypoint.mission_state = 0; // 상태 초기화

			while (getline(is_, str_buf))
			{ // 파일 내용을 str_buf에 저장

				if (str_buf != "") 
				{ // temp_waypoint = [index, x, y, mission_state]
					pos = str_buf.find(","); // , 위치 저장
					temp_waypoint.waypoint_index = stoi(str_buf.substr(0, pos)); 
					// csv index부분 추출(stoi : stirng to int)

					str_buf = str_buf.substr(++pos); // ++pos기준 앞 제거
					pos = str_buf.find(",");
					temp_waypoint.pose.pose.position.x = stod(str_buf.substr(0, pos));
					// csv position.x 추출 (stod : string to double)

					str_buf = str_buf.substr(++pos);
					pos = str_buf.find(",");
					temp_waypoint.pose.pose.position.y = stod(str_buf.substr(0, pos));
					// csv position.y 추출 

					str_buf = str_buf.substr(++pos);
					pos = str_buf.find(",");
					
					// state 바뀌는 wp 식별 
					if (temp_waypoint.mission_state != stoi(str_buf.substr(0, pos))) // mission state 변화시 따로 저장
						state_index_.emplace_back(temp_waypoint.waypoint_index); 
						// 미션 상태 바뀌는 wp_index 저장
					temp_waypoint.mission_state = stoi(str_buf.substr(0, pos));
					// csv mission state 추출 

					temp_new_waypoints.emplace_back(temp_waypoint);
					// 해당 줄 wp 정보를 저장(한 줄당 wp 하나)
				}
			}
			is_.close(); // 현재 csv 파일 닫기

			size_ = temp_new_waypoints.size(); // wp 개수 저장
			lane_size_.emplace_back(size_); // lane_size 정리

			ROS_INFO("%d WAYPOINTS HAVE BEEN SAVED.", size_);
			
			// 각 경로의 wp들, mission이 바뀌는 wp index 저장
			all_new_waypoints_.emplace_back(temp_new_waypoints); // all_new_waypoints_ 정리
			all_state_index_.emplace_back(state_index_);		 // all_state_index_ 정리

			temp_new_waypoints.clear(); //초기화
			state_index_.clear(); 
		}
        
		//lane_0_start = ; // lane_0_start = lane_1_start
		//lane_1_start = ;
		//overwrite_length = ;

       // merger_waypoints_.insert(
		//	merger_waypoints_.end(),
		//	all_new_waypoints_[0].begin(),
		//	all_new_waypoints_[0].begin() + lane_0_start;
		//);

		//merger_waypoints_.insert(
		//	merger_waypoints_.end(),
		//	all_new_waypoints_[1].begin() + lane_1_start;
		//	all_new_waypoints_[1].begin() + lane_1_start + overwrite_length;
		//);

		//merger_waypoints_.insert(
		//	merger_waypoints_.end,
		//	all_new_waypoints_[0].begin() + lane_1_start + overwrite_length;
		//	all_new_waypoints_[0].end()
		//); 

		//new_waypoints_.assign(merger_waypoints_.begin(), merger_waypoints_.end()); // ***** line0->line1->line0
		new_waypoints_.assign(all_new_waypoints_[cur_lane_index].begin(),all_new_waypoints_[cur_lane_index].end()); // ###changed### 0->cur_lane_index
		size_ = lane_size_[cur_lane_index]; // ##changed## 0->cur_lane_index
		
		// 모든 mission 변화 출력
		for (vector<int> vec : all_state_index_) {
			for (int num : vec) {
				cout << num <<" ";
			}
		cout << endl;
		}
	}
	
	
	//Functions in poseProcess
	/*
	수정사항 
	*/
	void getClosestWaypoint(geometry_msgs::PoseStamped current_pose) 
	{
		nh_.getParam("/waypoint_loader_node/parking_count", parking_state_); // 주차 상태 불러오기

		//all_state_index_ 1부터담김 인덱스 0 0으로 초기화하고 푸쉬백 해야할듯.
		for(int i = all_state_index_[cur_lane_index][current_mission_state_] - 4; i < size_; i++) // 현 미션 상태 충족하는 wp 뒤로 4개 부터 시작 ++ current_mission_state->0 
		{
			double dist = calcPlaneDist(current_pose, new_waypoints_[i].pose); // 거리 추출

			int t_state_check = new_waypoints_[i].mission_state - current_mission_state_; // 현상태에서 i번째 wp까지 미션 변화 확인(??)
			// 주차시
			if (parking_state_ > -2)
			{
				if (dist < MAX_SEARCH_DIST && (new_waypoints_[i].mission_state == parking_state_ + 19)) 
					closest_waypoint_candidates.emplace_back(i);
			}
			// 평시
			else if (dist < MAX_SEARCH_DIST && (t_state_check == 3 || t_state_check == 2 || t_state_check == 1 || t_state_check == 0))
				closest_waypoint_candidates.emplace_back(i);
		      // MAX SEARCH DIST, 미션 상태 차이가 0, 1, 2, 3인 wp는 후보 추가
			
			
			if (dist > MAX_SEARCH_DIST  && t_state_check > 2) break; // MAX SEARCH DIST를 초과하면 break
		}
		
		if(!closest_waypoint_candidates.empty()) // 후보가 있는 경우
		{
			int waypoint_min = -1;
			double dist_min = MAX_SEARCH_DIST;

			for(int i = 0; i < closest_waypoint_candidates.size(); i++) 
			{
				double dist = calcPlaneDist(current_pose, new_waypoints_[closest_waypoint_candidates[i]].pose); // 현위치와 후보 wp 거리계산
				if(dist < dist_min) // 가까우면
				{
					dist_min = dist; // for 동안 가장 가까운 wp를 최신화 
					waypoint_min = closest_waypoint_candidates[i]; // 충족 wp를 임시 저장
				}
			}

			closest_waypoint_ = waypoint_min; // 현위치에서 가장 가까운 wp 
			
			ROS_INFO("CLOSEST WAYPOINT INDEX=%d, X=%f, Y=%f", closest_waypoint_, new_waypoints_[closest_waypoint_].pose.pose.position.x, new_waypoints_[closest_waypoint_].pose.pose.position.y);
			is_state_ = true;//middle start
		}
		else ROS_INFO("THERE IS NO CLOSEST WAYPOINT CANDIDATE.");
	
	}

	// -1
	void getFinalWaypoint() //
	{ 
		if((size_ - closest_waypoint_ - 1) < final_size_) final_size_ = size_ - closest_waypoint_ - 1;
	 	for(int i = 0; i < final_size_; i++)
			final_waypoints_.emplace_back(new_waypoints_[closest_waypoint_ + i]);
	}
	
	//Function in getClosetWaypoint
	// pose1-pose2 거리계산
	double calcPlaneDist(const geometry_msgs::PoseStamped pose1, const geometry_msgs::PoseStamped pose2) 
	{
		return sqrt(pow(pose1.pose.position.x - pose2.pose.position.x, 2) + pow(pose1.pose.position.y - pose2.pose.position.y, 2));
	}  
			
};

int main(int argc, char** argv) 
{
	ros::init(argc, argv, "waypoint_loader"); // 노드 실행
	WaypointLoader wl;
	ros::Rate loop_rate(10);//10
	
	while(ros::ok()) // poseprocess() 루프 
	{
		ros::spinOnce(); // callback함수 적용 위함
		wl.poseProcess();	
		loop_rate.sleep(); // 대기
	}
	return 0;
}
