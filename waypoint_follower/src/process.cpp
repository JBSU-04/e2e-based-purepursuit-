#include <ros/ros.h>
#include <waypointFollower.h>

void WaypointFollower::process() 
{
	ROS_INFO_THROTTLE(1, "[Process] flags -> Pose: %d, Course: %d, Lane: %d", is_pose_, is_course_, is_lane_); //BUG

	if(is_pose_ && is_course_ && is_lane_) // odom, yaw. wp 가 있다면
	{ 
		is_control_ = true; // 컨트롤 가능

		ROS_INFO_THROTTLE(2, "[Process] Current Mission State: %d", current_mission_state_); // BUG

		switch(current_mission_state_) // 미션 상태에 따라 case 나눔
		{
			case 0: // mission state 0 
                if (!static_flag){ // static flag가 flase일 때(wpFollower 명령 제어일 때)
				    spd_state_ = (int)Speed_Opt::Slow; // speed enum slow
				    lookahead_dist_ = STRAGHT_LD; // lookahead 조정
				break;
				}

				else{
					speed_ = j_speed; // static 제어인 경우 조이스틱 명령
					cur_steer = j_steer;
					break;
				}
				
			case 1: // mission state 1
				if (!static_flag){// for Jeong Min 
					spd_state_ = (int)Speed_Opt::Slow; // 위와 같음
					lookahead_dist_ = STRAGHT_LD;
					break;
				}
				else{// for Jeong Min
					speed_ = j_speed; 
					cur_steer = j_steer;
					break;
				}

			case 2: // mission state 2
				spd_state_ = (int)Speed_Opt::Stop; // speed enum stop 정지
				lookahead_dist_ = STRAGHT_LD;
				break;

			case 3: // mission state 3 lane change
		        if (!static_flag){
					spd_state_ = (int)Speed_Opt::Slow; 
					lookahead_dist_ = STRAGHT_LD;

					break;
				}
				else{
					speed_ = j_speed; 
					cur_steer = j_steer;
					break;
				}
			
		}

	}
	

	
	if (is_control_) // 제어 가능한 경우만
	{ 
		switch(spd_state_) // 속도 enum의 상태에서 실제 속도로 변환
		{
			case (int)Speed_Opt::Stop: speed_ = 0; brake_ = 1; // 
				break;
			case (int)Speed_Opt::Vel_10: speed_ = 10.0;
				break;
			case (int)Speed_Opt::Vel_15: speed_ = 15.0;
				break;
			case (int)Speed_Opt::Vel_17: speed_ = 17.0;
				break;
			case (int)Speed_Opt::Vel_20: speed_ = 20.0;
				break;
			case (int)Speed_Opt::Parking_vel: speed_ = 8.0;
				break;
			case (int)Speed_Opt::Vertical: speed_ = 7.0;
				break;
			case (int)Speed_Opt::Fast: speed_ = 50.0;
				break;
			case (int)Speed_Opt::Slow: speed_ = 5.0;
				break;
			case (int)Speed_Opt::Vel_19: speed_ = 19.0;
				break;
			//default: cerr << "!!!Speed State Error!!!" << endl;
				break;
		}
		
		if(!static_flag){ // !static
		    speed_ = PID(speed_, cur_speed_); // pid 제어로 속도 반영
			ROS_INFO("[Process] Calling calcSteeringAngle..."); // BUG
			
			if(!model_state){
				cur_steer = calcSteeringAngle(); // 조향각 반영
			}else{
				cur_steer = vision_steering; // model steering
			}
		}

		vision_msg.data = cur_steer;
		pp_steer_pub.publish(vision_msg);
        //*********************************************************************** ##MORAI##
		//가속구간
		ackermann_msg_.longlCmdType = 2; 
		ackermann_msg_.velocity = speed_;
		ackermann_msg_.brake = brake_;
		ackermann_msg_.front_steer = cur_steer;

		ackermann_pub_.publish(ackermann_msg_);
        
		// ********************************************************************** ##TURTLEBOT3##
		// cmd_vel_msg_.linear.x = speed_;
		// cmd_vel_msg_.angular.z = cur_steer;

		// Twist_msg_.front_steer = atan(cmd_vel.angular.z * WHEEL_BASE / Twi_vel.linear.x);

		// cmd_vel_pub_.publish(cmd_vel_msg_);
		//***********************************************************************
		
	}

	is_pose_ = false;
	is_course_ = false;
	// cout << "IS DYNAMIC FINISHED    ::    "   << is_dynamic_finished_ << endl;
	// cout << "CUR_SPEED  ::   "  << cur_speed_ << endl;
    //cout << "-------------------------------- " << endl;
}

