#include <ros/ros.h>
#include <waypointFollower.h>
double WaypointFollower::calcSteeringAngle()
{   
    // 웨이포인트가 없으면 계산하지 말고 리턴 
    if (waypoints_.empty() || waypoints_size_ == 0) {
        ROS_WARN_THROTTLE(1, "Waiting for waypoints..."); 
        return 0.0;
    }

    ROS_INFO("[PurePursuit] Start");

	getClosestWaypoint(cur_pose_); // 현위치 기준 closestwp 찾기

    double t_dist = .0;    // get dist between current pose and target waypoint

    for(int i = 0; i < waypoints_size_; i++) // 경로의 wps 순회
    {
        double dist = calcPlaneDist(cur_pose_, waypoints_[i].pose); // 거리 계산 함수
        if(dist > lookahead_dist_) // lookahead dist 충족하는 wp
        {
            target_index_ = i;
            t_dist = dist;
            break;
        }
    }
    
    // target_index_가 범위를 벗어났는지 확인
    if (target_index_ >= waypoints_.size() || target_index_ < 0) {
        ROS_WARN("Target Index Out of Range! Reset to 0");
        target_index_ = 0; // 혹은 return 0; 으로 안전하게 탈출
    }

	double steering_angle;
	double target_x = waypoints_[target_index_].pose.pose.position.x; 
	double target_y = waypoints_[target_index_].pose.pose.position.y;
    double cur_x = cur_pose_.pose.position.x; // 현 차량 위치
    double cur_y = cur_pose_.pose.position.y;
    double t_x = waypoints_[target_index_].pose.pose.position.x; // 목표 wp 위치
    double t_y = waypoints_[target_index_].pose.pose.position.y;
    double dx = t_x - cur_x; // 차량-목표wp 사이의 dx dy
    double dy = t_y - cur_y;
    double dd = sqrt(pow(dx, 2) + powf(dy, 2)); // 차량-목표wp 거리
    double temp_theta = atan2(dy,dx) * 180.0/M_PI; // 목표 wp 방향(도)

    double deg_alpha = (temp_theta - cur_course_); // temp_theta와 차량 yaw 차이
    if (deg_alpha <= -180.0) deg_alpha += 360.0; // |deg_alpha|>180인 경우의 좌우 보정
    else if(deg_alpha > 180.0) deg_alpha -= 360.0;

    double alpha = deg_alpha * M_PI/180.0; // alpha 라디안 변환
    if(is_backward_)  // 
        cur_course_ += -180.0 ? cur_course_ >= 180.0 : 180.0;
		// if(cur_course_ >= 180.0) cur_course_ -= 180.0;
		// else cur_course_ += 180.0;
	
	
    return atan2((2.0*WHEEL_BASE*sin(alpha) / lookahead_dist_), 1.0); // pure pursuit 조향각 계산 공식
}

