#ifndef CIRCULAR_TRAJECTORY_H
#define CIRCULAR_TRAJECTORY_H
#include <quadrotor_msgs/PositionCommand.h>
#include <geometry_msgs/PoseStamped.h>
#include <math.h>

// 轨迹基类
class Trajectory {      
public:
    virtual quadrotor_msgs::PositionCommand calculate_pose(double time) = 0;
};

// 圆形轨迹
class CircularTrajectory : public Trajectory {
            
            
   
    double radius, center_x, center_y, altitude, angular_velocity;

public:
    CircularTrajectory(double r, double x, double y, double z, double w)
        : radius(r), center_x(x), center_y(y), altitude(z), angular_velocity(w) {
            
            
      }

   quadrotor_msgs::PositionCommand calculate_pose(double time) override {
        quadrotor_msgs::PositionCommand pose;
        double theta = angular_velocity * time;
        pose.position.x = center_x + radius * cos(theta);
        pose.position.y = center_y + radius * sin(theta);
        pose.position.z = altitude;
        return pose;
    }
};
#endif // CIRCULAR_TRAJECTORY_H
