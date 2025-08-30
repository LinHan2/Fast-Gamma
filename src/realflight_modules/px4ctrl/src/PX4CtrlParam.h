#ifndef __PX4CTRLPARAM_H
#define __PX4CTRLPARAM_H

#include <ros/ros.h>

class Parameter_t
{
public:
	struct Gain
	{
		double Kp0, Kp1, Kp2;
		double Kv0, Kv1, Kv2;
		double Kvi0, Kvi1, Kvi2;
		double Kvd0, Kvd1, Kvd2;
		double KAngR, KAngP, KAngY;
	};

	struct RotorDrag
	{
		double x, y, z; //各轴阻力系数补偿螺旋桨在侧向和垂直方向的阻力
		double k_thrust_horz;//水平推力系数，建模倾斜飞行时的推力损失
	};

	struct MsgTimeout//消息超时配置结构体，定义各种ros消息的超市时间用于安全检查
	{
		double odom;
		double rc;
		double cmd;
		double imu;
		double bat;
	};

	struct ThrustMapping//推力映射参数结构体，三次多项式actual_thrust = K1*cmd + K2*cmd² + K3*cmd³
	{
		bool print_val;
		double K1;
		double K2;
		double K3;
		bool accurate_thrust_model;
		double hover_percentage;
	};

	struct RCReverse
	{
		bool roll;
		bool pitch;
		bool yaw;
		bool throttle;
	};

	struct AutoTakeoffLand
	{
		bool enable;
		bool enable_auto_arm;
		bool no_RC;
		double height;
		double speed;
	};

	Gain gain;
	RotorDrag rt_drag;
	MsgTimeout msg_timeout;
	RCReverse rc_reverse;
	ThrustMapping thr_map;
	AutoTakeoffLand takeoff_land;

	int pose_solver;//位置求解器类型
	double mass;//无人机质量
	double gra;//重力加速度
	double max_angle;//最大倾斜角度
	double ctrl_freq_max;//最大控制频率
	double max_manual_vel;//最大手动速度
	double low_voltage;//低电压阈值
	bool use_bodyrate_ctrl;//是否使用机体速度控制
	// bool print_dbg;
	Parameter_t();//构造函数
	void config_from_ros_handle(const ros::NodeHandle &nh);//构造
	void config_full_thrust(double hov);

private:
	template <typename TName, typename TVal>
	void read_essential_param(const ros::NodeHandle &nh, const TName &name, TVal &val)
	{
		if (nh.getParam(name, val))
		{
			// pass
		}
		else
		{
			ROS_ERROR_STREAM("Read param: " << name << " failed.");
			ROS_BREAK();
		}
	};
};

#endif