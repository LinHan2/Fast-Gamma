#include "input.h"
/**
 * RC_Data_t 构造函数
 * 功能：初始化遥控器数据结构的所有成员变量
 * 注意：在无遥控器模式下，参数初始化非常重要！
 */
RC_Data_t::RC_Data_t()
{
    // 初始化接收时间戳
    rcv_stamp = ros::Time(0);

    // 初始化上一次的模式和档位值
    last_mode = -1.0;
    last_gear = -1.0;

    is_hover_mode = true;        // 默认为悬停模式
    enter_hover_mode = false;    // 没有进入悬停模式
    is_command_mode = true;      // 默认为命令模式
    enter_command_mode = false;  // 没有进入命令模式
    toggle_reboot = false;       // 没有重启切换

    // 初始化所有通道值为0
    for (int i = 0; i < 4; ++i)
    {
        ch[i] = 0.0;  // 摇杆通道：[横滚, 俯仰, 油门, 偏航]
    }
}

/**
 * 遥控器数据输入处理函数
 * 
 * 功能：
 * 1. 解析MAVROS遥控器消息
 * 2. 进行通道值归一化和死区处理
 * 3. 处理飞行模式切换逻辑
 * 4. 检测模式变化和触发事件
 * 
 * @param pMsg MAVROS遥控器输入消息指针
 */
void RC_Data_t::feed(mavros_msgs::RCInConstPtr pMsg)
{
    // 保存原始消息和接收时间
    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    /* ========== 步骤1：处理摇杆通道值 ========== */
    for (int i = 0; i < 4; i++)
    {
        // 通道值归一化：从 [1000-2000] 映射到 [-1.0, 1.0]
        ch[i] = ((double)msg.channels[i] - 1500.0) / 500.0;
        
        // 死区处理：消除摇杆中位的抖动
        if (ch[i] > DEAD_ZONE)
            ch[i] = (ch[i] - DEAD_ZONE) / (1 - DEAD_ZONE);        // 正向缩放
        else if (ch[i] < -DEAD_ZONE)
            ch[i] = (ch[i] + DEAD_ZONE) / (1 - DEAD_ZONE);        // 负向缩放
        else
            ch[i] = 0.0;                                           // 死区内设为0
    }

    /* ========== 步骤2：处理开关通道值 ========== */
    // mode = ((double)msg.channels[8] - 1000.0) / 1000.0;    // 原始通道8（已注释）
    mode = ((double)msg.channels[4] - 1000.0) / 1000.0;       // 通道5：飞行模式开关
    gear = ((double)msg.channels[5] - 1000.0) / 1000.0;       // 通道6：档位开关
    reboot_cmd = ((double)msg.channels[7] - 1000.0) / 1000.0; // 通道8：重启命令开关

    // 检查通道值的有效性
    check_validity();

    /* ========== 步骤3：初始化上一次状态值 ========== */
    if (!have_init_last_mode)
    {
        have_init_last_mode = true;
        last_mode = mode;
    }
    if (!have_init_last_gear)
    {
        have_init_last_gear = true;
        last_gear = gear;
    }
    if (!have_init_last_reboot_cmd)
    {
        have_init_last_reboot_cmd = true;
        last_reboot_cmd = reboot_cmd;
    }

    /* ========== 步骤4：模式切换逻辑处理 ========== */
    
    // 🎯 逻辑1：悬停模式检测
    // 当模式开关从低位切换到高位时，进入悬停模式
    if (last_mode < API_MODE_THRESHOLD_VALUE && mode > API_MODE_THRESHOLD_VALUE)
        enter_hover_mode = true;
    else
        enter_hover_mode = false;

    // 当前是否处于悬停模式
    if (mode > API_MODE_THRESHOLD_VALUE)
        is_hover_mode = true;
    else
        is_hover_mode = false;

    // 🎯 逻辑2：命令模式检测（仅在悬停模式下有效）
    if (is_hover_mode)
    {
        // 当档位开关从低位切换到高位时，进入命令模式
        if (last_gear < GEAR_SHIFT_VALUE && gear > GEAR_SHIFT_VALUE)
            enter_command_mode = true;
        else if (gear < GEAR_SHIFT_VALUE)
            enter_command_mode = false;

        // 当前是否处于命令模式
        if (gear > GEAR_SHIFT_VALUE)
            is_command_mode = true;
        else
            is_command_mode = false;
    }

    // 🎯 逻辑3：重启命令检测（仅在非悬停且非命令模式下有效）
    if (!is_hover_mode && !is_command_mode)
    {
        // 当重启开关从低位切换到高位时，触发重启
        if (last_reboot_cmd < REBOOT_THRESHOLD_VALUE && reboot_cmd > REBOOT_THRESHOLD_VALUE)
            toggle_reboot = true;
        else
            toggle_reboot = false;
    }
    else
        toggle_reboot = false;

    /* ========== 步骤5：更新上一次状态值 ========== */
    last_mode = mode;
    last_gear = gear;
    last_reboot_cmd = reboot_cmd;
}

/**
 * 遥控器数据有效性检查
 * 
 * 功能：检查模式、档位、重启命令的数值是否在合理范围内
 */
void RC_Data_t::check_validity()
{
    // 检查所有开关值是否在 [-1.1, 1.1] 范围内
    if (mode >= -1.1 && mode <= 1.1 && gear >= -1.1 && gear <= 1.1 && reboot_cmd >= -1.1 && reboot_cmd <= 1.1)
    {
        // 数据有效，继续执行
    }
    else
    {
        // 数据无效，打印错误信息
        ROS_ERROR("RC data validity check fail. mode=%f, gear=%f, reboot_cmd=%f", mode, gear, reboot_cmd);
    }
}

/**
 * 检查摇杆是否回中
 * 
 * 功能：检测所有摇杆通道是否都回到中位
 * 用途：判断是否可以安全切换模式或执行某些操作
 * 
 * @return true: 所有通道都在中位, false: 至少有一个通道偏离中位
 */
bool RC_Data_t::check_centered()
{
    bool centered = abs(ch[0]) < 1e-5 && abs(ch[1]) < 1e-5 && abs(ch[2]) < 1e-5 && abs(ch[3]) < 1e-5;
    return centered;
}

/**
 * Odom_Data_t 构造函数
 * 
 * 功能：初始化里程计数据结构
 */
Odom_Data_t::Odom_Data_t()
{
    rcv_stamp = ros::Time(0);     // 初始化接收时间戳
    q.setIdentity();              // 四元数初始化为单位四元数
    recv_new_msg = false;         // 标记为未接收到新消息
};

/**
 * 里程计数据输入处理函数
 * 
 * 功能：
 * 1. 解析ROS导航里程计消息
 * 2. 提取位置、速度、姿态、角速度信息
 * 3. 处理机体坐标系速度（如果需要）
 * 4. 监控数据频率
 * 
 * @param pMsg 导航里程计消息指针
 */
void Odom_Data_t::feed(nav_msgs::OdometryConstPtr pMsg)
{
    ros::Time now = ros::Time::now();

    // 保存原始消息和状态
    msg = *pMsg;
    rcv_stamp = now;
    recv_new_msg = true;

    // 使用UAV工具函数提取里程计信息
    // p: 位置向量, v: 速度向量, q: 姿态四元数, w: 角速度向量
    uav_utils::extract_odometry(pMsg, p, v, q, w);

// 🔧 可选：机体坐标系速度处理
#ifdef VEL_IN_BODY 
    /* 
     * 如果里程计话题中的速度是相对于当前机体坐标系的，而不是世界坐标系
     * 则需要进行坐标系转换
     */
    Eigen::Quaternion<double> wRb_q(msg.pose.pose.orientation.w, 
                                   msg.pose.pose.orientation.x, 
                                   msg.pose.pose.orientation.y, 
                                   msg.pose.pose.orientation.z);
    Eigen::Matrix3d wRb = wRb_q.matrix();  // 机体到世界坐标系的旋转矩阵
    v = wRb * v;                           // 将机体坐标系速度转换为世界坐标系

    // 定期提醒用户启用了机体坐标系速度
    static int count = 0;
    if (count++ % 500 == 0)
        ROS_WARN("VEL_IN_BODY!!!");
#endif

    /* ========== 频率监控 ========== */
    static int one_min_count = 9999;
    static ros::Time last_clear_count_time = ros::Time(0.0);
    
    // 每秒检查一次频率
    if ( (now - last_clear_count_time).toSec() > 1.0 )
    {
        // 如果频率低于100Hz，发出警告
        if ( one_min_count < 100 )
        {
            ROS_WARN("ODOM frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

/**
 * ========== Imu_Data_t 类：IMU数据处理 ==========
 * 
 * 功能：处理惯性测量单元(IMU)数据，包括角速度、线性加速度、姿态
 */

/**
 * Imu_Data_t 构造函数
 */
Imu_Data_t::Imu_Data_t()
{
    rcv_stamp = ros::Time(0);
}

/**
 * IMU数据输入处理函数
 * 
 * 功能：
 * 1. 解析ROS IMU消息
 * 2. 提取角速度、线性加速度、姿态四元数
 * 3. 监控数据频率
 * 
 * @param pMsg IMU消息指针
 */
void Imu_Data_t::feed(sensor_msgs::ImuConstPtr pMsg)
{
    ros::Time now = ros::Time::now();

    // 保存原始消息和时间戳
    msg = *pMsg;
    rcv_stamp = now;

    // 提取角速度 [rad/s]
    w(0) = msg.angular_velocity.x;
    w(1) = msg.angular_velocity.y;
    w(2) = msg.angular_velocity.z;

    // 提取线性加速度 [m/s²]
    a(0) = msg.linear_acceleration.x;
    a(1) = msg.linear_acceleration.y;
    a(2) = msg.linear_acceleration.z;

    // 提取姿态四元数
    q.x() = msg.orientation.x;
    q.y() = msg.orientation.y;
    q.z() = msg.orientation.z;
    q.w() = msg.orientation.w;

    /* ========== 频率监控 ========== */
    static int one_min_count = 9999;
    static ros::Time last_clear_count_time = ros::Time(0.0);
    
    // 每秒检查一次频率
    if ( (now - last_clear_count_time).toSec() > 1.0 )
    {
        // 如果频率低于100Hz，发出警告
        if ( one_min_count < 100 )
        {
            ROS_WARN("IMU frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

/**
 * ========== State_Data_t 类：飞控状态数据处理 ==========
 * 
 * 功能：处理MAVROS飞控状态信息（解锁状态、飞行模式等）
 */

State_Data_t::State_Data_t()
{
}

/**
 * 飞控状态数据输入处理函数
 * 
 * @param pMsg MAVROS状态消息指针
 */
void State_Data_t::feed(mavros_msgs::StateConstPtr pMsg)
{
    // 保存当前飞控状态（包含armed状态、模式信息等）
    current_state = *pMsg;
}

/**
 * ========== ExtendedState_Data_t 类：扩展状态数据处理 ==========
 * 
 * 功能：处理MAVROS扩展状态信息（起降状态等）
 */

ExtendedState_Data_t::ExtendedState_Data_t()
{
}

/**
 * 扩展状态数据输入处理函数
 * 
 * @param pMsg MAVROS扩展状态消息指针
 */
void ExtendedState_Data_t::feed(mavros_msgs::ExtendedStateConstPtr pMsg)
{
    // 保存当前扩展状态（包含起降状态、VTOL状态等）
    current_extended_state = *pMsg;
}

/**
 * ========== Command_Data_t 类：位置命令数据处理 ==========
 * 
 * 功能：处理上位机发送的位置控制命令
 * 这就是我们要找的 position_cmd 接收接口！
 */

Command_Data_t::Command_Data_t()
{
    rcv_stamp = ros::Time(0);
}

/**
 * 位置命令数据输入处理函数
 * 
 * 功能：
 * 1. 解析位置命令消息
 * 2. 提取位置、速度、加速度、急动度、偏航角信息
 * 3. 进行角度归一化处理
 * 
 * 📍 这就是 position_cmd 话题的接收接口！
 * 消息类型：quadrotor_msgs::PositionCommand
 * 
 * @param pMsg 位置命令消息指针
 */
void Command_Data_t::feed(quadrotor_msgs::PositionCommandConstPtr pMsg)
{
    // 保存原始消息和接收时间
    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    // 提取期望位置 [m]
    p(0) = msg.position.x;
    p(1) = msg.position.y;
    p(2) = msg.position.z;

    // 提取期望速度 [m/s]
    v(0) = msg.velocity.x;
    v(1) = msg.velocity.y;
    v(2) = msg.velocity.z;

    // 提取期望加速度 [m/s²]
    a(0) = msg.acceleration.x;
    a(1) = msg.acceleration.y;
    a(2) = msg.acceleration.z;

    // 提取期望急动度 [m/s³]
    j(0) = msg.jerk.x;
    j(1) = msg.jerk.y;
    j(2) = msg.jerk.z;

    // 调试输出（已注释）
    // std::cout << "j1=" << j.transpose() << std::endl;

    // 提取期望偏航角并进行角度归一化 [-π, π]
    yaw = uav_utils::normalize_angle(msg.yaw);
    yaw_rate = msg.yaw_dot;  // 期望偏航角速度 [rad/s]
}

/**
 * ========== Battery_Data_t 类：电池数据处理 ==========
 * 
 * 功能：处理电池状态信息，包括电压、电量百分比
 */

Battery_Data_t::Battery_Data_t()
{
    rcv_stamp = ros::Time(0);
}

/**
 * 电池数据输入处理函数
 * 
 * 功能：
 * 1. 计算总电压（单体电压求和）
 * 2. 应用低通滤波平滑电压读数
 * 3. 定期报告电池状态
 * 4. 低电量警告
 * 
 * @param pMsg 电池状态消息指针
 */
void Battery_Data_t::feed(sensor_msgs::BatteryStateConstPtr pMsg)
{
    // 保存原始消息和时间戳
    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    // 计算总电压（所有单体电压之和）
    double voltage = 0;
    for (size_t i = 0; i < pMsg->cell_voltage.size(); ++i)
    {
        voltage += pMsg->cell_voltage[i];
    }
    
    // 简单低通滤波器：volt = 0.8 * old_volt + 0.2 * new_volt
    // 因为单体电压的更新频率更高，所以使用单体电压数据
    volt = 0.8 * volt + 0.2 * voltage;

    // 备选方案：使用总电压（已注释）
    // volt = 0.8 * volt + 0.2 * pMsg->voltage;
    
    // 电池电量百分比
    percentage = pMsg->percentage;

    /* ========== 电池状态报告 ========== */
    static ros::Time last_print_t = ros::Time(0);
    
    if (percentage > 0.05)  // 电量大于5%
    {
        // 每50秒报告一次正常状态
        if ((rcv_stamp - last_print_t).toSec() > 50)
        {
            ROS_INFO("[px4ctrl] Voltage=%.3f, percentage=%.3f", volt, percentage);
            last_print_t = rcv_stamp;
        }
    }
    else  // 电量小于等于5%
    {
        // 每1秒报告一次危险状态
        if ((rcv_stamp - last_print_t).toSec() > 1)
        {
            // 危险低电量警告（已注释，可能太频繁）
            // ROS_ERROR("[px4ctrl] Dangerous! voltage=%.3f, percentage=%.3f", volt, percentage);
            last_print_t = rcv_stamp;
        }
    }
}

/**
 * ========== Takeoff_Land_Data_t 类：起降命令数据处理 ==========
 * 
 * 功能：处理起飞和降落命令
 */

Takeoff_Land_Data_t::Takeoff_Land_Data_t()
{
    rcv_stamp = ros::Time(0);
}

/**
 * 起降命令数据输入处理函数
 * 
 * 功能：
 * 1. 接收起飞/降落命令
 * 2. 设置触发标志
 * 3. 保存命令类型
 * 
 * @param pMsg 起降命令消息指针
 */
void Takeoff_Land_Data_t::feed(quadrotor_msgs::TakeoffLandConstPtr pMsg)
{
    // 保存原始消息和时间戳
    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    // 设置触发标志
    triggered = true;
    
    // 保存起降命令类型（起飞/降落）
    takeoff_land_cmd = pMsg->takeoff_land_cmd;
}
