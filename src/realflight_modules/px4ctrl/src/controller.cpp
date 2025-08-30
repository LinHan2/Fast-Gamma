#include "controller.h"

using namespace std;

/**
 * 从四元数转换为偏航角
 * 
 * 功能：提取四元数中的偏航角分量
 * 算法：使用四元数到欧拉角的转换公式
 * 
 * @param q 输入的四元数 (w, x, y, z)
 * @return 偏航角 (弧度，绕Z轴旋转)
 */
double LinearControl::fromQuaternion2yaw(Eigen::Quaterniond q)
{
    // 四元数到偏航角的转换公式
    // yaw = atan2(2*(qx*qy + qw*qz), qw² + qx² - qy² - qz²)
    double yaw = atan2(2 * (q.x()*q.y() + q.w()*q.z()), 
                      q.w()*q.w() + q.x()*q.x() - q.y()*q.y() - q.z()*q.z());
    return yaw;
}

/**
 * 线性控制器构造函数
 * 
 * 功能：初始化控制器并设置推力映射参数
 * 
 * @param param 控制器参数配置引用
 */
LinearControl::LinearControl(Parameter_t &param) : param_(param)
{
    // 初始化推力映射参数
    // 设置初始的推力到加速度转换系数
    resetThrustMapping();
}

/**
 * 核心控制函数：计算期望推力和姿态指令
 * 
 * 控制算法：几何控制器 (Geometric Controller)
 * 控制架构：位置控制器 → 期望加速度 → 推力+姿态指令
 * 
 * 算法流程：
 * 1. 使用PD控制律计算期望加速度
 * 2. 将期望加速度分解为推力大小和姿态方向
 * 3. 应用姿态补偿处理传感器偏差
 * 4. 记录推力历史用于在线参数估计
 * 
 * @param des 期望状态（位置、速度、加速度、偏航角）
 * @param odom 当前里程计状态（位置、速度、姿态）
 * @param imu IMU数据（姿态、角速度）
 * @param u 输出控制指令（推力、期望姿态）
 * @return 调试信息消息
 */
quadrotor_msgs::Px4ctrlDebug
LinearControl::calculateControl(const Desired_State_t &des,
    const Odom_Data_t &odom,
    const Imu_Data_t &imu, 
    Controller_Output_t &u)
{
    /* ========== 步骤1：计算期望加速度 ========== */
    
    // 初始化期望加速度向量
    Eigen::Vector3d des_acc(0.0, 0.0, 0.0);
    // 加载PD控制器增益参数
    Eigen::Vector3d Kp, Kv;
    Kp << param_.gain.Kp0, param_.gain.Kp1, param_.gain.Kp2;  // 位置比例增益 [X, Y, Z]
    Kv << param_.gain.Kv0, param_.gain.Kv1, param_.gain.Kv2;  // 速度比例增益 [X, Y, Z]
    
    // PD控制律：期望加速度 = 前馈 + 速度反馈 + 位置反馈
    // des_acc = a_ff + Kv*(v_des - v_actual) + Kp*(p_des - p_actual)
    des_acc = des.a + Kv.asDiagonal() * (des.v - odom.v) + Kp.asDiagonal() * (des.p - odom.p);
    
    // 添加重力补偿（Z轴向上为正，补偿重力向下的作用）
    des_acc += Eigen::Vector3d(0, 0, param_.gra);

    /* ========== 步骤2：计算推力大小 ========== */
    
    // 将期望Z轴加速度转换为归一化推力指令 [0-1]
    // 使用在线估计的推力到加速度映射系数
    u.thrust = computeDesiredCollectiveThrustSignal(des_acc);

    /* ========== 步骤3：计算期望姿态角度 ========== */
    
    double roll, pitch, yaw, yaw_imu;
    
    // 获取当前里程计的偏航角
    double yaw_odom = fromQuaternion2yaw(odom.q);
    double sin = std::sin(yaw_odom);
    double cos = std::cos(yaw_odom);
    
    // 根据期望加速度计算期望的横滚角和俯仰角
    // 这里将期望加速度从世界坐标系投影到当前偏航角下的机体坐标系
    // 推导逻辑：
    // - 期望加速度向量在水平面的分量决定了需要的倾斜方向
    // - roll控制左右倾斜，pitch控制前后倾斜
    // - 需要考虑当前偏航角的影响
    roll = (des_acc(0) * sin - des_acc(1) * cos) / param_.gra;   // 横滚角（绕X轴）
    pitch = (des_acc(0) * cos + des_acc(1) * sin) / param_.gra;  // 俯仰角（绕Y轴）
    
    // 注释掉的代码：也可以从期望状态直接获取偏航角
    // yaw = fromQuaternion2yaw(des.q);
    
    // 获取IMU当前偏航角（用于姿态补偿）
    yaw_imu = fromQuaternion2yaw(imu.q);

    /* ========== 步骤4：构造期望姿态四元数 ========== */
    
    // 注释掉的旧版本四元数构造（旋转顺序：Z-X-Y）
    // Eigen::Quaterniond q = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())
    //   * Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())
    //   * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY());
    
    // 当前版本：构造期望姿态四元数（旋转顺序：Z-Y-X，即偏航-俯仰-横滚）
    // 这是航空工业标准的欧拉角旋转顺序
    Eigen::Quaterniond q = Eigen::AngleAxisd(des.yaw, Eigen::Vector3d::UnitZ())    // 先绕Z轴旋转（偏航）
                         * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())      // 再绕Y轴旋转（俯仰）
                         * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());      // 最后绕X轴旋转（横滚）

    /* ========== 步骤5：应用姿态补偿 ========== */
    
    // 姿态补偿公式：u.q = q_imu * q_odom^(-1) * q_desired
    // 
    // 补偿逻辑：
    // - q_desired: 基于里程计坐标系计算的期望姿态
    // - q_odom^(-1): 里程计姿态的逆，用于坐标系转换
    // - q_imu: IMU当前姿态，提供真实的姿态基准
    // 
    // 这样可以补偿里程计和IMU之间的姿态偏差
    u.q = imu.q * odom.q.inverse() * q;

    /* ========== 步骤6：填充调试信息 ========== */
    
    // 注释掉的位置调试信息
    // debug_msg_.des_p_x = des.p(0);
    // debug_msg_.des_p_y = des.p(1);
    // debug_msg_.des_p_z = des.p(2);
    
    // 期望速度调试信息
    debug_msg_.des_v_x = des.v(0);
    debug_msg_.des_v_y = des.v(1);
    debug_msg_.des_v_z = des.v(2);
    
    // 期望加速度调试信息
    debug_msg_.des_a_x = des_acc(0);
    debug_msg_.des_a_y = des_acc(1);
    debug_msg_.des_a_z = des_acc(2);
    
    // 期望姿态四元数调试信息
    debug_msg_.des_q_x = u.q.x();
    debug_msg_.des_q_y = u.q.y();
    debug_msg_.des_q_z = u.q.z();
    debug_msg_.des_q_w = u.q.w();
    
    // 期望推力调试信息
    debug_msg_.des_thr = u.thrust;

    /* ========== 步骤7：推力历史数据管理 ========== */
    
    // 将当前推力指令和时间戳存入历史队列
    // 用于推力模型的在线估计算法
    timed_thrust_.push(std::pair<ros::Time, double>(ros::Time::now(), u.thrust));
    
    // 限制队列大小，保持最近100个数据点
    // 避免内存无限增长
    while (timed_thrust_.size() > 100)
    {
        timed_thrust_.pop();
    }
    
    return debug_msg_;
}

/**
 * 计算期望的集合推力信号（归一化推力百分比）
 * 
 * 功能：将期望的Z轴加速度转换为无人机推力指令
 * 
 * 推力模型：thrust_percentage = desired_z_acceleration / thrust_to_acceleration_ratio
 * 其中 thr2acc_ 是通过在线估计得到的推力到加速度转换系数
 * 
 * @param des_acc 期望加速度向量 [ax, ay, az]，单位：m/s²
 * @return 归一化推力百分比 [0-1]，0表示无推力，1表示最大推力
 */
double LinearControl::computeDesiredCollectiveThrustSignal(const Eigen::Vector3d &des_acc)
{
    double throttle_percentage(0.0);
    
    // 使用推力到加速度的映射系数计算推力百分比
    // thr2acc_ 的物理意义：单位推力指令能产生的Z轴加速度 (m/s²)
    // 因此：推力百分比 = 期望加速度 / 满推力产生的加速度
    throttle_percentage = des_acc(2) / thr2acc_;

    return throttle_percentage;
}

/**
 * 推力模型在线估计函数
 * 
 * 功能：使用递归最小二乘法（RLS）实时估计推力到加速度的映射关系
 * 
 * 算法特点：
 * - 使用遗忘因子 rho2_ 来适应时变参数
 * - 选择35-45ms前的数据来补偿系统延迟
 * - 实时更新推力映射系数 thr2acc_
 * 
 * 模型方程：estimated_acceleration_z = thr2acc_ * thrust_command
 * 
 * 延迟补偿原理：
 * - 推力指令发出后，需要一定时间才能在加速度传感器上体现
 * - 选择35-45ms前的推力指令与当前加速度进行匹配
 * - 这个延迟包括：指令传输 + 电机响应 + 传感器延迟
 * 
 * @param est_a 估计的加速度向量（通常来自IMU或状态估计器）
 * @param param 控制器参数配置
 * @return true: 成功更新模型参数, false: 没有合适的数据
 */
bool LinearControl::estimateThrustModel(const Eigen::Vector3d &est_a, const Parameter_t &param)
{
    ros::Time t_now = ros::Time::now();
    
    // 遍历推力历史队列，寻找合适时间窗口的数据点
    while (timed_thrust_.size() >= 1)
    {
        // 获取队列前端的时间-推力对（最旧的数据）
        std::pair<ros::Time, double> t_t = timed_thrust_.front();
        double time_passed = (t_now - t_t.first).toSec();
        
        // 数据太老（超过45ms），丢弃
        if (time_passed > 0.045) // 45ms
        {
            // printf("continue, time_passed=%f\n", time_passed);
            timed_thrust_.pop();
            continue;
        }
        
        // 数据太新（小于35ms），等待更多延迟，退出函数
        if (time_passed < 0.035) // 35ms
        {
            // printf("skip, time_passed=%f\n", time_passed);
            return false;
        }

        /************************************************************/
        /* 带遗忘因子的递归最小二乘算法 (Recursive Least Squares)  */
        /************************************************************/
        
        double thr = t_t.second;  // 35-45ms前的推力指令
        timed_thrust_.pop();      // 使用后从队列中移除
        
        /***************************************/
        /* 模型: est_a(2) = thr2acc_ * thr     */
        /* 即: Z轴加速度 = 推力系数 * 推力指令  */
        /***************************************/
        
        // RLS算法更新步骤
        double gamma = 1 / (rho2_ + thr * P_ * thr);              // 增益分母（归一化因子）
        double K = gamma * P_ * thr;                              // 卡尔曼增益
        thr2acc_ = thr2acc_ + K * (est_a(2) - thr * thr2acc_);   // 参数更新（预测误差修正）
        P_ = (1 - K * thr) * P_ / rho2_;                         // 协方差矩阵更新（不确定性更新）
        
        // 调试输出（已注释）
        // printf("%6.3f,%6.3f,%6.3f,%6.3f\n", thr2acc_, gamma, K, P_);
        // fflush(stdout);

        // 可选：将估计的系数添加到调试消息
        // debug_msg_.thr2acc = thr2acc_;
        
        return true;  // 成功更新一次参数
    }
    return false;  // 队列为空，无法更新
}

/**
 * 重置推力映射参数
 * 
 * 功能：将推力到加速度的映射系数重置为初始估计值
 * 
 * 初始估计逻辑：
 * - 悬停时：推力指令 * thr2acc_ = 重力加速度
 * - 因此：thr2acc_ = 重力加速度 / 悬停推力百分比
 * 
 * 例如：
 * - 重力加速度 = 9.81 m/s²
 * - 悬停推力百分比 = 0.4 (40%)
 * - 初始 thr2acc_ = 9.81 / 0.4 = 24.525 m/s²
 * 
 * 物理意义：100%推力指令能产生24.525 m/s²的加速度
 */
void LinearControl::resetThrustMapping(void)
{
    // 基于悬停推力百分比计算初始推力到加速度映射系数
    thr2acc_ = param_.gra / param_.thr_map.hover_percentage;
    
    // 重置RLS算法的协方差矩阵（设置大的初始不确定性）
    // 大的P值表示对初始估计的信心较低，算法会快速学习
    P_ = 1e6;
}







