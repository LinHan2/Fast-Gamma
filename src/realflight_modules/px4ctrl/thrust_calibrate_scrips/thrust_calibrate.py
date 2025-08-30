#!/usr/bin/env python2
# -*- coding: utf-8 -*-

"""
推力校准脚本 - 用于建立推力指令与电池电压的映射关系

功能说明：
1. 记录飞控发送的推力指令 (AttitudeTarget.thrust)
2. 同时记录对应的电池电压值
3. 分析推力指令与电池电压的关系，用于推力模型校准
4. 将数据保存到CSV文件中供后续分析

使用场景：
- 用于校准 thrust_model 参数中的 K1, K2, K3 系数
- 建立准确的推力-电压映射模型
- 提高高度控制精度
"""

import numpy as np
import rospy
import csv
import time
import rospkg
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from mavros_msgs.msg import AttitudeTarget


class ThrustCalibration:
    """推力校准类 - 负责收集和分析推力校准数据"""

    def __init__(self):
        """初始化校准器，设置参数和数据缓存"""

        # ========== 参数加载 ==========
        # 数据平均时间间隔 (秒) - 每隔这个时间记录一次平均值
        self.time_average_interval = float(
            rospy.get_param('~time_interval', 1.0))
        
        # 最低电池电压阈值 (V) - 低于此值停止校准
        self.vbat_min = float(
            rospy.get_param('~min_battery_voltage', 13.2))
        
        # 无人机质量 (kg) - 用于推力计算
        self.mass_kg = float(
            rospy.get_param('~mass_kg', 1.0))

        # ========== 数据缓存数组 ==========
        # 电压缓存 - 存储当前时间间隔内的所有电压采样
        self.volt_buf = np.array([])
        # 电压记录 - 存储每个时间间隔的平均电压值
        self.volt_records = np.array([])
        # 推力指令缓存 - 存储当前时间间隔内的所有推力指令
        self.cmd_buf = np.array([])
        # 推力指令记录 - 存储每个时间间隔的平均推力指令
        self.cmd_records = np.array([])
        # 上次记录时间戳
        self.last_records_t = rospy.get_rostime()

        # ========== 状态标志 ==========
        # 开始触发计数 - 0:未开始, 1:正在记录, >=2:停止记录
        self.count_start_trigger_received = 0

        # ========== ROS订阅器设置 ==========
        # 订阅电池状态 - 获取电压数据
        self.bat_sub = rospy.Subscriber(
            "/mavros/battery", BatteryState, self.battery_voltage_cb)
        
        # 订阅推力指令 - 获取控制器发送的推力值
        rospy.Subscriber(
            "/mavros/setpoint_raw/attitude", AttitudeTarget, self.thrust_commands_cb)
        
        # 订阅轨迹触发器 - 控制校准的开始和结束
        rospy.Subscriber(
            "/traj_start_trigger", PoseStamped, self.start_trigger_cb)

    def battery_voltage_cb(self, msg):
        """
        电池电压回调函数
        
        功能：
        1. 收集电池电压数据到缓存
        2. 定期计算平均值并记录
        3. 检查停止条件（触发次数或低电压）
        
        参数：
        msg (BatteryState): 包含电池电压信息的消息
        """

        # 如果校准未开始，直接返回
        if (self.count_start_trigger_received == 0):
            return

        # 将当前电压值添加到缓存
        self.volt_buf = np.append(
            self.volt_buf, np.array([msg.voltage]), axis=0)

        # ========== 定期记录平均数据 ==========
        cur_t = rospy.get_rostime()
        # 检查是否到了记录时间间隔
        if ((cur_t - self.last_records_t).to_sec() > self.time_average_interval):
            self.last_records_t = cur_t
            
            # 计算并记录电压平均值
            self.volt_records = np.append(
                self.volt_records, np.array([np.mean(self.volt_buf)]), axis=0)
            self.volt_buf = np.array([])  # 清空电压缓存
            
            # 计算并记录推力指令平均值
            self.cmd_records = np.append(
                self.cmd_records, np.array([np.mean(self.cmd_buf)]), axis=0)
            self.cmd_buf = np.array([])  # 清空推力缓存
            
            # 打印当前记录的数据点
            print("volt=", self.volt_records[-1], " thr=", self.cmd_records[-1])

        # ========== 检查停止条件 ==========
        # 条件1: 收到第二次触发信号 (手动停止)
        # 条件2: 电池电压低于最小值 (自动停止)
        if ((self.count_start_trigger_received >= 2) or 
            (self.volt_records.size != 0 and self.volt_records[-1] < self.vbat_min)):
            # 计算校准参数并保存数据
            self.cal_and_save_data()
            # 注销电池订阅器，停止数据收集
            self.bat_sub.unregister()

    def thrust_commands_cb(self, msg):
        """
        推力指令回调函数
        
        功能：
        1. 收集控制器发送的推力指令
        2. 将推力值添加到缓存中等待平均计算
        
        参数：
        msg (AttitudeTarget): 包含推力指令的姿态目标消息
        """

        # 如果校准未开始，直接返回
        if (self.count_start_trigger_received == 0):
            return

        # 将推力指令添加到缓存
        self.cmd_buf = np.append(self.cmd_buf, np.array([msg.thrust]), axis=0)
        # 实时打印推力指令值
        print(msg.thrust)

    def start_trigger_cb(self, msg):
        """
        开始触发回调函数
        
        功能：
        1. 控制校准过程的开始和结束
        2. 第一次触发：开始记录数据
        3. 第二次触发：停止记录数据
        
        参数：
        msg (PoseStamped): 触发信号消息
        """

        self.count_start_trigger_received += 1
        
        if(self.count_start_trigger_received == 1):
            rospy.loginfo("开始记录推力校准数据...")
        if(self.count_start_trigger_received > 1):
            rospy.loginfo("停止记录推力校准数据...")

    def cal_and_save_data(self):
        """
        计算校准参数并保存数据
        
        功能：
        1. 整理收集到的推力指令和电压数据
        2. 将数据保存到CSV文件中
        3. 添加时间戳和质量信息作为元数据
        
        输出文件格式：
        - 文件位置: px4ctrl/thrust_calibrate_scrips/data.csv
        - 内容: 时间戳, 质量, 推力指令序列, 电压序列
        """
        rospy.loginfo("正在存储校准数据...")

        # 将推力指令和电压数据堆叠成二维数组
        # 第一行：推力指令序列
        # 第二行：对应的电压序列
        data_stack = np.vstack((self.cmd_records, self.volt_records))
        data = [tuple(x) for x in data_stack.tolist()]

        # 获取px4ctrl包的路径，构建数据文件路径
        rospack = rospkg.RosPack()
        filedir = rospack.get_path(
            'px4ctrl')+'/thrust_calibrate_scrips/data.csv'
        
        # 以追加模式打开CSV文件
        f = open(filedir, 'a')
        writer = csv.writer(f)
        
        # 写入元数据：时间戳、质量、数据说明
        writer.writerow(((time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())),
                         'mass(kg):', self.mass_kg, 'commands', 'voltage'))
        
        # 写入实际的推力-电压数据对
        writer.writerows(data)
        f.close()

        rospy.loginfo("数据已保存到: " + filedir)


if __name__ == '__main__':
    """
    主程序入口
    
    使用方法：
    1. 启动此脚本: rosrun px4ctrl thrust_calibrate.py
    2. 启动飞控系统，切换到AUTO_HOVER模式
    3. 脚本会自动开始记录推力指令和电压数据
    4. 电池电压降低或手动停止时结束校准
    
    校准原理：
    - 记录不同推力指令下的电池电压变化
    - 用于建立推力模型: F = K1 * V^K2 * (K3*u^2 + (1-K3)*u)
    - 其中 F=推力, V=电压, u=推力指令(0-1)
    """

    try:
        rospy.init_node("thrust_calibration")

        thrust_calibration = ThrustCalibration()
        rospy.loginfo("推力校准器已启动，等待触发信号...")
        rospy.loginfo("使用说明:")
        rospy.loginfo("1. 确保无人机已连接并处于AUTO_HOVER模式")
        rospy.loginfo("2. 移动油门杆测试不同推力值")
        rospy.loginfo("3. 校准将在低电压或手动停止时结束")

        rospy.spin()

    except rospy.ROSInterruptException:
        rospy.loginfo("推力校准程序被中断")
