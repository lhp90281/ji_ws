#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <algorithm>

namespace j1_controllers
{

/**
 * @brief 通用并联机构运动学计算类
 * 
 * 支持腰部和踝部的2自由度并联机构。
 * 实现了逆运动学(IK)、正运动学(FK)和雅可比矩阵计算。
 * 参考论文: "On the Comprehensive Kinematics Analysis of a Humanoid Parallel Ankle Mechanism"
 */
class ParallelKinematics
{
public:
  /**
   * @brief 默认构造函数 (使用踝部参数)
   * 用户需要手动调用 setParameters() 设置正确的参数
   */
  ParallelKinematics()
  {
    // 默认使用踝部参数（用户需要自己填写正确值）
    initializeAnkleParameters();
  }
  
  /**
   * @brief 指定类型构造函数
   * @param joint_type "waist" 或 "ankle"
   */
  explicit ParallelKinematics(const std::string& joint_type)
  {
    if (joint_type == "waist") {
      initializeWaistParameters();
    } else {
      initializeAnkleParameters();
    }
  }

private:
  /**
   * @brief 初始化踝部参数 (待用户填写)
   */
  void initializeAnkleParameters()
  {
    // 基准点
    h0_ << 0.0, 0.0, -0.017;
    
    // 电机安装点 (A点)
    ra01_ << 0.0445, 0.045, 0.035;
    ra02_ << 0.0445, -0.045, 0.035;
    
    // 摇杆连接点初始位置 (B点初始)
    rb01_ << 0.0445, 0.015, 0.035;
    rb02_ << 0.0445, -0.015, 0.035;
    
    // 计算摇杆长度
    lbar1_ = (rb01_ - ra01_).norm();
    lbar2_ = (rb02_ - ra02_).norm();
    
    // 平台连接点 (C点)
    constexpr double cz = -0.035;
    lspace_ = 0.03;
    rc01_ << 0.0445, lspace_ * 0.5, cz;
    rc02_ << 0.0445, -lspace_ * 0.5, cz;
    hc01_ = rc01_ - h0_;
    hc02_ = rc02_ - h0_;
    
    // 计算连杆长度
    lrod1_ = (rb01_ - rc01_).norm();
    lrod2_ = (rb02_ - rc02_).norm();
    
    // 末端点 (E点)
    re01_ << -0.0445, lspace_ * 0.5, cz;
    re02_ << -0.0445, -lspace_ * 0.5, cz;
    he01_ = re01_ - h0_;
    he02_ = re02_ - h0_;
    
    // 摇杆在自身坐标系中的向量
    rab01_y_ << 0.0, -lbar1_, 0.0;
    rab02_y_ << 0.0, lbar2_, 0.0;
    
    // 电机零位偏置
    m01_ = 0.0;
    m02_ = 0.0;
    
    // 关节角度范围 (±30°)
    pitch_range_min_ = -0.5236;
    pitch_range_max_ = 0.5236;
    roll_range_min_ = -0.5236;
    roll_range_max_ = 0.5236;
  }
  
  /**
   * @brief 初始化腰部参数 (用户需要根据Python脚本填写)
   * 
   * TODO: 请根据 parallelJoint_g1.py 中的腰部参数填写以下数值
   */
  void initializeWaistParameters()
  {
    // 基准点
    h0_ << 0.0, 0.0, 0.0;
    
    // ========== 以下参数需要用户填写 ==========
    
    // 电机安装点 (A点) - 从 self.ra01, self.ra02 复制
    ra01_ << 0.0445, 0.045, 0.035;
    ra02_ << 0.0445, -0.045, 0.035;
    
    // 摇杆连接点初始位置 (B点初始) - 从 self.rb01, self.rb02 复制
    rb01_ << 0.0445, 0.015, 0.035;
    rb02_ << 0.0445, -0.015, 0.035;
    
    // 计算摇杆长度
    lbar1_ = (rb01_ - ra01_).norm();
    lbar2_ = (rb02_ - ra02_).norm();
    
    // 平台连接点 (C点) - 从 self.rc01, self.rc02 复制
    constexpr double cz = -0.035;
    lspace_ = 0.03;
    
    rc01_ << 0.0445, lspace_ * 0.5, cz;
    rc02_ << 0.0445, -lspace_ * 0.5, cz;
    hc01_ = rc01_ - h0_;
    hc02_ = rc02_ - h0_;
    
    // 计算连杆长度
    lrod1_ = (rb01_ - rc01_).norm();
    lrod2_ = (rb02_ - rc02_).norm();
    
    // 末端点 (E点) - 从 self.re01, self.re02 复制
    re01_ << 0.0, lspace_ * 0.5, cz;  // TODO: 检查x坐标
    re02_ << 0.0, -lspace_ * 0.5, cz;  // TODO: 检查x坐标
    he01_ = re01_ - h0_;
    he02_ = re02_ - h0_;
    
    // 摇杆在自身坐标系中的向量
    rab01_y_ << 0.0, -lbar1_, 0.0;
    rab02_y_ << 0.0, lbar2_, 0.0;
    
    // 电机零位偏置 - 从 self.m01, self.m02 复制
    m01_ = 0.0;  // TODO: 填写
    m02_ = 0.0;  // TODO: 填写
    
    // 关节角度范围 - 从 self.pitch_range, self.roll_range 复制
    pitch_range_min_ = -0.5236;  // TODO: 检查范围
    pitch_range_max_ = 0.5236;
    roll_range_min_ = -0.5236;
    roll_range_max_ = 0.5236;
    
    // ========== 参数填写完毕 ==========
  }

public:
  /**
   * @brief 逆运动学求解
   * 
   * @param pitch 俯仰角 (弧度)
   * @param roll 横滚角 (弧度)
   * @param theta1 输出: 电机1角度 (弧度)
   * @param theta2 输出: 电机2角度 (弧度)
   * @return true 求解成功, false 求解失败(超出工作空间)
   */
  bool inverseKinematics(double pitch, double roll, double& theta1, double& theta2) const
  {
    // 计算旋转矩阵
    const Eigen::Matrix3d R_foot = computeRotationMatrix(pitch, roll);
    const Eigen::Vector3d rh = computeRyMatrix(pitch) * h0_;
    
    // 求解电机1
    const Eigen::Vector3d rc1 = rh + R_foot * hc01_;
    const Eigen::Vector3d rac1 = rc1 - ra01_;
    
    const double a1 = rac1(1);
    const double b1 = rac1(2);
    const double c1 = (lrod1_ * lrod1_ - rac1.squaredNorm() - lbar1_ * lbar1_) / (2.0 * lbar1_);
    
    const double R1 = std::hypot(a1, b1);
    if (std::abs(c1) > R1) {
      return false;  // 超出工作空间
    }
    
    const double alpha1 = std::atan2(b1, a1);
    const double beta1 = std::acos(c1 / R1);
    theta1 = alpha1 + beta1 - m01_;
    
    // 求解电机2
    const Eigen::Vector3d rc2 = rh + R_foot * hc02_;
    const Eigen::Vector3d rac2 = rc2 - ra02_;
    
    const double a2 = rac2(1);
    const double b2 = rac2(2);
    const double c2 = (rac2.squaredNorm() + lbar2_ * lbar2_ - lrod2_ * lrod2_) / (2.0 * lbar2_);
    
    const double R2 = std::hypot(a2, b2);
    if (std::abs(c2) > R2) {
      return false;  // 超出工作空间
    }
    
    const double alpha2 = std::atan2(b2, a2);
    const double beta2 = std::acos(c2 / R2);
    theta2 = alpha2 + beta2 - m02_;
    
    return true;
  }
  
  /**
   * @brief 正运动学求解 (牛顿迭代法)
   * 
   * @param theta1 电机1角度 (弧度)
   * @param theta2 电机2角度 (弧度)
   * @param pitch_ref 初值: 俯仰角 (弧度)
   * @param roll_ref 初值: 横滚角 (弧度)
   * @param pitch 输出: 俯仰角 (弧度)
   * @param roll 输出: 横滚角 (弧度)
   * @return true 收敛成功, false 未收敛
   */
  bool forwardKinematics(
    double theta1, double theta2, 
    double pitch_ref, double roll_ref,
    double& pitch, double& roll) const
  {
    constexpr double epsilon = 1e-6;
    constexpr int max_iterations = 100;
    constexpr double dt = 1.0;
    
    pitch = pitch_ref;
    roll = roll_ref;
    
    for (int i = 0; i < max_iterations; ++i) {
      // 限幅
      pitch = std::clamp(pitch, pitch_range_min_, pitch_range_max_);
      roll = std::clamp(roll, roll_range_min_, roll_range_max_);
      
      // 计算当前姿态对应的电机角度
      double m1, m2;
      if (!inverseKinematics(pitch, roll, m1, m2)) {
        return false;
      }
      
      // 计算误差
      const double error1 = m1 - theta1;
      const double error2 = m2 - theta2;
      const double error_norm = std::hypot(error1, error2);
      
      if (error_norm < epsilon) {
        return true;  // 收敛
      }
      
      // 计算雅可比矩阵
      Eigen::Matrix2d Jc;
      if (!computeJacobian(pitch, roll, m1, m2, Jc)) {
        return false;
      }
      
      // 牛顿迭代
      Eigen::Vector2d error(error1, error2);
      Eigen::Vector2d v = Jc.inverse() * error;
      
      pitch -= v(1) * dt;
      roll -= v(0) * dt;
    }
    
    return false;  // 未收敛
  }
  
  /**
   * @brief 计算雅可比矩阵 J = d(theta1, theta2) / d(roll, pitch)
   * 
   * @param pitch 俯仰角 (弧度)
   * @param roll 横滚角 (弧度)
   * @param theta1 电机1角度 (弧度)
   * @param theta2 电机2角度 (弧度)
   * @param Jc 输出: 2x2 雅可比矩阵
   * @return true 计算成功, false 奇异点
   */
  bool computeJacobian(
    double pitch, double roll, 
    double theta1, double theta2,
    Eigen::Matrix2d& Jc) const
  {
    // 构造广义速度映射矩阵 G (6x2)
    Eigen::Matrix<double, 6, 2> G;
    G << 0.0, 0.0,
         0.0, 0.0,
         0.0, 0.0,
         std::cos(pitch), 0.0,
         0.0, 1.0,
         -std::sin(pitch), 0.0;
    
    // 计算各点位置
    const Eigen::Vector3d s11(1.0, 0.0, 0.0);
    const Eigen::Vector3d s21 = s11;
    
    const Eigen::Vector3d rb1 = ra01_ + computeRxMatrix(theta1 + m01_) * rab01_y_;
    const Eigen::Vector3d rh = computeRyMatrix(pitch) * h0_;
    const Eigen::Vector3d rc1 = rh + computeRotationMatrix(pitch, roll) * hc01_;
    
    const Eigen::Vector3d rbar1 = rb1 - ra01_;
    const Eigen::Vector3d rrod1 = rc1 - rb1;
    
    const Eigen::Vector3d rb2 = ra02_ + computeRxMatrix(theta2 + m02_) * rab02_y_;
    const Eigen::Vector3d rc2 = rh + computeRotationMatrix(pitch, roll) * hc02_;
    
    const Eigen::Vector3d rbar2 = rb2 - ra02_;
    const Eigen::Vector3d rrod2 = rc2 - rb2;
    
    // 构造电机空间雅可比 (2x2)
    Eigen::Matrix2d Jtheta;
    Jtheta(0, 0) = s11.dot(rbar1.cross(rrod1));
    Jtheta(0, 1) = 0.0;
    Jtheta(1, 0) = 0.0;
    Jtheta(1, 1) = s21.dot(rbar2.cross(rrod2));
    
    // 检查奇异性
    if (std::abs(Jtheta.determinant()) < 1e-9) {
      return false;
    }
    
    // 构造任务空间雅可比 (2x6)
    Eigen::Matrix<double, 2, 6> Jx;
    Jx.row(0).head<3>() = rrod1.transpose();
    Jx.row(0).tail<3>() = rc1.cross(rrod1).transpose();
    Jx.row(1).head<3>() = rrod2.transpose();
    Jx.row(1).tail<3>() = rc2.cross(rrod2).transpose();
    
    // 最终雅可比: Jc = inv(Jtheta) * Jx * G
    Jc = Jtheta.inverse() * Jx * G;
    
    return true;
  }

private:
  /**
   * @brief 计算绕Y轴的旋转矩阵 (Pitch)
   */
  Eigen::Matrix3d computeRyMatrix(double pitch) const
  {
    const double c = std::cos(pitch);
    const double s = std::sin(pitch);
    
    Eigen::Matrix3d Ry;
    Ry << c, 0.0, s,
          0.0, 1.0, 0.0,
          -s, 0.0, c;
    return Ry;
  }
  
  /**
   * @brief 计算绕X轴的旋转矩阵 (Roll)
   */
  Eigen::Matrix3d computeRxMatrix(double roll) const
  {
    const double c = std::cos(roll);
    const double s = std::sin(roll);
    
    Eigen::Matrix3d Rx;
    Rx << 1.0, 0.0, 0.0,
          0.0, c, -s,
          0.0, s, c;
    return Rx;
  }
  
  /**
   * @brief 计算组合旋转矩阵 R = Rx(roll) * Ry(pitch)
   */
  Eigen::Matrix3d computeRotationMatrix(double pitch, double roll) const
  {
    return computeRxMatrix(roll) * computeRyMatrix(pitch);
  }

  // 结构参数
  Eigen::Vector3d h0_;       // 基准点
  Eigen::Vector3d ra01_, ra02_;  // 电机安装点
  Eigen::Vector3d rb01_, rb02_;  // 摇杆连接点初始位置
  Eigen::Vector3d rc01_, rc02_;  // 平台连接点
  Eigen::Vector3d re01_, re02_;  // 末端点
  Eigen::Vector3d hc01_, hc02_;  // h0 到 C 点的向量
  Eigen::Vector3d he01_, he02_;  // h0 到 E 点的向量
  Eigen::Vector3d rab01_y_, rab02_y_;  // 摇杆在自身坐标系中的向量
  
  double lbar1_, lbar2_;  // 摇杆长度
  double lrod1_, lrod2_;  // 连杆长度
  double lspace_;         // 平台宽度
  double m01_, m02_;      // 电机零位偏置
  
  double pitch_range_min_, pitch_range_max_;
  double roll_range_min_, roll_range_max_;
};

}  // namespace j1_controllers
