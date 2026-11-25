#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Logger/AP_Logger.h>

// 角速度环默认输入增益，rad/s^2 per unit（对应 150kg 级多旋翼，需按实际机型标定）
#ifndef ADRC_RATE_B0_DEFAULT
  # define ADRC_RATE_B0_DEFAULT  150.0f
#endif
// 速度环扰动观测器默认参数
//
// wo: 观测带宽 rad/s。速度环自身的穿越频率约等于 PSC_NE_VEL_P，
//     观测器带宽要明显高于它(3~5 倍)才跟得上，否则前馈本身就带一个大滞后，
//     补偿还没起作用刹车就已经结束了。风是慢扰动，3 rad/s(≈0.5Hz) 已足够。
#ifndef ADRC_VEL_WO_DEFAULT
  #define ADRC_VEL_WO_DEFAULT  3.0f
#endif
// kc: 扰动抵消系数，1.0 为完全抵消。留 20% 余量，避免和速度环 I 项叠加后过补偿
#ifndef ADRC_VEL_KC_DEFAULT
  #define ADRC_VEL_KC_DEFAULT  0.8f
#endif
// 前馈低通 Hz，0 表示不滤波。只补偿风这类低频扰动，不要让它去改高频动态
#ifndef ADRC_VEL_FF_HZ_DEFAULT
  #define ADRC_VEL_FF_HZ_DEFAULT  1.5f
#endif
// 扰动估计限幅 m/s^2。加速度限幅截断前馈时 z2 会继续往上积，必须限住
#ifndef ADRC_VEL_Z_MAX_DEFAULT
  #define ADRC_VEL_Z_MAX_DEFAULT  2.0f
#endif

/*
  角速度环扰动观测器(Rate loop Disturbance Observer)，基于线性扩张状态观测器(LESO)。

  用途：保留 ArduPilot 原有的 rate PID 不动，只在 PID 输出上叠加一个"扰动补偿前馈"，
        以提升对低频外扰(风、载重偏心、气动负俯仰刚度、执行机构增益失配)的抑制能力。

  控制对象模型（每个轴独立）:
      d(rate)/dt = b0 * u_lag + d
      rate   : 角速度 rad/s
      u      : 归一化的力矩指令，即送进混控器的 roll/pitch (-1 ~ +1)
      u_lag  : u 经过一阶执行机构滞后(时间常数 LAG)后的等效输入
      d      : 总扰动 rad/s^2，包含真实气动/重力力矩以及模型误差等
      b0     : 输入增益 rad/s^2 per unit

  二阶线性 ESO 同时估计角速度 z1 与总扰动 z2:
      e  = rate - z1
      z1 += (z2 + b0*u_lag + beta1*e) * dt
      z2 += (               + beta2*e) * dt
      beta1 = 2*wo, beta2 = wo^2

  扰动补偿: u_ff = -kc * z2 / b0 （kc=1 表示完全抵消估计到的扰动，留一点余量通常更稳）
  对于角速度环，增益b0与该轴的转动惯量成反比

  注意（调参要点）:
   - b0 必须接近真实增益，偏大等价于放大回路增益，可能把振荡调出来。
   - LAG 是模型里最关键的一项：大型多旋翼电机/桨的响应滞后可达 100ms 量级，
     若不建模，观测器会把滞后当成"扰动"去补偿，反而破坏相位裕度。宁可估大不要估小。
   - wo 越高补偿越快，但会开始放大传感器噪声；一般取 3~8 Hz。
   - 观测器只能看到"慢"扰动。对于 1.5 Hz 这种轻阻尼模态，它减小的是激励幅值，
     并不直接增加该模态的阻尼比。
 */
class ADRC_RATE_DOB
{
public:
    ADRC_RATE_DOB() {}

    static const struct AP_Param::GroupInfo var_info[];

    // 参数有效且被使能
    bool enabled() const { return (_enable.get() != 0) && (_b0.get() > 0.0f); }

    // 复位观测器，令 z1 = 当前角速度，z2 = 0
    void reset(float rate_rads);

    // 每个周期调用一次。u_applied 为上一周期真正送进混控器的归一化指令
    void update(float rate_rads, float u_applied, float dt);

    // 扰动补偿前馈，叠加到 rate PID 的输出上
    float get_feedforward() const { return _u_ff; }

    // 观测量，供日志/调试
    float get_disturbance() const { return _z2; }
    float get_observer_rate() const { return _z1; }

    // 记录日志（内部限速）
    void write_log(LogMessages id, uint64_t now_us, float rate_rads);

private:
    AP_Int8  _enable;      // 使能
    AP_Float _b0;          // 输入增益 rad/s^2 per unit
    AP_Float _lag;         // 执行机构一阶滞后时间常数 s
    AP_Float _wo_hz;       // ESO 观测带宽 Hz
    AP_Float _kc;          // 扰动抵消系数 0~1
    AP_Float _ff_hz;       // 前馈低通 Hz，0 表示不滤波
    AP_Float _z_max;       // 扰动估计限幅 rad/s^2

    float _z1{};           // 角速度估计 rad/s
    float _z2{};           // 总扰动估计 rad/s^2
    float _u_model{};      // 经执行机构滞后模型后的等效输入
    float _u_ff{};         // 前馈输出
    bool  _initialised{false};

    uint32_t _last_log_ms{};
};

/* 
 速度环扰动观测器（Velocity loop Disturbance Observer）,基于线性扩张状态观测器(LESO)。
 控制对象：NED坐标系下的速度-加速度
      d(vel)/dt = a_applied + d
 a_applied 由**实测姿态**折算的倾角加速度给出，d 是风阻等未建模加速度。
 二阶ESO同时估计速度 z1 与扰动 z2：
      e  = vel_ne - z1
      z1 += (z2 + b0*a_applied + beta1*e) * dt
      z2 += (                    + beta2*e) * dt
      beta1 = 2*wo, beta2 = wo^2

  扰动补偿： acc_ne_ff = -kc * z2 / b0，b0 = 1（加速度指令到 dv/dt 的增益就是 1）

  注意：
   - 观测器输入必须是**真实速度估计**，不能是速度目标值，否则 e 变成跟踪误差，
     z2 会退化成第二个积分器，和速度环 I 项打架。
   - a_applied 必须用实测姿态，不能用期望姿态，否则会把姿态跟踪滞后当成扰动去补。
*/
class ADRC_VEL_DOB
{
public:
    ADRC_VEL_DOB(){};

    // 复位观测器，z1=当前速度，z2=0。模式切换/EKF复位/落地时应调用
    void reset(Vector2f vel_ne_ms);

    // 周期更新
    void update(Vector2f vel_ne_ms, Vector2f acc_act_ne_mss, float dt);

    // 加速度扰动补偿
    Vector2f get_accel_ff() const{return _dob_acc_ne;}

    // 观测量，供日志/调试
    Vector2f get_disturbance() const{return _z2;}
    Vector2f get_observer_vel() const{return _z1;}

private:
    Vector2f _z1{};         // 速度估计
    Vector2f _z2{};         // 加速度扰动估计
    Vector2f _dob_acc_ne{}; // 观测器输出补偿
    bool _initialised{false};

};