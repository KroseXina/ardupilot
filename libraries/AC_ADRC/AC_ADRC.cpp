#include "AC_ADRC.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>

extern const AP_HAL::HAL& hal;

/* *****************角速度环ADRC****************** */

const AP_Param::GroupInfo ADRC_RATE_DOB::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Rate disturbance observer enable
    // @Description: Enables a linear extended state observer (LESO) on the roll/pitch rate loop. The observer estimates the total disturbance torque and feeds a compensating term forward into the rate controller output. The existing rate PID is not modified. Set to 1 to enable.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("ENABLE", 1, ADRC_RATE_DOB, _enable, 0),

    // @Param: B0
    // @DisplayName: Rate loop input gain (b0)
    // @Description: Input gain of the rate loop model, i.e. the angular acceleration produced by a normalised torque command of 1.0. Units are rad/s/s per unit of mixer output. Must be set to match the aircraft; an over-estimate increases the effective loop gain.
    // @Range: 5 2000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("B0", 2, ADRC_RATE_DOB, _b0, ADRC_RATE_B0_DEFAULT),

    // @Param: LAG
    // @DisplayName: Actuator lag time constant
    // @Description: First order time constant in seconds used to model the delay between the mixer output and the actual angular acceleration produced by the motors and props. This term is important: if it is omitted the observer interprets the actuator lag as a disturbance and the feedforward degrades the phase margin. Estimating it slightly too large is safer than too small.
    // @Range: 0 1
    // @Increment: 0.01
    // @User: Advanced
    AP_GROUPINFO("LAG", 7, ADRC_RATE_DOB, _lag, 0.10f),

    // @Param: WO
    // @DisplayName: Observer bandwidth
    // @Description: Bandwidth of the linear extended state observer in Hz. Higher values give faster disturbance estimation but pass more sensor noise into the feedforward term. 3 to 8 Hz is a sensible range for large multirotors.
    // @Range: 0.5 20
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("WO", 3, ADRC_RATE_DOB, _wo_hz, 6.0f),

    // @Param: KC
    // @DisplayName: Disturbance cancellation gain
    // @Description: Fraction of the estimated disturbance that is cancelled by the feedforward term. 1.0 cancels the estimate completely, slightly less leaves margin against model error.
    // @Range: 0 1
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("KC", 4, ADRC_RATE_DOB, _kc, 0.8f),

    // @Param: FF_HZ
    // @DisplayName: Feedforward low pass filter
    // @Description: Cutoff frequency of a first order low pass filter applied to the disturbance feedforward term. Set to 0 to disable filtering.
    // @Range: 0 30
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("FF_HZ", 5, ADRC_RATE_DOB, _ff_hz, 6.0f),

    // @Param: Z_MAX
    // @DisplayName: Disturbance estimate limit
    // @Description: Maximum magnitude of the estimated disturbance. Protects against observer wind-up from bad data or hard impacts.
    // @Range: 10 500
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("Z_MAX", 6, ADRC_RATE_DOB, _z_max, 100.0f),

    AP_GROUPEND
};

void ADRC_RATE_DOB::reset(float rate_rads)
{
    _z1 = isfinite(rate_rads) ? rate_rads : 0.0f;
    _z2 = 0.0f;
    _u_model = 0.0f;
    _u_ff = 0.0f;
    _initialised = true;
}

void ADRC_RATE_DOB::update(float rate_rads, float u_applied, float dt)
{
    if (!enabled() || !isfinite(rate_rads) || !isfinite(u_applied) || !(dt > 0.0f)) {
        _initialised = false;
        _u_ff = 0.0f;
        return;
    }

    const float b0 = _b0.get();

    if (!_initialised) {
        reset(rate_rads);
        return;
    }

    // 观测带宽，按 Hz 配置，内部转 rad/s
    const float wo = MAX(_wo_hz.get(), 0.1f) * M_2PI;
    const float beta1 = 2.0f * wo;
    const float beta2 = wo * wo;

    // 执行机构一阶滞后模型：把"指令"还原成"实际作用到机体上的等效力矩输入"。
    // 避免观测器把 100ms 量级的响应滞后当成扰动去反向补偿。
    const float lag = _lag.get();
    if (lag > 0.0f) {
        const float alpha_lag = 1.0f - expf(-dt / lag);
        _u_model += alpha_lag * (u_applied - _u_model);
    } else {
        _u_model = u_applied;
    }

    // 二阶线性 ESO（前向欧拉）。e 取"测量 - 估计"，故修正项为正号：
    //   z1' = z2 + b0*u + beta1*e
    //   z2' =           + beta2*e
    const float e = rate_rads - _z1;
    _z1 += ( _z2 + b0 * _u_model + beta1 * e) * dt;
    _z2 += (                     + beta2 * e) * dt;

    // 限幅，防止异常数据导致发散
    _z1 = constrain_float(_z1, -20.0f, 20.0f);
    const float z_max = MAX(_z_max.get(), 1.0f);
    _z2 = constrain_float(_z2, -z_max, z_max);

    // 扰动补偿
    const float ff_target = -constrain_float(_kc.get(), 0.0f, 1.0f) * _z2 / b0;

    const float ff_hz = _ff_hz.get();
    if (ff_hz > 0.0f) {
        const float alpha = calc_lowpass_alpha_dt(dt, ff_hz);
        _u_ff += alpha * (ff_target - _u_ff);
    } else {
        _u_ff = ff_target;
    }
}

void ADRC_RATE_DOB::write_log(LogMessages id, uint64_t now_us, float rate_rads)
{
    // 限速到 20Hz
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_log_ms < 50) {
        return;
    }
    _last_log_ms = now_ms;

    struct log_ADRC_Rate pkt {
        LOG_PACKET_HEADER_INIT(id)
    };
    pkt.time_us = now_us;
    pkt.rate = rate_rads;
    pkt.z1 = _z1;
    pkt.z2 = _z2;
    pkt.ff = _u_ff;
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}


/* *****************速度环ADRC****************** */

void ADRC_VEL_DOB::reset(Vector2f vel_ne_ms)
{
    _z1 = vel_ne_ms;
    _z2 = Vector2f();
    _dob_acc_ne = Vector2f();
    _initialised = true;
}

void ADRC_VEL_DOB::update(Vector2f vel_ne_ms, Vector2f acc_act_ne_mss, float dt)
{
    // 数据异常时不要带着旧的 z1/z2 继续跑，标记为未初始化，下一帧从当前速度重新起步
    if (!(dt > 0.0f) ||
        !isfinite(vel_ne_ms.x) || !isfinite(vel_ne_ms.y) ||
        !isfinite(acc_act_ne_mss.x) || !isfinite(acc_act_ne_mss.y)) {
        _initialised = false;
        _dob_acc_ne.zero();
        return;
    }

    const float b0 = 1.0f;

    if (!_initialised) {
        reset(vel_ne_ms);
        return;
    }

    const float wo = ADRC_VEL_WO_DEFAULT;
    const float beta1 = 2.0f * wo;
    const float beta2 = wo * wo;

    // 二阶线性ESO（前向欧拉）。e 取"测量 - 估计"，故修正项为正号：
    //   z1' = z2 + b0*a_applied + beta1*e
    //   z2' =                   + beta2*e
    const Vector2f e = vel_ne_ms - _z1;
    _z1 += ( _z2 + acc_act_ne_mss * b0 + e * beta1) * dt;
    _z2 += (                             e * beta2) * dt;

    // 限幅：外侧加速度限幅/姿态限角截断前馈时，z2 会一直被误差往上推，必须限住
    _z2.x = constrain_float(_z2.x, -ADRC_VEL_Z_MAX_DEFAULT, ADRC_VEL_Z_MAX_DEFAULT);
    _z2.y = constrain_float(_z2.y, -ADRC_VEL_Z_MAX_DEFAULT, ADRC_VEL_Z_MAX_DEFAULT);

    // 扰动补偿：抵消估计到的扰动
    const Vector2f acc_ff = (-_z2 / b0) * ADRC_VEL_KC_DEFAULT;

    // 前馈低通，只补偿风这类低频扰动
    const float alpha = calc_lowpass_alpha_dt(dt, ADRC_VEL_FF_HZ_DEFAULT);
    _dob_acc_ne += (acc_ff - _dob_acc_ne) * alpha;
}