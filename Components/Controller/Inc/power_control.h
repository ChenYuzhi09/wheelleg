/**
 * @file    power_control.h
 * @brief   HKUST ENTERPRIZE RM2024 功率控制算法（轮腿机器人双轮专用精简版）
 *
 * 物理模型（两轮总功率，单位：W，力矩：N·m，角速度：rad/s）：
 *   P_i   = tau_i * omega_i + k1 * |omega_i| + k2 * tau_i^2 + k3 / 2
 *   P_tot = sum(P_i)
 *
 * 特点：
 *   1. 仅作用于两个轮电机（torque[4..5] / velocity[4..5]），不干预髋关节电机；
 *   2. 使用缓冲能量开方误差环（sqrt(E)）动态约束最大允许功率；
 *   3. 同比缩放驱动轮力矩，保留制动轮，记录不可达预算；
 *   4. 仅以新鲜、独立的双轮实测电功率更新 k1、k2。
 */

#ifndef CONTROLLER_POWER_CONTROL_H
#define CONTROLLER_POWER_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_CTRL_WHEEL_NUM 2U

typedef struct
{
    /* 电机功率模型参数（可在初始化结构体中直接修改） */
    float k1;                /*!< 铁损/机械阻尼系数 [W / (rad/s)] */
    float k2;                /*!< 铜损/绕组内阻系数 [W / (N·m)^2] */
    float k3;                /*!< 两轮静态待机总功耗 [W] */
    float rls_lambda;        /*!< RLS 遗忘因子，典型值 0.9999f */
    float default_limit_w;   /*!< 裁判系统未连接/限功率为 0 时的默认功率上限 [W] */
    float min_limit_w;       /*!< 动态功率下限保护 [W] */
    float buffer_target_j;   /*!< 缓冲能量目标值 [J]（典型 50 J） */
    float buffer_kp;         /*!< sqrt(buffer) 比例增益 [W / sqrt(J)] */
    float min_rls_power_w;   /*!< 允许触发 RLS 更新的最小实测功率幅值 [W] */

    /* 运行时诊断状态 */
    float drive_load;        /*!< 滤波后的驱动需求占预算比例 */
    float drive_limit_mps;   /*!< 仅约束策略目标，不限制轮速反馈 */
    float torque_scale;      /*!< 后端施加到驱动轮的力矩比例 */
    uint32_t limit_count;    /*!< 实际触发缩放的周期数 */
    uint32_t cycle_count;    /*!< 有效功率控制周期数 */
    float max_power_w;       /*!< 当前周期允许的最大底盘轮功率 [W] */
    float est_power_raw_w;   /*!< 限幅前模型预测总功率 [W] */
    float est_power_out_w;   /*!< 限幅后模型预测总功率 [W] */
    bool limited;            /*!< 当前周期是否触发了功率限幅 */

    bool budget_unreachable; /*!< 保留制动时即使驱动轮归零仍超预算 */
    float feedback_power_w;  /*!< 同步电流和转速代入模型的估计值 */
    uint32_t observations;   /*!< 有效同步帧数 */
    uint32_t rls_updates;    /*!< 成功更新次数 */
    float rls_error_w;       /*!< 最近一次有效更新前的功率残差 */

    /* 定长 2 参数 RLS 协方差矩阵 P (2x2 行主序) */
    float rls_P[4];
    float cut_loss;          /*!< 40 ms 低通后的驱动轮力矩削减比例 */
    float requested_nm[2];   /*!< 后端限幅前的轮端请求，策略坐标系 */
    uint32_t telemetry_tag;  /*!< 采样时应恒为 0x50435706，检查调试符号与固件是否匹配 */
} PowerCtrl_TypeDef;

/**
 * @brief  使用默认 M3508 双轮初始参数初始化功率控制器。
 * @param  ctrl  控制器实例指针
 */
void PowerCtrl_Init(PowerCtrl_TypeDef *ctrl);

/* Follow 模式，速度单位 m/s，角速度 rad/s，时间 s。 */
typedef struct
{
    float vx_mps;
    float hold_s;
    float request_mps;
    float overload_s;        /*!< 持续高负载时间，过滤短时纠姿请求 */
    float turn_reserve_mps;  /*!< 外轮相对轮心的速度余量 */
    float plan_limit_mps;    /*!< 考虑转向后的目标上限 */
    float yaw_request_rad_s; /*!< 驻车修正前的遥控偏航请求 */
    float yaw_cmd_rad_s;     /*!< 高速入弯斜率限制后、驻车修正前 */
} PowerCtrl_Follow;

typedef struct
{
    float yaw_rad_s;
    float translation_scale;
    float overload_s;
    float clear_s;
} PowerCtrl_Spin;

/* 仅用于已使能的 Spin -> Follow 交接。yaw_rad_s 归零即结束。 */
typedef struct
{
    float yaw_rad_s;
    float elapsed_s;
    bool gyro_tail;
} PowerCtrl_SpinExit;

void PowerCtrl_StepSpinExit(PowerCtrl_SpinExit *exit_state, float measured_rad_s, float dt);

typedef struct
{
    float request_mps;
    float speed_mps;
    float gravity_x;
    float pitch_rate;
    float yaw_request;
    float yaw_rate;
    float load;
    float limit_mps;
    float cut_loss;
} PowerCtrl_FollowInput;

/* 根据双轮模型和当前预算反解直行速度，单位 m/s。 */
float PowerCtrl_CruiseLimit(const PowerCtrl_TypeDef *ctrl, float radius_m);

float PowerCtrl_ShapeVx(PowerCtrl_Follow *state, const PowerCtrl_FollowInput *in, float dt);

/* 小陀螺：返回带方向的偏航目标，平移缩放同步作用于策略的车体和虚拟坐标输入。 */
float PowerCtrl_ShapeSpin(PowerCtrl_Spin *state, float request_rad_s, float translation_mps,
                          float load, float cut_loss, float dt);

/* 每个有效功率反馈帧调用一次。混合负载仅记录估计值。 */
void PowerCtrl_Observe(PowerCtrl_TypeDef *ctrl, const float tau[2], const float omega[2],
                       float measured_power_w, bool wheels_only);

/**
 * @brief  使用实测功率在线更新双轮模型参数 k1、k2（2 维 RLS，零 malloc）。
 * @param  ctrl              控制器实例指针
 * @param  wheel_torque_nm   实际下发的两轮输出轴力矩 [N·m]
 * @param  wheel_omega_rad_s 实测两轮输出轴角速度 [rad/s]
 * @param  measured_power_w  实测底盘功率 [W]（如来自功率计/超电）
 */
void PowerCtrl_UpdateRLS(PowerCtrl_TypeDef *ctrl,
                         const float wheel_torque_nm[POWER_CTRL_WHEEL_NUM],
                         const float wheel_omega_rad_s[POWER_CTRL_WHEEL_NUM],
                         float measured_power_w);

/**
 * @brief  执行一次双轮功率限制（若预测总功率未超限则保持原力矩不变）。
 * @param  ctrl              控制器实例指针
 * @param  wheel_torque_nm   输入/输出：两轮目标力矩 [N·m]（原地修正）
 * @param  wheel_omega_rad_s 输入：两轮当前角速度 [rad/s]
 * @param  referee_limit_w   裁判系统底盘功率上限 [W]（为 0 时使用 default_limit_w）
 * @param  buffer_energy_j   裁判系统当前缓冲能量 [J]（<0 表示无效/离线，不扣减）
 */
void PowerCtrl_Limit(PowerCtrl_TypeDef *ctrl,
                     float wheel_torque_nm[POWER_CTRL_WHEEL_NUM],
                     const float wheel_omega_rad_s[POWER_CTRL_WHEEL_NUM],
                     float referee_limit_w,
                     float buffer_energy_j);

#ifdef __cplusplus
}
#endif

#endif /* CONTROLLER_POWER_CONTROL_H */
