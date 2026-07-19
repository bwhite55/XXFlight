#include "config.h"

//-----------------------------------------------------------------------------
// 注: g_RealData 的 extern 声明及 MPU6050_Data_t 类型定义已移至 config.h
//-----------------------------------------------------------------------------


//=============================================================================
// 全局状态变量定义
//=============================================================================
OuterPidState_t g_outerPid;             // 外环状态
InnerPidState_t g_innerPid;             // 内环状态
float g_CtrlOutput[3];                  // 归一化输出 [Roll, Pitch, Yaw]

//=============================================================================
// 内部辅助：四元数乘法  (标量在前惯用系)
//   result = q1 ⊗ q2
//=============================================================================
static void QuatMultiply(const float q1[4], const float q2[4], float result[4])
{
    result[0] = q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3];
    result[1] = q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2];
    result[2] = q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1];
    result[3] = q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0];
}

//=============================================================================
// 内部辅助：限幅
//=============================================================================
static float _clamp(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

//=============================================================================
// CascadePID_Init
// 功能: 清零所有 PID 状态，设定默认期望姿态为水平
//=============================================================================
void CascadePID_Init(void)
{
    uint8_t i;

    // 清零外环状态
    for (i = 0; i < 3; i++) {
        g_outerPid.integral[i]    = 0.0f;
        g_outerPid.prev_error[i]  = 0.0f;
    }

    // 清零内环状态
    for (i = 0; i < 3; i++) {
        g_innerPid.integral[i]      = 0.0f;
        g_innerPid.prev_error[i]    = 0.0f;
        g_innerPid.d_filtered[i]    = 0.0f;
    }

    // 清零输出
    for (i = 0; i < 3; i++) {
        g_CtrlOutput[i] = 0.0f;
    }

    // 默认期望姿态: 水平悬停 (单位四元数)
    q_desired[0] = 1.0f;
    q_desired[1] = 0.0f;
    q_desired[2] = 0.0f;
    q_desired[3] = 0.0f;
}

//=============================================================================
// CascadePID_Update
// 功能: 执行一次完整串级 PID 运算，结果写入 g_CtrlOutput[3]
//
// 流程:
//   期望姿态        外环PID                 内环PID+PT1滤波
//   q_desired  ──→  角度误差 → 期望角速度  ──→  角速度误差 → 归一化输出
//        ↑                                    ↑
//   q_current(当前姿态)                  g_RealData.gyro(实测角速度)
//=============================================================================
void CascadePID_Update(void)
{
    uint8_t i;
    float q_error[4];               // 误差四元数: q_desired ⊗ q_current^(-1)
    float q_conj[4];                // q_current 的共轭
    float angle_err[3];             // 角度误差 (rad)
    float desired_rate[3];          // 外环输出的期望角速度 (rad/s)
    float rate_err[3];              // 内环角速度误差 (rad/s)
    float dt = PID_CONTROL_DT;      // 控制周期
    float lpf_alpha;                // PT1 滤波系数: dt / (T + dt)
    float s;                        // 符号: sign(q_error[0])
    float P, D;                     // 临时变量: 比例项、微分项
    // ---- PT1 滤波系数预计算 ----
    lpf_alpha = dt / (INNER_D_LPF_TC + dt);

    //===================================================================
    // Step 1: 四元数误差计算
    //   q_error = q_desired ⊗ q_current^(-1)
    //   其中 q_current^(-1) = [w, -x, -y, -z] (单位四元数的共轭)
    //===================================================================
    q_conj[0] =  q_current[0];
    q_conj[1] = -q_current[1];
    q_conj[2] = -q_current[2];
    q_conj[3] = -q_current[3];
    QuatMultiply(q_desired, q_conj, q_error);

    // 归一化 q_error (防止数值漂移)
    {
        float norm = sqrt(q_error[0]*q_error[0] + q_error[1]*q_error[1] +
                           q_error[2]*q_error[2] + q_error[3]*q_error[3]);
        if (norm > 1e-10f) {
            float inv_norm = 1.0f / norm;
            q_error[0] *= inv_norm;
            q_error[1] *= inv_norm;
            q_error[2] *= inv_norm;
            q_error[3] *= inv_norm;
        }
    }

    // 从误差四元数提取角度误差
    //   角度误差 ≈ 2 * sign(w) * [x, y, z]
    //   sign(w) 保证了当误差 > 180° 时取短弧方向
    s = (q_error[0] >= 0.0f) ? 1.0f : -1.0f;
    angle_err[0] = 2.0f * s * q_error[1];
    angle_err[1] = 2.0f * s * q_error[2];
    angle_err[2] = 2.0f * s * q_error[3];

    // 限幅到 [-π, π], 防止大角度缠绕
    for (i = 0; i < 3; i++) {
        if (angle_err[i] > (float)M_PI) angle_err[i] = (float)M_PI;
        if (angle_err[i] < -(float)M_PI) angle_err[i] = -(float)M_PI;
    }

    //===================================================================
    // Step 2: 外环 PID — 角度误差 → 期望角速度 (rad/s)
    //===================================================================
    for (i = 0; i < 3; i++) {
        // 比例项
        P = Kp_outer * angle_err[i];

        // 积分项
        g_outerPid.integral[i] += Ki_outer * angle_err[i] * dt;
        g_outerPid.integral[i]  = _clamp(g_outerPid.integral[i],-OUTER_INTEGRAL_LIMIT,OUTER_INTEGRAL_LIMIT);

        // 微分项 (外环不加 PT1 滤波)
        D = 0.0f;
        if (Kd_outer > 0.0f) {
            D = Kd_outer * (angle_err[i] - g_outerPid.prev_error[i]) / dt;
        }

        // 合成输出
        desired_rate[i] = P + g_outerPid.integral[i] + D;

        // 保存本次误差供下次微分使用
        g_outerPid.prev_error[i] = angle_err[i];
    }

    //===================================================================
    // Step 3: 内环角速度误差
    //   rate_err = desired_rate - g_RealData.gyro
    //===================================================================
    for (i = 0; i < 3; i++) {
        rate_err[i] = desired_rate[i] - g_RealData.gyro[i];
    }

    //===================================================================
    // Step 4: 内环 PID — 角速度误差 → 归一化输出 [-1, 1]
    //         D 项经 PT1 低通滤波
    //===================================================================
    for (i = 0; i < 3; i++) {
        // 比例项
        P = Kp_inner * rate_err[i];

        // 积分项
        g_innerPid.integral[i] += Ki_inner * rate_err[i] * dt;
        g_innerPid.integral[i]  = _clamp(g_innerPid.integral[i],
                                          -INNER_INTEGRAL_LIMIT,
                                           INNER_INTEGRAL_LIMIT);

        // 微分项 (原始 D) → PT1 低通滤波
        if (Kd_inner > 0.0f) {
            float raw_D = Kd_inner * (rate_err[i] - g_innerPid.prev_error[i]) / dt;
            // PT1: y[k] = y[k-1] + α · (x[k] - y[k-1])
            g_innerPid.d_filtered[i] += lpf_alpha * (raw_D - g_innerPid.d_filtered[i]);
        } else {
            g_innerPid.d_filtered[i] = 0.0f;
        }

        // 合成输出并限幅
        g_CtrlOutput[i] = P + g_innerPid.integral[i] + g_innerPid.d_filtered[i];
        g_CtrlOutput[i] = _clamp(g_CtrlOutput[i], -1.0f, 1.0f);

        // 保存本次误差供下次微分使用
        g_innerPid.prev_error[i] = rate_err[i];
    }
}





