#include "config.h"
////////////////////////////////////////
// MPU6050 零偏校准函数（静止放置）
// 算法: 两遍扫描 + Welford在线统计 + 3σ异常值剔除
// 返回: TRUE=校准成功, FALSE=校准失败
////////////////////////////////////////
BOOL gyro_calibrate()
{
    MPU6050_Data_raw raw;
    uint16_t i;
    uint16_t accepted;
    uint8_t  axis;
    uint8_t *pData;
    
    // 第一遍统计量（Welford在线算法）
    float gyro_mean[3] = {0.0f, 0.0f, 0.0f};    // 三轴陀螺仪均值
    float gyro_M2[3]   = {0.0f, 0.0f, 0.0f};    // 三轴陀螺仪方差累加量
    float gyro_std[3];  // 三轴陀螺仪标准差
    float delta, delta2;    // 临时变量用于Welford算法计算
    
    // 第二遍累加量
    float gyro_final_sum[3] = {0.0f, 0.0f, 0.0f};   // 三轴陀螺仪有效样本累加和
    float accel_final_sum[3] = {0.0f, 0.0f, 0.0f};  // 三轴加速度计有效样本累加和
    
    // ---- 阶段0: 丢弃预热瞬态样本 ----
    for (i = 0; i < GYRO_DISCARD_SAMPLES; i++)
    {
        pData = I2C_DMA_ZeroCopyGetMPU6050(ACCEL_XOUT_H, 14);
        if (pData != NULL)
        {
            I2C_DMA_ReleaseReadBuf();
        }
    }
    //丢弃200个样本后，等待1s以确保稳定
    delay_ms(1000);
    // ---- 阶段1: Welford在线均值与方差 (一次遍历) ----
    for (i = 0; i < GYRO_CAL_SAMPLES; i++)
    {
        pData = I2C_DMA_ZeroCopyGetMPU6050(ACCEL_XOUT_H, 14);
        if (pData == NULL)
        {
            i--;    // 重试当前样本
            continue;
        }
        ProcessSensor(pData, &raw);
        I2C_DMA_ReleaseReadBuf();
        
        // 仅校准陀螺仪三轴 (raw[4]=Gyro_X, raw[5]=Gyro_Y, raw[6]=Gyro_Z)
        for (axis = 0; axis < 3; axis++)
        {
            delta  = raw.raw[axis + 4] - gyro_mean[axis];
            gyro_mean[axis] += delta / (float)(i + 1);
            delta2 = raw.raw[axis + 4] - gyro_mean[axis];
            gyro_M2[axis]   += delta * delta2;
        }
    }
    
    // 计算标准差 σ = sqrt(M2 / (n-1))
    for (axis = 0; axis < 3; axis++)
    {
        gyro_std[axis] = sqrt(gyro_M2[axis] / (float)(GYRO_CAL_SAMPLES - 1));
    }
    
    // ---- 阶段2: 剔除异常值后重新累加 ----
    accepted = 0;
    for (i = 0; i < GYRO_CAL_SAMPLES; i++)
    {
        pData = I2C_DMA_ZeroCopyGetMPU6050(ACCEL_XOUT_H, 14);
        if (pData == NULL)
        {
            i--;
            continue;
        }
        ProcessSensor(pData, &raw);
        I2C_DMA_ReleaseReadBuf();
        
        // 检查三轴是否全部在 3σ 范围内
        {
            BOOL outlier = FALSE;
            for (axis = 0; axis < 3; axis++)
            {
                delta = raw.raw[axis + 4] - gyro_mean[axis];
                if (delta < 0.0f) delta = -delta;
                if (delta > GYRO_SIGMA_THRESHOLD * gyro_std[axis])
                {
                    outlier = TRUE;
                    break;
                }
            }
            if (outlier) continue;  // 剔除该样本
        }
        
        // 累加有效样本
        for (axis = 0; axis < 3; axis++)
        {
            gyro_final_sum[axis]  += (float)raw.raw[axis + 4];
            accel_final_sum[axis] += (float)raw.raw[axis];  // 顺便计算加速度计零偏
        }
        accepted++;
    }
    
    // ---- 写入校准结果 ----
    if (accepted > 0)
    {
        for (axis = 0; axis < 3; axis++)
        {
            g_Calib.gyro_offset[axis]  = gyro_final_sum[axis] / (float)accepted;
            g_Calib.accel_offset[axis] = accel_final_sum[axis] / (float)accepted;
            g_Calib.accel_scale[axis]  = 1.0f;   // 加速度计尺度因子默认1.0
            g_Calib.gyro_temp_k[axis]  = 0.0f;   // 温漂系数暂不标定
        }
        g_Calib.temp_ref      = 0.0f;            // 参考温度暂不记录
        g_Calib.is_calibrated = 1;
        return TRUE;
    }
    
    return FALSE;
}

//=============================================================================
// 在线零偏校准模块（滑动窗口 Welford + IIR 低通）
// 在 gyro_calibrate() 建立初始基线后运行，持续微调零偏
//=============================================================================

// ---- 三轴滑动窗口环形缓冲区 (XDATA: 3 × 500 × 2 = 3000 bytes) ----
static int16_t xdata g_ring_buf[3][GYRO_WINDOW_SIZE];
static uint16_t g_ring_head[3];
static uint16_t g_ring_count[3];

// ---- Welford 在线统计 ----
static float    g_welf_mean[3];
static float    g_welf_M2[3];
static uint32_t g_welf_total[3];

// ---- IIR 低通滤波器 ----
static float g_iir_bias[3];
static BOOL  g_iir_inited;

// ---- 内部: 滑动窗口 Welford 添加样本 ----
static void Welford_AddSample(uint8_t axis, int16_t val)
{
    uint16_t n = g_ring_count[axis];
    float fval = (float)val;

    if (n < GYRO_WINDOW_SIZE)
    {
        // 窗口未满: 直接 Welford 累加
        float delta  = fval - g_welf_mean[axis];
        g_welf_mean[axis] += delta / (float)(n + 1);
        float delta2 = fval - g_welf_mean[axis];
        g_welf_M2[axis]   += delta * delta2;
        g_ring_count[axis]++;
    }
    else
    {
        // 窗口已满: 先移除最旧值, 再累加新值
        uint16_t oldest_idx = g_ring_head[axis];
        int16_t  oldest_val = g_ring_buf[axis][oldest_idx];
        float    fold = (float)oldest_val;

        // Welford 移除: mean_new = (n*mean - x) / (n-1)
        float mean_without = (g_welf_mean[axis] * (float)n - fold) / (float)(n - 1);
        g_welf_M2[axis]   -= (fold - g_welf_mean[axis]) * (fold - mean_without);
        g_welf_mean[axis]  = mean_without;

        // 再累加新值 (count 保持 WINDOW_SIZE)
        float delta  = fval - g_welf_mean[axis];
        g_welf_mean[axis] += delta / (float)n;
        float delta2 = fval - g_welf_mean[axis];
        g_welf_M2[axis]   += delta * delta2;
    }

    // 写入环形缓冲区, 推进 head
    g_ring_buf[axis][g_ring_head[axis]] = val;
    g_ring_head[axis] = (g_ring_head[axis] + 1) % GYRO_WINDOW_SIZE;

    g_welf_total[axis]++;
}

// ---- 内部: 获取当前窗口方差 ----
static float Welford_GetVar(uint8_t axis)
{
    uint16_t n = g_ring_count[axis];
    if (n < 2) return 1e6f;  // 样本不足, 返回极大值阻止 IIR 更新
    return g_welf_M2[axis] / (float)(n - 1);
}

// ---- 内部: 周期性重置 Welford (防浮点累积误差) ----
static void Welford_PeriodicReset(uint8_t axis)
{
    g_ring_head[axis]   = 0;
    g_ring_count[axis]  = 0;
    g_welf_mean[axis]   = 0.0f;
    g_welf_M2[axis]     = 0.0f;
    g_welf_total[axis]  = 0;
}

// ---- 公开: 在线模块初始化 (继承静止校准结果作为 IIR 初值) ----
void GyroBias_Init(void)
{
    uint8_t axis;

    for (axis = 0; axis < 3; axis++)
    {
        g_iir_bias[axis] = g_Calib.gyro_offset[axis];
        Welford_PeriodicReset(axis);
    }
    g_iir_inited = TRUE;
}

// ---- 公开: 在线零偏更新 (主循环每轮调用, 同一份样本双通路) ----
//   调用位置: ProcessSensor() 之后, MPU6050_ConvertToPhysical() 之前
void GyroBias_OnlineUpdate(int16_t gx, int16_t gy, int16_t gz)
{
    int16_t gvals[3] = {gx, gy, gz};
    uint8_t axis;

    if (!g_iir_inited) return;

    for (axis = 0; axis < 3; axis++)
    {
        // 1) 同一份样本流入滑动窗口 Welford (监控噪声)
        Welford_AddSample(axis, gvals[axis]);

        // 2) 周期性重置 Welford, 防止浮点误差累积
        if (g_welf_total[axis] >= GYRO_WELFORDS_RESET)
        {
            Welford_PeriodicReset(axis);
        }

        // 3) 静止判定: 方差低于阈值 → IIR 缓慢跟踪零偏
        {
            float var = Welford_GetVar(axis);
            if (var < GYRO_STILL_VAR_THRESH)
            {
                g_iir_bias[axis] = (1.0f - GYRO_IIR_ALPHA_SLOW) * g_iir_bias[axis]
                                 + GYRO_IIR_ALPHA_SLOW * (float)gvals[axis];

                // 4) 零偏绝对值限幅
                if      (g_iir_bias[axis] >  GYRO_BIAS_MAX_LSB) g_iir_bias[axis] =  GYRO_BIAS_MAX_LSB;
                else if (g_iir_bias[axis] < -GYRO_BIAS_MAX_LSB) g_iir_bias[axis] = -GYRO_BIAS_MAX_LSB;

                // 5) 同步到全局校准参数 (LSB 单位, 与 MPU6050_ConvertToPhysical 兼容)
                g_Calib.gyro_offset[axis] = g_iir_bias[axis];
            }
            // 方差过大(运动状态): IIR 暂停, 保持当前偏置不变
        }
    }
}

// ---- 公开: 查询当前 IIR 零偏估计 ----
void GyroBias_GetEstimates(float bias[3])
{
    bias[0] = g_iir_bias[0];
    bias[1] = g_iir_bias[1];
    bias[2] = g_iir_bias[2];
}