#ifndef CALIBRATE_H
#define CALIBRATE_H


//=============================================================================
// 校准参数宏定义
//=============================================================================
#define GYRO_CAL_SAMPLES    2000    // 有效采样数
#define GYRO_DISCARD_SAMPLES 200    // 丢弃的前N个样本(预热瞬态)
#define GYRO_SIGMA_THRESHOLD 3.0f   // 3σ异常值剔除阈值

//=============================================================================
// 外部全局变量声明（定义于 main.c）
//=============================================================================
// 注: MPU6050_Calib_t 类型定义见 config.h（必须在其之前包含此文件）
extern struct MPU6050_Calib g_Calib;

//=============================================================================
// 函数声明
//=============================================================================
BOOL gyro_calibrate(void);

//=============================================================================
// 在线零偏校准（滑动窗口 Welford + IIR 低通）
//=============================================================================
#define GYRO_WINDOW_SIZE      500      // 滑动窗口大小
#define GYRO_WELFORDS_RESET   20000    // Welford 周期性重置间隔 (样本数)
#define GYRO_BIAS_MAX_LSB     500.0f   // 零偏绝对值限幅 (±500 LSB)
#define GYRO_STILL_VAR_THRESH 10.0f    // 静止判定方差阈值 (LSB²)
#define GYRO_IIR_ALPHA_SLOW   0.001f   // IIR 稳态跟踪增益

void GyroBias_Init(void);
void GyroBias_OnlineUpdate(int16_t gx, int16_t gy, int16_t gz);
void GyroBias_GetEstimates(float bias[3]);

#endif