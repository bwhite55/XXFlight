//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: config.h
////////////////////////////////////////
//<<AICUBE_USER_HEADER_REMARK_END>>


#ifndef __CONFIG_H__
#define __CONFIG_H__


//<<AICUBE_USER_DEFINE_BEGIN>>
// 在此添加用户宏定义  
//<<AICUBE_USER_DEFINE_END>>


#define __ENCODING              "UTF-8" //DO NOT DELETE or MODIFY


#define HIRC                    40000000UL
#define FOSC                    40000000UL
#define SYSCLK                  FOSC
#define MAIN_Fosc               FOSC

#include <ai8051u.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <float.h>
#include <intrins.h>

#include "def.h"
#include "ai8051u_def.h"


//<<AICUBE_USER_INCLUDE_BEGIN>>
// 在此添加用户头文件包含
#include "calibrate.h"  // 校准头文件  
#include "pid.h"        // PID 控制器头文件
#include "MahonyAHRS.h" // MahonyAHRS 姿态解算头文件
#include "CRSF.h"       // CRSF 协议头文件
//<<AICUBE_USER_INCLUDE_END>>


#include "port.h"
#include "timer.h"
#include "uart.h"
#include "i2c.h"
#include "mathlib.h"

void SYS_Init(void);
void delay_us(uint16_t us);
void delay_ms(uint16_t ms);



//<<AICUBE_USER_EXTERNAL_DECLARE_BEGIN>>
// 在此添加用户外部函数和外部变量声明 

//=============================================================================
// MPU6050 数据类型定义（放于此位置以便 calibrate.h 引用）
//=============================================================================
typedef struct MPU6050_Calib {
    float gyro_offset[3];   // 陀螺仪零偏 (rad/s)
    float accel_offset[3];  // 加速度计零偏 (m/s²)
    float accel_scale[3];   // 加速度计尺度因子 (无量纲, 理想值=1.0)
    float temp_ref;         // 校准时的参考温度 (°C)
    float gyro_temp_k[3];   // 陀螺仪温漂系数 (rad/s/°C)
    uint8_t is_calibrated;  // 校准完成标志
} MPU6050_Calib_t;

typedef struct {
    float gyro[3];   // 陀螺仪数据 (rad/s)
    float accel[3];  // 加速度计数据 (m/s²)
} MPU6050_Data_t;

//=============================================================================
// 外部全局变量声明（定义于 main.c）
//=============================================================================
extern MPU6050_Calib_t g_Calib;
extern MPU6050_Data_t  g_RealData;
//=============================================================================
// 外部函数声明
//=============================================================================
void ProcessSensor(uint8_t *pData, MPU6050_Data_raw *out);
void SYS_Init();
void MPU6050_ConvertToPhysical(MPU6050_Data_raw *rawData, MPU6050_Calib_t *calib);
void delay_ms(uint16_t ms);
//<<AICUBE_USER_EXTERNAL_DECLARE_END>>


#endif
