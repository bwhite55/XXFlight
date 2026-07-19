//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: main.c
// 文件描述: 
// 文件版本: V1.0
// 修改记录:
//   1. (2026-06-27) 创建文件
////////////////////////////////////////
//<<AICUBE_USER_HEADER_REMARK_END>>


#include "config.h"                     //默认已包含stdio.h、intrins.h等头文件


//<<AICUBE_USER_INCLUDE_BEGIN>>
// 在此添加用户头文件包含  
//<<AICUBE_USER_INCLUDE_END>>


//<<AICUBE_USER_GLOBAL_DEFINE_BEGIN>>
// 在此添加用户全局变量定义、用户宏定义以及函数声明

#define MPU6050_ACCEL_SENSITIVITY_8G   4096.0f
#define MPU6050_GYRO_SENSITIVITY_1000  32.8f

#define ONLINE_BIAS_ALPHA  0.001f      // 低通滤波增益 (越小越稳定,越大跟踪越快)
#define GYRO_STILL_THRESH  0.05f       // rad/s, 静止判定阈值
#define ACCEL_STILL_THRESH 0.3f        // m/s², 静止判定阈值
#define M_PI 3.14159265358979323846f

// 注: MPU6050_Calib_t / MPU6050_Data_t 类型定义已移至 config.h

MPU6050_Data_t  g_RealData;            // 全局物理量数据实例
MPU6050_Calib_t g_Calib;               // 全局校准参数实例
float gyro_factor  = M_PI / (180.0f * MPU6050_GYRO_SENSITIVITY_1000); // deg/s 转 rad/s
float accel_factor = 9.80665f / MPU6050_ACCEL_SENSITIVITY_8G;         // g 转 m/s²

// 串级PID: 期望姿态四元数 (默认水平悬停, 由用户/遥控修改)
volatile float q_desired[4] = {1.0f, 0.0f, 0.0f, 0.0f};



//<<AICUBE_USER_GLOBAL_DEFINE_END>>



////////////////////////////////////////
// 项目主函数
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void main(void)
{
    //<<AICUBE_USER_MAIN_INITIAL_BEGIN>>
    // 在此添加用户主函数初始化代码 
    MPU6050_Data_raw raw;   // 用于存放每次循环读取的原始传感器数据
    uint8_t *pData;   // I2C DMA 数据指针
    //<<AICUBE_USER_MAIN_INITIAL_END>>

    SYS_Init();

    //<<AICUBE_USER_MAIN_CODE_BEGIN>>
    // 在此添加主函数中运行一次的用户代码
    mpu6050_init(); // 初始化MPU6050
    if (gyro_calibrate()) // 执行陀螺仪零偏校准，等待5s
    {
        // 校准成功,蜂鸣器鸣响提示
    }
    
    GyroBias_Init();    // 在线零偏模块初始化 (继承静止校准结果)
    
    // 串级PID 状态初始化（清零积分、微分历史）
    CascadePID_Init();
    //<<AICUBE_USER_MAIN_CODE_END>>

    while (1)
    {
        //<<AICUBE_USER_MAIN_LOOP_BEGIN>>
        // 在此添加主函数中用户主循环代码 
        
        // ---- 1. 通过 I2C DMA 零拷贝读取 MPU6050 全部 14 字节原始数据 ----
        pData = I2C_DMA_ZeroCopyGetMPU6050(ACCEL_XOUT_H, 14);
        if (pData == NULL)  continue;                       // 上次数据尚未释放,跳过本轮
        
        // ---- 2. 解析为结构化原始值 ----
        ProcessSensor(pData, &raw);
        I2C_DMA_ReleaseReadBuf();           // 释放 DMA 缓冲区,允许下一次 DMA 写入
        
        // ---- 2.5 在线零偏微调 (滑动窗口 Welford + IIR, 同一份样本双通路) ----
        GyroBias_OnlineUpdate(raw.raw[4], raw.raw[5], raw.raw[6]);
        
        // ---- 3. 原始值 → 物理量 (m/s², rad/s) ----
        MPU6050_ConvertToPhysical(&raw, &g_Calib);
        
        // ---- 4. MahonyAHRS IMU 姿态解算 ----
        //     参数: gyro(rad/s), accel(m/s²) — accel 在算法内部自动归一化
        MahonyAHRSupdateIMU(g_RealData.gyro[0], g_RealData.gyro[1], g_RealData.gyro[2], g_RealData.accel[0], g_RealData.accel[1], g_RealData.accel[2]);
        
        //     姿态四元数结果位于全局变量q_current[4] 中,可直接使用
        
        // ---- 5. 串级PID控制 ----
        //     期望姿态 q_desired[4] → 外环PID(角度) → 内环PID(角速度) → g_CtrlOutput[3]
        CascadePID_Update();
        //     g_CtrlOutput[0..2] = [Roll, Pitch, Yaw] 归一化 [-1, 1], 供后续混控使用
        delay_ms(1);
        //<<AICUBE_USER_MAIN_LOOP_END>>
    }
}

////////////////////////////////////////
// 系统初始化函数
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void SYS_Init(void)
{
    EnableAccessXFR();                  //使能访问扩展XFR
    AccessCodeFastest();                //设置最快速度访问程序代码
    AccessIXramSpeed(1);                //设置访问内部XDATA的速度（如果不使能DMA，可将参数设置为0）
    IAP_SetTimeBase();                  //设置IAP等待参数,产生1us时基

    //<<AICUBE_USER_PREINITIAL_CODE_BEGIN>>
    // 在此添加用户预初始化代码  
    //<<AICUBE_USER_PREINITIAL_CODE_END>>

    P0M0 = 0x00; P0M1 = 0x00;           //初始化P0口为准双向口模式
    P1M0 = 0x00; P1M1 = 0x00;           //初始化P1口为准双向口模式
    P2M0 = 0x00; P2M1 = 0x00;           //初始化P2口为准双向口模式
    P3M0 = 0x00; P3M1 = 0x00;           //初始化P3口为准双向口模式
    P4M0 = 0x00; P4M1 = 0x00;           //初始化P4口为准双向口模式
    P5M0 = 0x00; P5M1 = 0x00;           //初始化P5口为准双向口模式

    PORT1_Init();                       //P1口初始化
    PORT2_Init();                       //P2口初始化
    PORT3_Init();                       //P3口初始化
    PORT4_Init();                       //P4口初始化
    TIMER0_Init();                      //定时器0初始化
    UART1_Init();                       //串口1初始化
    UART2_Init();                       //串口2初始化
    I2C_Init();                         //I2C初始化
    MATHLIB_Init();                     //MATH库初始化

    //<<AICUBE_USER_INITIAL_CODE_BEGIN>>
    // 在此添加用户初始化代码  
    DMAIR = 0x3E;   // TFPU 时钟源选择: 系统时钟 (如需 PLL 高速时钟则设为 0x3F)
    //<<AICUBE_USER_INITIAL_CODE_END>>

    EnableGlobalInt();                  //使能全局中断
}

////////////////////////////////////////
// 微秒延时函数
// 入口参数: us (设置延时的微秒值)
// 函数返回: 无
////////////////////////////////////////
void delay_us(uint16_t us)
{
    do
    {
        NOP(34);                        //(MAIN_Fosc + 500000) / 1000000 - 6
    } while (--us);
}


////////////////////////////////////////
// 毫秒延时函数
// 入口参数: ms (设置延时的毫秒值)
// 函数返回: 无
////////////////////////////////////////
void delay_ms(uint16_t ms)
{
    uint16_t i;

    do
    {
        i = MAIN_Fosc / 6000;
        while (--i);
    } while (--ms);
}


//<<AICUBE_USER_FUNCTION_IMPLEMENT_BEGIN>>
// 在此添加用户函数实现代码 
/*将MPU6050原始数据解析为结构化数据*/
void ProcessSensor(uint8_t *pData, MPU6050_Data_raw *out)
{
    out->raw[0]= (int16_t)((pData[0] << 8) | pData[1]);
    out->raw[1] = (int16_t)((pData[2] << 8) | pData[3]);
    out->raw[2] = (int16_t)((pData[4] << 8) | pData[5]);
    out->raw[3] = (int16_t)((pData[6] << 8) | pData[7]);
    out->raw[4] = (int16_t)((pData[8] << 8) | pData[9]);
    out->raw[5] = (int16_t)((pData[10] << 8) | pData[11]);
    out->raw[6] = (int16_t)((pData[12] << 8) | pData[13]);
}


/*将MPU6050原始数据转换为物理量*/
void MPU6050_ConvertToPhysical(MPU6050_Data_raw *rawData, MPU6050_Calib_t *calib)
{
    // 原始量转物理量，单位：m/s², rad/s
    // 注意: I2C 读取由调用方完成,本函数只做原始值→物理量的转换运算
    float *a = g_RealData.accel;
    float *g = g_RealData.gyro;
    
    a[0] = (rawData->raw[0] - calib->accel_offset[0]) * accel_factor; // m/s²
    a[1] = (rawData->raw[1] - calib->accel_offset[1]) * accel_factor; // m/s²
    a[2] = (rawData->raw[2] - calib->accel_offset[2]) * accel_factor; // m/s²
    g[0] = (rawData->raw[4] - calib->gyro_offset[0]) * gyro_factor;   // rad/s
    g[1] = (rawData->raw[5] - calib->gyro_offset[1]) * gyro_factor;   // rad/s
    g[2] = (rawData->raw[6] - calib->gyro_offset[2]) * gyro_factor;   // rad/s
}
//<<AICUBE_USER_FUNCTION_IMPLEMENT_END>>


