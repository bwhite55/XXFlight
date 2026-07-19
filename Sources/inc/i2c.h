//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: i2c.h
////////////////////////////////////////

//<<AICUBE_USER_HEADER_REMARK_END>>


#ifndef __I2C_H__
#define __I2C_H__


//<<AICUBE_USER_DEFINE_BEGIN>>
// 在此添加用户宏定义  
//初始化与电源管理
#define WHO_AM_I 0x75
#define USER_CTRL 0x6A
#define PWR_MGMT_1 0x6B
#define SIGNAL_PATH_RESET 0x68
//传感器与采样率配置
#define CONFIG 0x1A
#define GYRO_CONFIG 0x1B
#define ACCEL_CONFIG 0x1C
#define SMPLRT_DIV 0x19
//中断配置
#define INT_ENABLE 0x38
#define INT_STATUS 0x3A
#define INT_PIN_CFG 0x37
//数据寄存器(只读)
#define ACCEL_XOUT_H 0x3B
#define ACCEL_XOUT_L 0x3C
#define ACCEL_YOUT_H 0x3D
#define ACCEL_YOUT_L 0x3E
#define ACCEL_ZOUT_H 0x3F
#define ACCEL_ZOUT_L 0x40

#define TEMP_OUT_H 0x41
#define TEMP_OUT_L 0x42

#define GYRO_XOUT_H 0x43
#define GYRO_XOUT_L 0x44
#define GYRO_YOUT_H 0x45
#define GYRO_YOUT_L 0x46
#define GYRO_ZOUT_H 0x47
#define GYRO_ZOUT_L 0x48
//FIFO寄存器相关
#define FIFO_EN 0x23
#define FIFO_COUNTH 0x72
#define FIFO_COUNTL 0x73
#define FIFO_R_W 0x74
/*
typedef struct
{
    int16_t Accel_X;
    int16_t Accel_Y;
    int16_t Accel_Z;
    int16_t Temp;
    int16_t Gyro_X;
    int16_t Gyro_Y;
    int16_t Gyro_Z;
} MPU6050_Data; //后期改为数组
*/
typedef union {
    int16_t raw[7];           // 用于校准累加、补偿计算、批量处理
    struct {
        int16_t Accel_X;      // 用于调试打印、单轴特殊处理
        int16_t Accel_Y;
        int16_t Accel_Z;
        int16_t Temp;
        int16_t Gyro_X;
        int16_t Gyro_Y;
        int16_t Gyro_Z;
    };
} MPU6050_Data_raw; // 原始数据结构体，便于按轴访问和批量处理

typedef struct {
    uint8_t *pBuf[2];     // 双缓冲指针数组
    volatile uint8_t dmaIdx;    // DMA当前正在写入的缓冲区索引 (0或1)
    volatile uint8_t readyIdx;  // 已就绪、可供CPU读取的缓冲区索引
    volatile uint8_t dataReady; // 数据就绪标志
} I2C_DmaDoubleBuf_t;



//<<AICUBE_USER_DEFINE_END>>


#define I2C_DMARXSIZE           16      //I2C DMA接收缓冲区大小
#define I2C_DMAITV              0       //I2C DMA发送/接收字节间隔时间（系统时钟）
#define I2C_SLA             0           //I2C 从机地址
#define I2C_SLAR                ((I2C_SLA << 1) | 1) //I2C 从机读地址
#define I2C_SLAW                ((I2C_SLA << 1)) //I2C 从机写地址


void I2C_Init(void);
void I2C_MasterWait(void);
void I2C_MasterStart(void);
void I2C_MasterStop(void);
BOOL I2C_MasterStartSendByte(uint8_t dat);
BOOL I2C_MasterSendByte(uint8_t dat);
uint8_t I2C_MasterReadByte(BOOL ack);
void I2C_DMA_MasterTriggerSend(uint16_t cnt);
void I2C_DMA_MasterTriggerRead(uint16_t cnt);

extern uint8_t xdata I2CDMARxBuffer[I2C_DMARXSIZE];


//<<AICUBE_USER_EXTERNAL_DECLARE_BEGIN>>
// 在此添加用户外部函数和外部变量声明  
//<<AICUBE_USER_EXTERNAL_DECLARE_END>>


#endif
