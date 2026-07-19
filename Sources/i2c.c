//<<AICUBE_USER_HEADER_REMARK_BEGIN>>
////////////////////////////////////////
// 在此添加用户文件头说明信息  
// 文件名称: i2c.c
// 文件描述: 
// 文件版本: V1.0
// 修改记录:
//   1. (2026-06-27) 创建文件
////////////////////////////////////////
//<<AICUBE_USER_HEADER_REMARK_END>>


#include "config.h"


//<<AICUBE_USER_INCLUDE_BEGIN>>
// 在此添加用户头文件包含  
//<<AICUBE_USER_INCLUDE_END>>


//<<AICUBE_USER_GLOBAL_DEFINE_BEGIN>>
// 在此添加用户全局变量定义、用户宏定义以及函数声明
uint8_t I2CDMARxBufferA[I2C_DMARXSIZE];
uint8_t I2CDMARxBufferB[I2C_DMARXSIZE];
volatile I2C_DmaDoubleBuf_t g_I2cDmaDb = {
    /*.pBuf     = */{ I2CDMARxBufferA, I2CDMARxBufferB },
    /*.dmaIdx   = */0,
    /*.readyIdx = */0,
    /*.dataReady = */FALSE
};  
//<<AICUBE_USER_GLOBAL_DEFINE_END>>




////////////////////////////////////////
// I2C初始化函数
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void I2C_Init(void)
{
    I2C_SwitchP3332();                  //选择I2C数据口: SCL(P3.2), SDA(P3.3)

    I2C_MasterMode();                   //设置I2C为主机模式
    I2C_SetClockDivider(23);            //设置I2C为主机模式时钟

    I2C_Enable();                       //使能I2C功能

    DMA_I2C_EnableDMA();                //使能I2C DMA
    DMA_I2C_SetDMAAmount(I2C_DMARXSIZE - 1); //使能I2C DMA发送/接收总字节数
    DMA_I2C_SetRxAmount(I2C_DMARXSIZE - 1); //设置I2C DMA接收总字节数
    DMA_I2C_SetRxAddress(I2CDMARxBufferA); //设置I2C DMA接收缓冲区地址
    DMA_I2C_SetInterval(I2C_DMAITV);    //设置I2C DMA发送/接收字节间隔时间（系统时钟）
    DMA_I2C_ClearFIFO();                //清空I2C DMA接收FIFO缓冲区
    DMA_I2C_ClearRxFlag();              //清除I2C 接收DMA中断标志
    DMA_I2C_SetRxBusPriority(2);        //设置总线访问为较高优先级
    DMA_I2C_SetRxIntPriority(2);        //设置中断为较高优先级
    DMA_I2C_EnableRxInt();              //使能I2C DMA接收中断
    DMA_I2C_EnableRx();                 //使能I2C DMA接收功能
//  DMA_I2C_TriggerRx();                //触发I2C DMA接收

    //<<AICUBE_USER_I2C_INITIAL_BEGIN>>
    // 在此添加用户初始化代码  
    //<<AICUBE_USER_I2C_INITIAL_END>>
}

////////////////////////////////////////
// I2C主机模式等待命令完成
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void I2C_MasterWait(void)
{
    while (!I2C_CheckMasterFlag());     //等待完成标志
    I2C_ClearMasterFlag();              //清除完成标志
    I2C_Idle();                         //恢复IDLE状态
}

////////////////////////////////////////
// I2C主机模式发送起始信号
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void I2C_MasterStart(void)
{
    I2C_Start();                        //触发主机模式起始命令
    I2C_MasterWait();                   //等待命令完成
}

////////////////////////////////////////
// I2C主机模式发送停止信号
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void I2C_MasterStop(void)
{
    I2C_Stop();                         //触发主机模式停止命令
    I2C_MasterWait();                   //等待命令完成
}

////////////////////////////////////////
// I2C主机模式发送起始信号+1字节数据
// 入口参数: dat (待发送的字节数据)
// 函数返回: 0   (接收的应答信号为ACK)
//           1   (接收的应答信号为NAK)
////////////////////////////////////////
BOOL I2C_MasterStartSendByte(uint8_t dat)
{
    I2C_WriteData(dat);                 //将数据写入I2C数据寄存器
    I2C_StartSendDataRecvACK();         //触发主机模式起始信号+写数据+读取ACK组合命令
    I2C_MasterWait();                   //等待命令完成

    return I2C_MasterReadACK();         //读取并返回应答信号
}

////////////////////////////////////////
// I2C主机模式发送1字节数据
// 入口参数: dat (待发送的字节数据)
// 函数返回: 0   (接收的应答信号为ACK)
//           1   (接收的应答信号为NAK)
////////////////////////////////////////
BOOL I2C_MasterSendByte(uint8_t dat)
{
    I2C_WriteData(dat);                 //将数据写入I2C数据寄存器
    I2C_SendDataRecvACK();              //触发主机模式写数据+读取ACK组合命令
    I2C_MasterWait();                   //等待命令完成

    return I2C_MasterReadACK();         //读取并返回应答信号
}

////////////////////////////////////////
// I2C主机模式接收1字节数据
// 入口参数: ack (待发送的应答信号)
// 函数返回:     (接收的字节数据)
////////////////////////////////////////
uint8_t I2C_MasterReadByte(BOOL ack)
{
    uint8_t dat;

    if (!ack)
        I2C_RecvDataSendACK();          //触发主机模式读数据+返回ACK命令
    else
        I2C_RecvDataSendNAK();          //触发主机模式读数据+返回NAK命令
    I2C_MasterWait();                   //等待命令完成
    dat = I2C_ReadData();               //读取接收的数据

    return dat;                         //返回接收的数据
}

////////////////////////////////////////
// I2C主机模式DMA方式发送数据
// 入口参数: cnt (DMA发送数据数量)
// 函数返回: 无
////////////////////////////////////////
void I2C_DMA_MasterTriggerSend(uint16_t cnt)
{
    DMA_I2C_DisableDMA();               //写DMA触发命令前须先关闭DMA
    I2C_StartSendDataRecvACK();         //I2C DMA发送数据必须使用09H命令
    DMA_I2C_EnableDMA();                //发送DMA命令前，先使能I2C DMA功能

    DMA_I2C_SetDMAAmount(cnt - 1);      //使能I2C DMA发送/接收总字节数
    DMA_I2C_SetTxAmount(cnt - 1);       //设置I2C DMA发送总字节数
    DMA_I2C_ClearTxFlag();              //清除I2C 发送DMA中断标志
    DMA_I2C_TriggerTx();                //触发I2C DMA发送
}

////////////////////////////////////////
// I2C主机模式DMA方式读取数据
// 入口参数: cnt (DMA读取数据数量)
// 函数返回: 无
////////////////////////////////////////
void I2C_DMA_MasterTriggerRead(uint16_t cnt)
{
    DMA_I2C_DisableDMA();               //写DMA触发命令前须先关闭比DMA
    I2C_MasterSetACK();                 //(重要！！！需要先设置好主机读取数据后的ACK信号)
    I2C_RecvDataSendACK();              //I2C DMA接收数据必须使用11H命令
    DMA_I2C_EnableDMA();                //发送DMA命令前，先使能I2C DMA功能

    DMA_I2C_SetRxAddress(g_I2cDmaDb.pBuf[g_I2cDmaDb.dmaIdx]); //设置I2C DMA接收缓冲区地址

    DMA_I2C_SetDMAAmount(cnt - 1);      //使能I2C DMA发送/接收总字节数
    DMA_I2C_SetRxAmount(cnt - 1);       //设置I2C DMA接收总字节数
    DMA_I2C_ClearRxFlag();              //清除I2C 接收DMA中断标志
    DMA_I2C_TriggerRx();                //触发I2C DMA接收
}


////////////////////////////////////////
// I2C接收DMA中断服务程序
// 入口参数: 无
// 函数返回: 无
////////////////////////////////////////
void DMA_I2CRX_ISR(void) interrupt DMA_I2CR_VECTOR
{
    if (DMA_I2C_CheckRxFlag())
    {
        g_I2cDmaDb.readyIdx  = g_I2cDmaDb.dmaIdx;   // 刚写完的就是就绪缓冲
        g_I2cDmaDb.dmaIdx   ^= 1;                    // 异或：同为0，异为1；切换到另一个缓冲区供下次使用
        g_I2cDmaDb.dataReady = 1;
        DMA_I2C_ClearRxFlag();
    }
}


//<<AICUBE_USER_FUNCTION_IMPLEMENT_BEGIN>>
// 在此添加用户函数实现代码
void mpu6050_init(void)
{
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址
    I2C_MasterSendByte(PWR_MGMT_1); // 选择电源管理寄存器
    I2C_MasterSendByte(0x80);   // 复位MPU6050
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(100); // 等待复位完成
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址 
    I2C_MasterSendByte(PWR_MGMT_1); // 选择电源管理寄存器
    I2C_MasterSendByte(0x01);   // 设置时钟源为PLL X轴陀螺仪
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(10); // 等待设置完成
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址
    I2C_MasterSendByte(CONFIG); // 选择配置寄存器
    I2C_MasterSendByte(0x03);   // 设置低通滤波,带宽为42Hz
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(10); // 等待设置完成
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址
    I2C_MasterSendByte(GYRO_CONFIG); // 选择陀螺仪配置寄存器
    I2C_MasterSendByte(0x10);   // 设置陀螺仪量程为1000度/秒
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(10); // 等待设置完成
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址
    I2C_MasterSendByte(ACCEL_CONFIG); // 选择加速度计配置寄存器
    I2C_MasterSendByte(0x10);   // 设置加速度计量为8g
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(10); // 等待设置完成
    I2C_MasterStartSendByte(I2C_SLAW); // 发送从机写地址
    I2C_MasterSendByte(SMPLRT_DIV); // 选择采样率分频寄存器
    I2C_MasterSendByte(0x00);   // 设置采样率为1kHz
    I2C_MasterStop(); // 停止I2C通信
    delay_ms(10); // 等待设置完成
}

uint8_t *I2C_DMA_ZeroCopyGetMPU6050(uint8_t reg, uint8_t size)
{
    // 如果上一帧数据尚未被释放，则不能发起新的读取
    if (g_I2cDmaDb.dataReady == TRUE) return NULL;

    while (I2C_CheckMasterBusy());
    I2C_ClearMasterFlag();

    DMA_I2C_DisableDMA();
    I2C_MasterStartSendByte(I2C_SLAW);
    I2C_MasterSendByte(reg);
    I2C_MasterStartSendByte(I2C_SLAR);
    
    // DMA 读取 size 字节（硬件自动管理 ACK/NAK，最后一字节自动发 NAK）
    I2C_DMA_MasterTriggerRead(size);
    while (g_I2cDmaDb.dataReady == FALSE);
    // 发送 STOP 条件，释放 I2C 总线（AI8051U 硬件不会在 DMA 完成后自动产生 STOP）
    I2C_MasterStop();

    return g_I2cDmaDb.pBuf[g_I2cDmaDb.readyIdx];
}

////////////////////////////////////////
// 释放零拷贝缓冲区（处理完数据后必须调用）
////////////////////////////////////////
void I2C_DMA_ReleaseReadBuf(void)
{
    g_I2cDmaDb.dataReady = FALSE; // 单字节赋值，原子操作
}
//<<AICUBE_USER_FUNCTION_IMPLEMENT_END>>


