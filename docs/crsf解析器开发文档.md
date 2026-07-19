# CRSF协议解析器开发文档（面向嵌入式系统）

## 帧结构详解

CRSF（Crossfire）是一种高效、低延迟的串行通信协议，广泛应用于飞控、接收机与遥控设备之间的遥测和控制。其帧结构设计紧凑，支持广播与点对点通信，适用于资源受限的单片机系统。

### 字节序与通用规则

- **字节序**：所有多字节字段均采用**大端序（Big Endian）**，高位字节在前。
- **同步字节**：串行通信中固定为 `0xC8`；EdgeTX兼容模式下可接受 `0xEE` 作为起始符，但向外发送必须使用 `0xC8` <sup>[1]</sup>。
- **帧长度（LEN）**：
  - 标准帧：`LEN = 负载长度 + 2`（类型 + CRC）
  - 扩展帧：`LEN = 负载长度 + 4`（类型 + 目标地址 + 源地址 + CRC）
- **CRC-8校验**：使用多项式 `0xD5`，初始值为 `0xFF`，校验范围从“类型”字段开始至“负载”末尾 <sup>[1]</sup>。


### 标准帧格式（Type: 0x00–0x27）

标准帧用于广播消息或全局状态上报，无需目标/源地址。

| 字段       | 长度 | 说明                     |
|------------|------|--------------------------|
| 同步字节   | 1B   | `0xC8`                   |
| LEN        | 1B   | 类型+负载+CRC 总长       |
| Type       | 1B   | 功能标识                 |
| Payload    | 可变 | 业务数据                 |
| CRC        | 1B   | CRC-8                    |

#### 常见标准帧类型

| Type (Hex) | 名称             | 负载结构                                                                 |
|-----------|------------------|--------------------------------------------------------------------------|
| `0x02`    | GPS 数据         | 纬度(int32)/经度(int32)/地速(uint16)/航向(uint16)/高度(uint16)/卫星数(uint8) |
| `0x08`    | 电池传感器       | 电压(mV×100)/电流(mA×100)/容量(mAh)/电量(%)                               |
| `0x16`    | RC通道打包       | 16通道×11位=22字节压缩数据                                               |
| `0x1E`    | 姿态数据         | 俯仰/横滚/偏航角（各uint16，单位0.1°）                                   |
| `0x0B`    | 心跳帧           | 源设备地址（uint8），用于链路保活                                         |

### 扩展帧格式（Type ≥ 0x28）

扩展帧用于点对点参数交互，包含目标与源地址。

| 字段         | 长度 | 说明                     |
|--------------|------|--------------------------|
| 同步字节     | 1B   | `0xC8`                   |
| LEN          | 1B   | 类型+目标+源+负载+CRC     |
| Type         | 1B   | 功能标识                 |
| 目标地址     | 1B   | 接收方设备地址           |
| 源地址       | 1B   | 发送方设备地址           |
| Payload      | 可变 | 业务数据                 |
| CRC          | 1B   | CRC-8                    |

> 最大有效载荷长度为 **58字节**。

#### 常见扩展帧类型

| Type (Hex) | 名称             | 用途                         |
|-----------|------------------|------------------------------|
| `0x28`    | Device Ping      | 广播探测设备在线状态         |
| `0x29`    | Device Info      | 返回设备名、固件版本等信息   |
| `0x2D`    | 参数写入         | 向目标设备下发配置参数       |

### 命令帧结构（Type: 0x32）

命令帧支持复杂操作，具备双层校验机制：

| 字段             | 长度 | 说明                                                                 |
|------------------|------|----------------------------------------------------------------------|
| 同步字节         | 1B   | `0xC8`                                                              |
| LEN              | 1B   | 后续总长度                                                          |
| Type             | 1B   | `0x32`                                                              |
| 目标地址         | 1B   | 接收设备地址                                                        |
| 源地址           | 1B   | 发送设备地址                                                        |
| 命令ID           | 1B   | 命令类别                                                            |
| 子命令ID         | 1B   | 具体指令                                                            |
| 负载             | 可变 | 参数                                                                |
| Command_CRC8     | 1B   | 校验目标+源+命令ID+子命令ID+负载，多项式 `0xBA`                      |
| 帧CRC            | 1B   | 校验整个帧（含Command_CRC8），多项式 `0xD5`                          |

示例：FC命令（命令ID `0x01`）中，子命令 `0x01` 表示强制解锁，可用于紧急停机。

### 常见设备地址列表

| 地址 (Hex) | 设备               |
|-----------|--------------------|
| `0xC8`    | 飞控（Betaflight/iNav） |
| `0xEC`    | CRSF接收机         |
| `0xEA`    | 遥控手柄           |
| `0xC0`    | 电流传感器         |
| `0xC2`    | GPS模块            |

应根据实际连接拓扑预设合法地址白名单，提升安全性。

## 状态机设计

为实现稳定可靠的帧同步与错误恢复，推荐采用有限状态机（FSM）处理串行输入流。该设计适配中断或轮询架构，具备高容错性。


### 状态定义与转移逻辑

| 当前状态      | 输入               | 动作                             | 下一状态        |
|---------------|--------------------|----------------------------------|-----------------|
| WAIT_SYNC     | byte == `0xC8`     | 记录同步                         | RECEIVE_LEN     |
|               | else               | 忽略                             | WAIT_SYNC       |
| RECEIVE_LEN   | len ∈ [2, 64]      | 设置预期帧长                     | RECEIVE_DATA    |
|               | else               | 重置状态                         | WAIT_SYNC       |
| RECEIVE_DATA  | 接收字节           | 缓存至缓冲区                     | CHECK_CRC（满帧）|
| CHECK_CRC     | crc_ok             | 调用处理器                       | PROCESS_PACKET  |
|               | else               | 丢弃并重置                       | WAIT_SYNC       |
| PROCESS_PACKET| 处理完成           | 触发回调                         | RESET           |
| RESET         | ——                 | 清空上下文                       | WAIT_SYNC       |

### 实现要点

- 使用环形缓冲区防止溢出；
- 应加入超时机制（建议 >5ms），检测帧间断连；
- 在中断服务程序中调用状态机入口函数，每字节触发一次状态判断；
- 支持外部强制重置接口，便于调试与故障注入测试。

## 解包逻辑说明（以RC通道为例）

RC通道数据通过 `0x16` 帧类型传输，16通道 × 11位 = 176位 = 22字节，采用小端位序（LSB first within byte）。中心值 992 对应 PWM 1500μs。

### 方法一：位域法（Bit-field）

```c
typedef struct __attribute__((packed)) {
    unsigned int ch0 : 11;
    unsigned int ch1 : 11;
    unsigned int ch2 : 11;
    unsigned int ch3 : 11;
    unsigned int ch4 : 11;
    unsigned int ch5 : 11;
    unsigned int ch6 : 11;
    unsigned int ch7 : 11;
    unsigned int ch8 : 11;
    unsigned int ch9 : 11;
    unsigned int ch10 : 11;
    unsigned int ch11 : 11;
    unsigned int ch12 : 11;
    unsigned int ch13 : 11;
    unsigned int ch14 : 11;
    unsigned int ch15 : 11;
} crsf_ch_t;

// 使用方式
crsf_ch_t *ch = (crsf_ch_t*)payload;
_channels[0] = ch->ch0; // 提取通道值
```

✅ 代码简洁  
❌ 跨平台风险高（GCC vs Keil 行为不同），不推荐用于量产固件。

### 方法二：位缓冲法（Bit Buffering）

```c
uint64_t buf = 0;
int bits = 0;
int ch_idx = 0;

for (int i = 0; i < 22; i++) {
    buf |= ((uint64_t)payload[i]) << bits;
    bits += 8;
    while (bits >= 11 && ch_idx < 16) {
        _channels[ch_idx++] = buf & 0x7FF;
        buf >>= 11;
        bits -= 11;
    }
}
```

✅ 可移植性好，逻辑清晰  
⚠️ 性能中等，适合调试与跨平台项目。

### 方法三：移位计算法（Shift-based）

```c
for (int i = 0; i < 16; i++) {
    int start_bit = i * 11;
    int byte_idx = start_bit / 8;
    int bit_shift = start_bit % 8;
    uint32_t data = *(const uint32_t*)&payload[byte_idx];
    _channels[i] = (data >> bit_shift) & 0x7FF;
}
```

✅ 效率最高，适合高频更新场景  
⚠️ 注意内存越界（最多读3字节），建议添加边界检查或使用 `memcpy` 安全读取。

### 选型建议

| 场景                 | 推荐方法           |
|----------------------|--------------------|
| 快速原型开发         | 位域法（仅限GCC） |
| 跨平台固件           | 位缓冲法           |
| 高频更新飞控         | 移位计算法         |


## 错误处理机制

### CRC校验失败应对

CRC校验失败是常见通信异常，需系统排查。

- **可能原因**：
  - 波特率不匹配（如 420800 vs 400000）
  - 电源噪声干扰导致信号畸变
  - CRC算法实现错误（初始值非 `0xFF` 或反馈值误用 `0x07`）
  - 数据范围错误（未正确包含“类型”字段）

- **处理策略**：
  - 自动丢弃当前帧并重置状态机；
  - 连续N次失败（如5次）触发告警输出（LED闪烁或日志）；
  - 记录错误帧内容用于离线分析；
  - 建议加入CRC自检函数，在启动时验证算法正确性。

### 同步丢失恢复

- **检测机制**：
  - 帧间超时 >5ms 判定为断连；
  - 心跳帧（`0x0B`）超时超过3个周期视为设备离线。

- **恢复动作**：
  - 强制进入 `WAIT_SYNC` 状态重新对齐；
  - 触发Fail-Safe模式，停止执行依赖遥测的飞行逻辑。

### Fail-Safe安全措施建议

- 油门通道默认归零；
- 其他舵面保持中立（PWM 1500μs）；
- 支持外部配置Fail-Safe值表；
- 结合 `LINK_STATISTICS` 帧预判链路质量，提前降级至姿态模式或返航；
- 在飞控中实现“最后已知有效帧”缓存，避免瞬时丢包导致失控。

## 实用代码片段

### CRC-8算法实现（直接法）

```c
uint8_t crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0xFF; // 初始值必须为0xFF
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0xD5; // 注意：此处使用0xD5而非0x07
            else
                crc <<= 1;
        }
    }
    return crc;
}
```

> 说明：多项式 `x^8 + x^2 + x^1 + 1` 对应十六进制 `0x07`，但在MSB优先左移模式下，反馈常数为 `0xD5` <sup>[1]</sup>。

### PWM值转换函数

```c
uint16_t convertCrsfToPwm(uint16_t crsf_val) {
    if (crsf_val <= 172) return 988;
    if (crsf_val >= 1811) return 2012;
    return (uint16_t)(988.0f + (crsf_val - 172.0f) * 1024.0f / 1639.0f);
}
```

> 数学关系：PWM = 988 + (CRSF - 172) × 1024 / 1639，斜率约 6.24 μs/单位。

### 示例：状态机主循环（轮询版）

```c
void crsf_task_polling() {
    while (uart_available()) {
        uint8_t b = uart_read();
        crsf_state_machine(b); // 单字节驱动状态流转
    }
}
```

> 适用于FreeRTOS任务或裸机主循环，若使用DMA+中断，应在DMA完成回调中批量调用此函数。

[1]:https://www.cnblogs.com/BBoolee/articles/19306412 "CRSF 协议详细设计 - Afangdong - 博客园"
