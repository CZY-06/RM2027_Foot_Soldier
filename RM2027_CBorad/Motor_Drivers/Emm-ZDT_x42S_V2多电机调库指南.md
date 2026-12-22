# ZDT X42S V2（Emm5.0 固件）驱动接口与调试指南

[电机型号索引](../README.md#电机驱动) · [接口速查表](#接口速查表) · [多电机调用示例](#多电机调用示例) · [驱动头文件](Emm-ZDT_x42S_V2_Driver.h) · [驱动实现](Emm-ZDT_x42S_V2_Driver.c)

## 接口速查表

### 函数接口

| 函数 | 参数意义 | 用途 |
| --- | --- | --- |
| `ZDT_Emm_StructInit(&ZDT_Emm_InitStructure)` | `ZDT_Emm_InitStructure`：`ZDT_Emm_InitTypeDef` 初始化结构体 | 填默认 CAN 和地址 |
| `ZDT_Emm_Init(&ZDT_Emm_Handle, &ZDT_Emm_InitStructure)` | 实例输出、CAN、地址 1～255 | 初始化驱动实例 |
| `ZDT_Emm_Enable(&motor, enable, sync)` | `enable`：0 禁用、1 使能；`sync`：0 立即、1 等同步 | 使能或禁用电机 |
| `ZDT_Emm_Stop(&motor, sync)` | 电机实例、同步标志 | 停止运动 |
| `ZDT_Emm_TriggerSync(can)` | 共享 CAN 句柄 | 触发已缓存的同步命令 |
| `ZDT_Emm_SetSpeed(&motor, direction, speedRPM, accelLevel, sync)` | 方向：0 顺时针/1 逆时针；转速 RPM；加速度档位 0～255；同步标志 | 发送速度模式命令，转速最大 3000 RPM |
| `ZDT_Emm_SetPosition(&motor, direction, speedRPM, accelLevel, pulses, mode, sync)` | 方向；速度 RPM；加速度档位；脉冲数；模式 0 相对目标/1 绝对/2 相对实时位置；同步标志 | 发送位置模式命令 |
| `ZDT_Emm_ReadSpeed(&motor)` | 电机实例 | 请求实时转速 |
| `ZDT_Emm_ReadPosition(&motor)` | 电机实例 | 请求实时位置 |
| `ZDT_Emm_DecodeReply(&motor, can, &header, data, &reply)` | 实例、接收 CAN、帧头、数据、解析输出 | 解码本实例命令应答或读数帧 |

### 配置与反馈字段

| 字段 | 意义 |
| --- | --- |
| `ZDT_Emm_InitTypeDef.CAN` | 电机连接的 CAN 外设 |
| `ZDT_Emm_InitTypeDef.Address` | 实物地址 1～255 |
| `Reply.Code` / `Reply.Status` | 回复功能码 / 命令状态码 |
| `Reply.SpeedRPM` | 0x35 回复的有符号转速，RPM |
| `Reply.PositionDeg` | 0x36 回复的有符号实时角度，度 |

发送函数返回 `HAL_StatusTypeDef`。`HAL_OK` 表示已提交发送，`HAL_BUSY` 表示队列忙，`HAL_ERROR` 表示参数无效或底层发送失败。

## 多电机调用示例

板卡版本 V2.0，电机菜单选择 CAN、与主控相同的波特率和固定校验 0x6B。两台电机分别设置地址 1、2。速度命令单位为 **RPM**；位置命令单位为 **脉冲，取决于步距角和细分**。初始化仅绑定地址。速度、位置、同步、停止以及读数接口见 [Emm-ZDT_x42S_V2_Driver.h](Emm-ZDT_x42S_V2_Driver.h)。

### RoboMaster C 型板接收配置

使用 CAN1 的过滤器 bank 1（bank 0 可留给标准帧电机），32 位列表精确匹配地址 1、2 的扩展数据帧。CAN2 过滤器从 bank 14 开始，多个模块须使用相同分界值。过滤器统一配置后，只启动一次 CAN1。

```c
#include "Emm-ZDT_x42S_V2_Driver.h"
#include "can.h"

static ZDT_Emm_HandleTypeDef motors[2];

static HAL_StatusTypeDef InitStepperMotors(void)
{
  ZDT_Emm_InitTypeDef ZDT_Emm_InitStructure;
  ZDT_Emm_StructInit(&ZDT_Emm_InitStructure);
  ZDT_Emm_InitStructure.CAN = &hcan1;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    ZDT_Emm_InitStructure.Address = i + 1U;
    if (ZDT_Emm_Init(&motors[i], &ZDT_Emm_InitStructure) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 1U;
  filter.SlaveStartFilterBank = 14U;
  filter.FilterMode = CAN_FILTERMODE_IDLIST;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  uint32_t first = (0x100U << 3) | CAN_ID_EXT;
  uint32_t second = (0x200U << 3) | CAN_ID_EXT;
  filter.FilterIdHigh = first >> 16;
  filter.FilterIdLow = first & 0xFFFFU;
  filter.FilterMaskIdHigh = second >> 16;
  filter.FilterMaskIdLow = second & 0xFFFFU;
  return HAL_CAN_ConfigFilter(&hcan1, &filter);
}
```

### 先读位置

执行 MX_CAN1_Init、InitStepperMotors，调用 HAL_CAN_Start 和 HAL_CAN_ActivateNotification（CAN_IT_RX_FIFO0_MSG_PENDING） 后，调用 `ZDT_Emm_ReadPosition(&motors[0])`。地址 1 对应扩展 ID 0x100，发送数据为 `36 6B`。在应用统一 FIFO0 分发处用 `ZDT_Emm_DecodeReply(&motors[i], can, &header, data, &reply)` 匹配实例。reply.Code 为 0x36 且数据帧为 7 字节时读取 PositionDeg，0x35 且为 5 字节时读取 SpeedRPM。3 字节回复读取 Status，0x02 表示接受，0x9F 表示动作完成，0xE2/0xEE 表示错误。解析成功只说明帧格式正确。

### 运动调用

发送 `ZDT_Emm_Enable(&motors[0], 1U, 0U)` 后等待设备应答。低速示例为 `ZDT_Emm_SetSpeed(&motors[0], 0U, 10U, 10U, 0U)`，目标 10 RPM。停止用 `ZDT_Emm_Stop(&motors[0], 0U)`。同步位置控制时，分别给两个实例调用 SetPosition，最后一个参数置 1；确认各自缓存成功后用 `ZDT_Emm_TriggerSync(&hcan1)` 广播触发。广播作用于总线上所有已缓存同步命令的设备。

HAL_OK 表示整条命令已进入主控发送邮箱。HAL_BUSY 表示可用槽位不足，本次未入队。若硬件报错中断多包发送，检查总线和设备应答后再决定是否重新发送。不要盲目重复相对运动。最长命令占用 2 个发送邮箱。本例由同一任务发送 ZDT 命令，多包命令按包序号递增提交。手册参考 §4.2、§5.3、§5.5.11 和 §5.5.13。
