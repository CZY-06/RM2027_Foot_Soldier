# Classic 接口速查表

底盘 C 板通过 CAN2 控制四台 M3508 + C620。按电调 ID 排列为右前 1、左前 2、左后 3、右后 4。

| 函数 | 参数及返回值 | 调用时机 |
| --- | --- | --- |
| `ClassicApp_Init(can)` | 传入已完成外设初始化的 CAN2 句柄，返回 HAL 状态 | 底盘测试启动时调用一次 |
| `ClassicApp_Poll()` | 无参数 | 遥控轮询后调用，更新四轮速度控制、键盘仲裁和停车状态 |
| `ClassicApp_KeyboardOverride()` | 返回键盘、单轮测试或急停是否接管 | 读取本测试的输入接管状态 |
| `ClassicApp_Report()` | 无参数 | 在底盘轮询之后输出文本诊断或 JustFloat 波形 |

车轮闭环、轮序和转向配置见 [Chassis_Wheels.c](../../Extern/Classic/Chassis_Wheels.c)。串口文本字段见 [Classic_Diagnostics.c](../../Letter/Classic_Diagnostics.c)。键控页面保留在 [keyboard.html](../../trash_can/Test/Classic/keyboard.html)。

摇杆平移/旋转比例和更新周期在 `Extern/Classic/Chassis_Wheels.c`，单轮速度 PI、积分和电流限幅在 `Extern/Classic/Chassis_SpeedControl.c`。出现目标速度过高时先检查运动学与缩放，误差大或振荡时再按[底盘控制调参指南](../../Extern/Classic/底盘控制接口参数与调试指南.md)逐项调整。
