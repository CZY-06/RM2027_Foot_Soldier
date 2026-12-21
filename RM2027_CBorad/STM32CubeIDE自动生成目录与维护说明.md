# STM32CubeIDE 自动生成目录与维护说明

打开 [RM2027_CBorad.ioc](RM2027_CBorad.ioc) 并点击 **Generate Code**，CubeIDE 内置的 CubeMX 生成器会按配置更新初始化代码、依赖库和工程文件。随后执行 **Build Project**，构建器才会生成固件和编译产物。下面按本工程的实际目录说明各自的来源与维护方式。

## Generate Code 会更新哪些目录

| 目录 | 本工程里的内容 | 平时怎么维护 |
| --- | --- | --- |
| [`Core/Inc/`](Core/Inc/板级配置与外设句柄说明.md) | 外设声明、引脚宏和配置头文件，包括 `main.h`、`stm32f4xx_hal_conf.h`、`FreeRTOSConfig.h` | 改引脚、外设和 RTOS 参数时，从 `.ioc` 配置。工程自有的 `Board_Config.h` 也在这里，板卡角色按工程约定维护 |
| [`Core/Src/`](Core/Src/CubeMX外设初始化与任务入口说明.md) | `main.c`、`can.c`、`usart.c`、`dma.c`、`stm32f4xx_it.c`、`freertos.c` 等初始化、IRQ 和任务入口 | 外设初始化由生成器维护。业务接入放在相应的 `USER CODE` 区 |
| [`Core/Startup/`](Core/Startup/STM32F407启动文件与中断向量说明.md) | 对应 STM32F407 的启动汇编、复位入口和中断向量表 | 由芯片型号和工程模板决定，日常使用时直接保留 |
| [`Drivers/`](Drivers/STM32外设驱动与CMSIS依赖说明.md) | 从 STM32 固件包复制的 HAL、CMSIS 及器件头文件 | 业务模块通过对应头文件使用这些接口。外设参数在 `.ioc` 中配置 |
| [`Middlewares/`](Middlewares/CubeIDE生成的中间件依赖说明.md) | 从 STM32 固件包复制的 FreeRTOS 内核、CMSIS-RTOS2 适配层和 Cortex-M4F 移植代码 | 保留这份库。CubeIDE 和 PlatformIO 共用它。业务模块通过 `cmsis_os2.h` 或 FreeRTOS 原生头文件调用接口 |

本工程在 **Project Manager → Code Generator** 选择了 **Copy only the necessary library files**，并启用了 FreeRTOS 的 `CMSIS_V2` 接口。因此重新生成时，CubeMX 会按配置在 `Middlewares/Third_Party/FreeRTOS/Source/` 放置库文件。生成目录会随启用的组件和库文件复制选项而变化。 [ST 官方手册 UM1718](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf)

## 工程配置和构建产物

| 路径 | 来源和用途 |
| --- | --- |
| `RM2027_CBorad.ioc` | 在图形界面编辑并保存的配置，是后续重新生成的输入 |
| `.project`、`.cproject`、`.mxproject` | IDE 工程描述、编译和包含路径、生成器文件清单。重新生成时应留意这些路径是否随工程配置更新 |
| `.settings/` | CubeIDE 的项目级设置，例如语言服务和项目偏好 |
| `STM32F407IGHX_FLASH.ld`、`STM32F407IGHX_RAM.ld` | 工程提供的链接脚本，分别定义对应的内存布置。当前常规固件使用 FLASH 脚本 |
| `Debug/`、`Release/` | CubeIDE 构建时生成的 makefile、目标文件、依赖文件及 `.elf`、`.map` 等产物。可以从源文件重新构建 |
| `.metadata/`、`.pio/` | 分别是 Eclipse/CubeIDE 工作区状态和 PlatformIO 的本地构建目录 |

## 修改时从哪里入手

1. **改硬件或 RTOS 配置。** 在 `.ioc` 修改引脚、时钟、CAN、UART、DMA、中断优先级或任务参数，然后点击 **Generate Code**。
2. **加业务逻辑。** `Applacation/` 组织应用调用，`Extern/` 封装业务实现。需要从生成代码接入时，检查 **Keep User Code when re-generating** 已勾选，并把头文件和调用写进各自对应的 `USER CODE BEGIN` 与 `USER CODE END` 区。已有例子是 `Core/Src/freertos.c` 中三个任务各自在 USER CODE 内调用 `Process_Manager_DefaultTask()`、`Process_Manager_ControlTask()` 和 `Process_Manager_DiagnosticsTask()`。USART1 IRQ 入口保存在 `stm32f4xx_it.c` 末尾 USER CODE 中，CubeIDE 的 USART1 Generate IRQ handler 当前关闭，NVIC 初始化继续生成。
3. **生成后核对并构建。** 看一次 Git diff，确认业务入口还在、库的包含路径指向实际目录，再构建。如果提示找不到 `Middlewares/...` 下的头文件，从目录是否存在和构建配置中的包含路径查起。

## 为什么写这份文档

整理任务管理模块时，我一开始把 `Middlewares/` 当成团队对接时额外加进来的代码，想和业务逻辑一起搬进 `Extern/`。后来发现，每次点 **Generate Code**，CubeIDE 都会按 `.ioc` 把 FreeRTOS 放回 `Middlewares/`，并更新包含路径。来回搬动或删除目录，反而让工程配置和磁盘上的文件对不上，产生了找不到头文件的警告。

把这次经历记下来，是为了让下一个接手的人看到新目录时先确认它的来源，知道哪些参数去 `.ioc` 改、哪些库直接调用，以及自己的业务逻辑该放在哪里，避免再花时间反复删目录和改路径。
