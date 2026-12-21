################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Extern/Common/CAN_Tx.c \
../Extern/Common/Uart1_Buffer.c 

OBJS += \
./Extern/Common/CAN_Tx.o \
./Extern/Common/Uart1_Buffer.o 

C_DEPS += \
./Extern/Common/CAN_Tx.d \
./Extern/Common/Uart1_Buffer.d 


# Each subdirectory must supply rules for building sources it contributes
Extern/Common/%.o Extern/Common/%.su Extern/Common/%.cyclo: ../Extern/Common/%.c Extern/Common/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F407xx -c -I../Core/Inc -I../Motor_Drivers -I../Applacation -I../TWO_Borad_Connect -I../Extern -I../Wheel_kinematics -I../RC_Control_Computation -I../PID -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Extern-2f-Common

clean-Extern-2f-Common:
	-$(RM) ./Extern/Common/CAN_Tx.cyclo ./Extern/Common/CAN_Tx.d ./Extern/Common/CAN_Tx.o ./Extern/Common/CAN_Tx.su ./Extern/Common/Uart1_Buffer.cyclo ./Extern/Common/Uart1_Buffer.d ./Extern/Common/Uart1_Buffer.o ./Extern/Common/Uart1_Buffer.su

.PHONY: clean-Extern-2f-Common

