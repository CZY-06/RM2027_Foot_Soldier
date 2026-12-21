################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Extern/Classic/Chassis_Brake.c \
../Extern/Classic/Chassis_Heading.c \
../Extern/Classic/Chassis_Math.c \
../Extern/Classic/Chassis_SpeedControl.c \
../Extern/Classic/Chassis_Wheels.c 

OBJS += \
./Extern/Classic/Chassis_Brake.o \
./Extern/Classic/Chassis_Heading.o \
./Extern/Classic/Chassis_Math.o \
./Extern/Classic/Chassis_SpeedControl.o \
./Extern/Classic/Chassis_Wheels.o 

C_DEPS += \
./Extern/Classic/Chassis_Brake.d \
./Extern/Classic/Chassis_Heading.d \
./Extern/Classic/Chassis_Math.d \
./Extern/Classic/Chassis_SpeedControl.d \
./Extern/Classic/Chassis_Wheels.d 


# Each subdirectory must supply rules for building sources it contributes
Extern/Classic/%.o Extern/Classic/%.su Extern/Classic/%.cyclo: ../Extern/Classic/%.c Extern/Classic/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F407xx -c -I../Core/Inc -I../Motor_Drivers -I../Applacation -I../TWO_Borad_Connect -I../Extern -I../Wheel_kinematics -I../RC_Control_Computation -I../PID -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Extern-2f-Classic

clean-Extern-2f-Classic:
	-$(RM) ./Extern/Classic/Chassis_Brake.cyclo ./Extern/Classic/Chassis_Brake.d ./Extern/Classic/Chassis_Brake.o ./Extern/Classic/Chassis_Brake.su ./Extern/Classic/Chassis_Heading.cyclo ./Extern/Classic/Chassis_Heading.d ./Extern/Classic/Chassis_Heading.o ./Extern/Classic/Chassis_Heading.su ./Extern/Classic/Chassis_Math.cyclo ./Extern/Classic/Chassis_Math.d ./Extern/Classic/Chassis_Math.o ./Extern/Classic/Chassis_Math.su ./Extern/Classic/Chassis_SpeedControl.cyclo ./Extern/Classic/Chassis_SpeedControl.d ./Extern/Classic/Chassis_SpeedControl.o ./Extern/Classic/Chassis_SpeedControl.su ./Extern/Classic/Chassis_Wheels.cyclo ./Extern/Classic/Chassis_Wheels.d ./Extern/Classic/Chassis_Wheels.o ./Extern/Classic/Chassis_Wheels.su

.PHONY: clean-Extern-2f-Classic

