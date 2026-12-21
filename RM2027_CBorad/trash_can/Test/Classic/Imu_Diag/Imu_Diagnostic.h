/**
  * @file    Imu_Diagnostic.h
  * @brief   下板 BMI088 只读诊断入口，不启动电机和 CAN 发送。
  */
#ifndef RM2027_IMU_DIAGNOSTIC_H
#define RM2027_IMU_DIAGNOSTIC_H           /*!< 防止重复包含 Imu_Diagnostic.h。 */

void ImuDiagnostic_Init(void);
void ImuDiagnostic_Poll(void);
void ImuDiagnostic_ControlPoll(void);
void ImuDiagnostic_ReportPoll(void);
#endif
