// ====================== can_interface.h ======================
// 20250924
#ifndef CAN_INTERFACE_H
#define CAN_INTERFACE_H

#include "main.h"
#include "fdcan.h"
#include "inverter_state.h"
#include "canid.h"
#include "pid.h"
#include <stdint.h>
#include <string.h>

// 只保留在其他地方沒有定義的宏
// 移除重複定義的 HW_OC_TIME, ENC_TIME, MOS_OTP, MOT_OTP, MOT_UTP

// CAN接口結構體
typedef struct {
    // 接收控制相關
    uint16_t control_word;
    float percent_torque_requested;
    uint32_t can_timer;
    uint8_t communication_active;
    
    // 發送計數器
    uint16_t heartbeat_counter;
    uint16_t status_counter;
    uint16_t temp_counter;
    uint16_t state_counter;
    uint16_t param_counter;
    
    // 時間同步相關
    uint8_t datetime_received;
    
    // 參數配置相關
    uint8_t param_config_active;
    
    // 頻率參考
    int frequency;
    
} can_interface_t;

// CAN接口函數
void CAN_Interface_Init(can_interface_t* can_if, int system_frequency);
void CAN_Interface_ProcessRxFifo0(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
void CAN_Interface_ProcessRxFifo1(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs);
void CAN_Interface_UpdateCounters(can_interface_t* can_if);
void CAN_Interface_SendHeartbeat(can_interface_t* can_if);
void CAN_Interface_SendState(can_interface_t* can_if, uint16_t dcv, int16_t dca);
void CAN_Interface_SendStatus(can_interface_t* can_if, uint16_t status, int16_t torque, int16_t rpm);
void CAN_Interface_SendTemperature(can_interface_t* can_if, uint16_t* adc_temp_data);
void CAN_Interface_SendParameters(can_interface_t* can_if);
void CAN_Interface_HandleError(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs);
void CAN_Interface_Configure(void);

// 獲取狀態函數
float CAN_Interface_GetTorqueRequest(can_interface_t* can_if);
uint16_t CAN_Interface_GetControlWord(can_interface_t* can_if);
uint8_t CAN_Interface_IsActive(can_interface_t* can_if);
void CAN_Interface_ResetTimer(can_interface_t* can_if);

#endif