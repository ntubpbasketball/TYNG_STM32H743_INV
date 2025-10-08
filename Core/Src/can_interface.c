// ====================== can_interface.c ======================
// 20250924
#include "can_interface.h"
#include "gpio.h"
#include "time.h"

// 外部變量聲明（來自main.c）
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_TxHeaderTypeDef HeartBeatHeader, TempHeader, StateHeader, StatusHeader, PerameterHeader;
extern FDCAN_RxHeaderTypeDef RxHeader1;

// 控制器和系統狀態外部變量
extern pidc_t pid_controller_current_Iq, pid_controller_current_Id, pid_controller_current_Iabc[3];
extern float zero_electric_angle, Mot_Curr;
extern uint8_t fast_stop_enable;
extern INV_Statustypedef inverter_state;
extern INV_Errortypedef error_state;
extern int16_t Mot_Conv[1024];
extern uint8_t got_date;
extern RTC_HandleTypeDef hrtc;
extern float voltage_power_supply;
extern int enable_hw_oc;
extern uint8_t oc_buf[], soft_oc_buf[], enc_buf[];
extern uint16_t oc_sum, soft_oc_sum, enc_sum;
extern uint16_t oc_index, soft_oc_index, enc_index;

// 外部函數聲明
extern void set_time(uint8_t hr, uint8_t min, uint8_t sec);
extern void set_date(uint8_t year, uint8_t month, uint8_t date, uint8_t day);
extern void MX_FDCAN1_Init(void);
extern int16_t maxint16(int16_t a, int16_t b);

// CAN發送函數內部實現
static void CAN_SetMessage(FDCAN_TxHeaderTypeDef *pTxHeader, const uint8_t *pTxData);
static void CAN_ProcessControlMessage(can_interface_t* can_if, uint8_t* data);
static void CAN_ProcessTimeSync(uint8_t* data);
static void CAN_ProcessParameterConfig(uint8_t* data);
static void CAN_ProcessMotorConfig(uint8_t* data);

void CAN_Interface_Init(can_interface_t* can_if, int system_frequency) {
    // 初始化結構體
    can_if->control_word = 0;
    can_if->percent_torque_requested = 0.0f;
    can_if->can_timer = 0;
    can_if->communication_active = 0;
    can_if->heartbeat_counter = 0;
    can_if->status_counter = 0;
    can_if->temp_counter = 0;
    can_if->state_counter = 0;
    can_if->param_counter = 0;
    can_if->datetime_received = 0;
    can_if->param_config_active = 1;
    can_if->frequency = system_frequency;
    
    // 配置CAN
    CAN_Interface_Configure();
}

void CAN_Interface_ProcessRxFifo0(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) {
        HAL_GPIO_TogglePin(LED_CAN_GPIO_Port, LED_CAN_Pin);
        uint8_t rx_data[8];
        HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader1, rx_data);
        
        if(hfdcan->Instance == FDCAN1) {
            if(RxHeader1.Identifier == CAN_ID_CONTROL + MOT_ID) {
                CAN_ProcessControlMessage(can_if, rx_data);
            }
        }
    }
}

void CAN_Interface_ProcessRxFifo1(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
    if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0) {
        HAL_GPIO_TogglePin(LED_CAN_GPIO_Port, LED_CAN_Pin);
        uint8_t rx_data[16];
        HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader1, rx_data);
        
        if(hfdcan->Instance == FDCAN1) {
            if(RxHeader1.Identifier == 0x100) {
                CAN_ProcessTimeSync(rx_data);
                can_if->datetime_received = 1;
            }
            else if (RxHeader1.Identifier == 0x200) {
                if(inverter_state != STATE_RUNNING && can_if->param_config_active) {
                    CAN_ProcessParameterConfig(rx_data);
                }
            }
            else if (RxHeader1.Identifier == 0x720 + MOT_ID) {
                CAN_ProcessMotorConfig(rx_data);
            }
        }
    }
}

void CAN_Interface_UpdateCounters(can_interface_t* can_if) {
    can_if->heartbeat_counter++;
    can_if->status_counter++;
    can_if->temp_counter++;
    can_if->state_counter++;
    can_if->param_counter++;
    can_if->can_timer++;
}

void CAN_Interface_SendHeartbeat(can_interface_t* can_if) {
    if (can_if->heartbeat_counter >= (can_if->frequency / 10)) { // 10Hz
        uint8_t hb_data = 0x05;
        CAN_SetMessage(&HeartBeatHeader, &hb_data);
        can_if->heartbeat_counter = 0;
    }
}

void CAN_Interface_SendState(can_interface_t* can_if, uint16_t dcv, int16_t dca) {
    if (can_if->state_counter >= (can_if->frequency / 10)) { // 10Hz
        uint8_t state_data[4];
        state_data[0] = dcv & 0xFF;
        state_data[1] = (dcv >> 8) & 0xFF;
        state_data[2] = dca & 0xFF;
        state_data[3] = (dca >> 8) & 0xFF;
        CAN_SetMessage(&StateHeader, state_data);
        can_if->state_counter = 0;
    }
}

void CAN_Interface_SendStatus(can_interface_t* can_if, uint16_t status, int16_t torque, int16_t rpm) {
    if (can_if->status_counter >= (can_if->frequency / 100)) { // 100Hz
        uint8_t status_data[6];
        status_data[0] = status & 0xFF;
        status_data[1] = error_state;
        status_data[2] = torque & 0xFF;
        status_data[3] = (torque >> 8) & 0xFF;
        status_data[4] = rpm & 0xFF;
        status_data[5] = (rpm >> 8) & 0xFF;
        CAN_SetMessage(&StatusHeader, status_data);
        can_if->status_counter = 0;
    }
}

void CAN_Interface_SendTemperature(can_interface_t* can_if, uint16_t* adc_temp_data) {
    if (can_if->temp_counter >= (can_if->frequency / 10)) { // 10Hz
        // 外部變量聲明
        extern const int16_t Inv_Conv[1024];
        extern int16_t MCU_Conv[1024];
        
        // 計算溫度
        int16_t t_mot = Mot_Conv[adc_temp_data[2] >> 6];
        int16_t t_mcu = MCU_Conv[adc_temp_data[1] >> 6];
        int16_t t_u = Inv_Conv[adc_temp_data[3] >> 6];
        int16_t t_v = Inv_Conv[adc_temp_data[4] >> 6];
        int16_t t_w = Inv_Conv[adc_temp_data[5] >> 6];
        int16_t t_report = maxint16(t_u, maxint16(t_v, t_w));
        
        // 溫度保護檢查 - 可以通過回調函數通知main.c處理錯誤
        // if(maxint16(t_report, t_mcu) > MOS_OTP) {
        //     // 回調錯誤處理
        // }
        // if(t_mot > MOT_OTP || t_mot < MOT_UTP) {
        //     // 回調錯誤處理
        // }
        
        uint8_t temp_data[6];
        temp_data[0] = t_report & 0xFF;
        temp_data[1] = (t_report >> 8) & 0xFF;
        temp_data[2] = t_mcu & 0xFF;
        temp_data[3] = (t_mcu >> 8) & 0xFF;
        temp_data[4] = t_mot & 0xFF;
        temp_data[5] = (t_mot >> 8) & 0xFF;
        CAN_SetMessage(&TempHeader, temp_data);
        can_if->temp_counter = 0;
    }
}

void CAN_Interface_SendParameters(can_interface_t* can_if) {
    if (can_if->param_counter >= (can_if->frequency / 10)) { // 10Hz
        static uint8_t count = 0;
        
        uint8_t param_data[5] = {0};
        float val = 0.0f;
        uint8_t param_id = 0;
        
        switch(count) {
            case 0: param_id = 0x1; val = pid_controller_current_Iq.P; break;
            case 1: param_id = 0x2; val = pid_controller_current_Iq.I; break;
            case 2: param_id = 0x3; val = pid_controller_current_Iq.D; break;
            case 3: param_id = 0x11; val = pid_controller_current_Id.P; break;
            case 4: param_id = 0x12; val = pid_controller_current_Id.I; break;
            case 5: param_id = 0x13; val = pid_controller_current_Id.D; break;
            case 6: param_id = 0x21; val = pid_controller_current_Iabc[0].P; break;
            case 7: param_id = 0x22; val = pid_controller_current_Iabc[0].I; break;
            case 8: param_id = 0x23; val = pid_controller_current_Iabc[0].D; break;
            default: break;
        }
        
        param_data[0] = param_id;
        memcpy(&param_data[1], &val, 4);
        CAN_SetMessage(&PerameterHeader, param_data);
        
        count++;
        if(count >= 9) count = 0;
        can_if->param_counter = 0;
    }
}

void CAN_Interface_HandleError(can_interface_t* can_if, FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs) {
    if(hfdcan->Instance == FDCAN1) {
        HAL_GPIO_TogglePin(LED_CAN_ERR_GPIO_Port, LED_CAN_ERR_Pin);
        // 重新初始化CAN
        MX_FDCAN1_Init();
        CAN_Interface_Configure();
    }
}

void CAN_Interface_Configure(void) {
    FDCAN_FilterTypeDef can_filter_config;
    
    // 控制消息過濾器
    can_filter_config.IdType = FDCAN_STANDARD_ID;
    can_filter_config.FilterIndex = 0;
    can_filter_config.FilterType = FDCAN_FILTER_DUAL;
    can_filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    can_filter_config.FilterID1 = CAN_ID_CONTROL + MOT_ID;
    can_filter_config.FilterID2 = 0x7FF;
    can_filter_config.RxBufferIndex = 0;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter_config);
    
    // 時間同步過濾器
    can_filter_config.FilterIndex = 1;
    can_filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    can_filter_config.FilterID1 = 0x100;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter_config);
    
    // 參數配置過濾器
    can_filter_config.FilterIndex = 2;
    can_filter_config.FilterID1 = 0x200;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter_config);
    
    // 馬達配置過濾器
    can_filter_config.FilterIndex = 3;
    can_filter_config.FilterID1 = 0x720 + MOT_ID;
    HAL_FDCAN_ConfigFilter(&hfdcan1, &can_filter_config);
    
    // 全局過濾器配置
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    
    // 啟用中斷
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_FULL, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_BUS_OFF, 0);
    HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_OVERWRITE);
    
    HAL_FDCAN_Start(&hfdcan1);
}

// 獲取狀態函數
float CAN_Interface_GetTorqueRequest(can_interface_t* can_if) {
    return can_if->percent_torque_requested;
}

uint16_t CAN_Interface_GetControlWord(can_interface_t* can_if) {
    return can_if->control_word;
}

uint8_t CAN_Interface_IsActive(can_interface_t* can_if) {
    return can_if->can_timer < can_if->frequency; // 1秒超時
}

void CAN_Interface_ResetTimer(can_interface_t* can_if) {
    can_if->can_timer = 0;
}

// ====================== 內部函數實現 ======================

static void CAN_SetMessage(FDCAN_TxHeaderTypeDef *pTxHeader, const uint8_t *pTxData) {
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, pTxHeader, pTxData);
    HAL_FDCAN_Start(&hfdcan1);
}

static void CAN_ProcessControlMessage(can_interface_t* can_if, uint8_t* data) {
    int16_t torque_command;
    can_if->control_word = data[0] | ((uint16_t)data[1] << 8);
    
    if(inverter_state != STATE_ERROR) {
        // 啟用控制
        if(can_if->control_word & CTRL_ENABLE && 
           voltage_power_supply >= 20 && 
           inverter_state == STATE_READY && 
           HAL_GPIO_ReadPin(GATE_Ready_GPIO_Port, GATE_Ready_Pin) == GPIO_PIN_SET) {
            
            inverter_state = STATE_RUNNING;
            HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_RUN_GPIO_Port, LED_RUN_Pin, GPIO_PIN_SET);
            can_if->percent_torque_requested = 0;
            enable_hw_oc = 1;
            
            // 清除保護緩衝區
            for (size_t i = 0; i < HW_OC_TIME; i++) oc_buf[i] = 0;
            for (size_t i = 0; i < SOFT_OC_TIME; i++) soft_oc_buf[i] = 0;
            for (size_t i = 0; i < ENC_TIME; i++) enc_buf[i] = 0;
            oc_sum = soft_oc_sum = enc_sum = 0;
            oc_index = soft_oc_index = enc_index = 0;
            
            HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_SET);
        }
        // 停用控制
        else if(!(can_if->control_word & CTRL_ENABLE) && inverter_state == STATE_RUNNING) {
            inverter_state = STATE_READY;
            HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin, GPIO_PIN_RESET);
            can_if->percent_torque_requested = 0;
            enable_hw_oc = 0;
            HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_RESET);
        }
        else {
            enable_hw_oc = 0;
            HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_RESET);
        }
    }
    
    // 故障復位
    if((can_if->control_word & CTRL_FAULT_RESET) && inverter_state == STATE_ERROR) {
        inverter_state = STATE_READY;
        error_state = ERROR_NONE;
    }
    
    torque_command = data[2] | (data[3] << 8);
    can_if->percent_torque_requested = (float)torque_command / 1000.0f;
    CAN_Interface_ResetTimer(can_if);
    
    soft_oc_sum = 0; // 重置軟過流
}

static void CAN_ProcessTimeSync(uint8_t* data) {
    volatile uint32_t sec_from_midnight = data[0] | data[1] << 8 | data[2] << 16 | data[3] << 24;
    volatile uint16_t day_from_1984 = data[4] | data[5] << 8;
    sec_from_midnight /= 1000;
    
    time_t now = day_from_1984 * 86400 + sec_from_midnight + 441763200;
    struct tm now_tm;
    gmtime_r(&now, &now_tm);
    
    set_time(now_tm.tm_hour, now_tm.tm_min, now_tm.tm_sec);
    set_date(now_tm.tm_year - 100, now_tm.tm_mon + 1, now_tm.tm_mday, now_tm.tm_wday);
    got_date = 1;
}

static void CAN_ProcessParameterConfig(uint8_t* data) {
    float val;
    uint8_t bytes[4] = {data[1], data[2], data[3], data[4]};
    memcpy(&val, &bytes, sizeof(val));
    
    switch (data[0]) {
        case 0x1: pid_controller_current_Iq.P = val; break;
        case 0x2: pid_controller_current_Iq.I = val; break;
        case 0x3: pid_controller_current_Iq.D = val; break;
        case 0x11: pid_controller_current_Id.P = val; break;
        case 0x12: pid_controller_current_Id.I = val; break;
        case 0x13: pid_controller_current_Id.D = val; break;
        case 0x21: 
            for (size_t i = 0; i < 3; i++) pid_controller_current_Iabc[i].P = val;
            break;
        case 0x22:
            for (size_t i = 0; i < 3; i++) pid_controller_current_Iabc[i].I = val;
            break;
        case 0x23:
            for (size_t i = 0; i < 3; i++) pid_controller_current_Iabc[i].D = val;
            break;
        case 0x31: zero_electric_angle = val; break;
        case 0x41: fast_stop_enable = (uint8_t)val; break;
        default: break;
    }
}

static void CAN_ProcessMotorConfig(uint8_t* data) {
    float val;
    uint8_t bytes[4] = {data[1], data[2], data[3], data[4]};
    memcpy(&val, &bytes, sizeof(val));
    
    switch (data[0]) {
        case 0x21:
            Mot_Curr = val;
            for (size_t i = 0; i < 1024; i++) {
                Mot_Conv[i] = (int16_t)10 * ((float)(1650 - (3300 * i / 1024)) / Mot_Curr / 3.795 - 1000 / 3.795);
            }
            break;
        default: break;
    }
}