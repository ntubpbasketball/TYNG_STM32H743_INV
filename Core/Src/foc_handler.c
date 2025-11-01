/**
 ******************************************************************************
 * @file    foc_handler.c
 * @brief   FOC控制處理器實現文件
 * 封裝定時器中斷中的FOC控制邏輯
 ******************************************************************************
 */

#include "foc_handler.h"
#include "current_sense.h"
#include "string.h"
#include <math.h>
#include "main.h"

/* ========== 從 main.c 引用全局變量 ========== */
// ... (您所有的 extern 變量) ...
extern uint16_t DMA_ADC1_arr[4];
extern uint16_t DMA_ADC2_arr[4];
extern uint16_t DMA_ADC3_arr[6];
extern uint16_t current_offset[4];
extern INV_Statustypedef inverter_state;
extern INV_Errortypedef error_state;
extern pidc_t pid_controller_current_Iq;
extern pidc_t pid_controller_current_Id;
extern pidc_t pid_controller_current_OCP;
extern pidc_t pid_controller_current_Ia;
extern pidc_t pid_controller_current_Iabc[3];
extern lpf_t filter_current_Iq;
extern lpf_t filter_current_Id;
extern lpf_t filter_current_Iabc[3];
extern lpf_t filter_crrent_DC_Iabc[3];
extern lpf_t filter_RPM;
extern arm_fir_instance_f32 fir_RPM_filter;
extern uint8_t oc_buf[HW_OC_TIME];
extern uint16_t oc_index;
extern uint16_t oc_sum;
extern uint8_t soft_oc_buf[SOFT_OC_TIME];
extern uint16_t soft_oc_index;
extern uint16_t soft_oc_sum;
extern uint8_t enc_buf[ENC_TIME];
extern uint16_t enc_index;
extern uint16_t enc_sum;
extern int16_t RMS_buf[3][10000];
extern uint32_t RMS_sum[3];
extern uint16_t indexRMS;
extern can_interface_t can_interface;
extern sd_logger_t sd_logger;
extern int indexLED;
extern uint8_t run;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim5;
extern const float max_current;
extern const float phase_amp_per_LSB;
extern const float DCVPLSB;
extern const float DCAPLSB;
extern int16_t Mot_Conv[1024];
extern const int16_t Inv_Conv[1024];
extern int16_t MCU_Conv[1024];
extern float max_ramp;
extern uint8_t fast_stop_enable;

#ifndef M_PI
  #define M_PI 3.14159265358979323846
#endif

#ifdef TIMING
// ... (您的 TIMING 變量) ...
extern int max_time;
extern int min_time;
extern int prev_time;
extern int max_btw;
extern int max_sdwrite;
extern uint32_t loop_time;
extern int indexTimer;
#endif

/* ========== 從 motor_control.c 引用函數和變量 ========== */
extern int pole_pairs;
extern int enc_dir;
extern float zero_electric_angle;
extern float voltage_power_supply;
extern float voltage_limit;
#ifdef OPEN_LOOP_SPEED
extern float open_loop_rpm_var;
#endif
extern void Enter_ERROR_State(INV_Errortypedef error);

/* ========== 私有函數聲明 ========== */
static void FOC_ProcessTorqueRamp(foc_handler_t *foc);
static void FOC_CheckSoftwareOCP(foc_handler_t *foc, float filtered_Iabc[3]);
static void FOC_CheckHardwareOCP(foc_handler_t *foc);
static void FOC_UpdateRMS(foc_handler_t *foc, int16_t IU_100, int16_t IV_100, int16_t IW_100);

// --- MTPA 新增私有函數聲明 ---
/**
 * @brief 根據請求的轉矩百分比計算 MTPA 目標 Id 和 Iq
 * @param foc FOC 控制器句柄
 * @return 0 on success, 1 on MTPA Overcurrent
 */
static int FOC_Update_MTPA_Targets(foc_handler_t *foc);
/**
 * @brief 函數 1: 根據目標轉矩(T)計算 MTPA 電流 (Is)
 * @param mtpa_torque (T) - 目標轉矩 (Nm)
 * @return float - 計算出的 mtpa_Is
 */
static float FOC_Calculate_mtpa_Is(float mtpa_torque);
/**
 * @brief 函數 2: 根據目標轉矩(T)計算 MTPA cos(theta)
 * @param mtpa_torque (T) - 目標轉矩 (Nm)
 * @return float - 計算出的 mtpa_cos
 */
static float FOC_Calculate_mtpa_cos(float mtpa_torque);
/**
 * @brief 函數 3: 根據 mtpa_Is 和 mtpa_cos 計算 Id 和 Iq
 * @param mtpa_Is   - 總電流
 * @param mtpa_cos  - cos(theta)
 * @param mtpa_Id   - (輸出) 計算出的 Id 目標
 * @param mtpa_Iq   - (輸出) 計算出的 Iq 目標
 */
static void FOC_Calculate_mtpa_Id_Iq(float mtpa_Is, float mtpa_cos, float *mtpa_Id, float *mtpa_Iq);


/* ========== 公共函數實現 ========== */

/**
 * @brief 初始化FOC控制處理器
 */
void FOC_Handler_Init(foc_handler_t *foc)
{
    // ADC 緩衝區
    foc->dma_adc1_arr = DMA_ADC1_arr;
    foc->dma_adc2_arr = DMA_ADC2_arr;
    foc->dma_adc3_arr = DMA_ADC3_arr;
    foc->current_offset = current_offset;
    
    // 狀態
    foc->inverter_state = &inverter_state;
    foc->error_state = &error_state;
    
    // PID 控制器
    foc->pid_controller_current_Iq = &pid_controller_current_Iq;
    foc->pid_controller_current_Id = &pid_controller_current_Id;
    foc->pid_controller_current_OCP = &pid_controller_current_OCP;
    foc->pid_controller_current_Ia = &pid_controller_current_Ia;
    foc->pid_controller_current_Iabc = pid_controller_current_Iabc;
    
    // 濾波器
    foc->filter_current_Iq = &filter_current_Iq;
    foc->filter_current_Id = &filter_current_Id;
    foc->filter_current_Iabc = filter_current_Iabc;
    foc->filter_crrent_DC_Iabc = filter_crrent_DC_Iabc;
    foc->filter_RPM = &filter_RPM;
    foc->fir_RPM_filter = &fir_RPM_filter;
    
    // ... (您其他的初始化) ...
    
    // 計數器和狀態
    foc->indexLED = &indexLED;
    foc->run = &run;
    
    // 定時器
    foc->htim1 = &htim1;
    foc->htim5 = &htim5;
    
    // 配置參數
    foc->freq = FREQ;
    foc->max_current = &max_current;
    foc->phase_amp_per_LSB = &phase_amp_per_LSB;
    foc->DCVPLSB = &DCVPLSB;
    foc->DCAPLSB = &DCAPLSB;
    foc->Mot_Conv = Mot_Conv;
    foc->Inv_Conv = Inv_Conv;
    foc->MCU_Conv = MCU_Conv;
    foc->max_ramp = max_ramp;
    foc->fast_stop_enable = fast_stop_enable;
    
    #ifdef TIMING
    // ... (您的 TIMING 初始化) ...
    #endif
    
    // 初始化內部變量
    foc->angle_now = 0.0f;
    foc->zero_cross = 0.0f;
    foc->filtered_RPM = 0.0f;
    foc->percent_torque_requested = 0.0f;
    foc->last_percent = 0.0f;
    foc->voltage_limit = 0.0f;
    foc->voltage_power_supply = 0.0f;
    foc->enable_hw_oc = 0;
    foc->enable_dc_control = 0;
    
    for(int i = 0; i < 3; i++)
    {
        foc->current_phase[i] = 0.0f;
    }
    
    foc->filtered_Iq = 0.0f;
    foc->filtered_Id = 0.0f;
    foc->Ia = 0.0f;
    foc->Iq_controller_output = 0.0f;
    foc->Id_controller_output = 0.0f;
    
    // --- ↓↓↓ MTPA 新變數初始化 ↓↓↓ ---
    // !! 警告: 您必須在 main.c 或其他地方為此可調參數賦予一個有意義的實際值 !!
    // !! 這裡先暫時設置為 15.8 (您數據中的 T 最大值附近) !!
    foc->torque_percent_to_nm_factor = 15.8f; 
    foc->mtpa_Id_target = 0.0f;
    foc->mtpa_Iq_target = 0.0f;
    // --- ↑↑↑ MTPA 新變數初始化 ↑↑↑ ---
}

/**
 * @brief FOC控制主處理函數
 * 此函數包含了原 HAL_TIM_PeriodElapsedCallback 中的所有邏輯
 */
void FOC_Handler_Process(foc_handler_t *foc)
{
    // ... (函數開頭不變) ...
    
    // 運行標誌檢查
    if(!(*foc->run))
    {
        *foc->run = 1;
        return;
    }
    *foc->run = 0;
    
    HAL_GPIO_TogglePin(LED_TIM_GPIO_Port, LED_TIM_Pin);
    
    // 本地 ADC 緩衝區
    uint16_t ADC1_arr[4] = {0};
    uint16_t ADC2_arr[4] = {0};
    uint16_t ADC3_arr[6] = {0};
    
    #ifdef TIMING
    uint32_t tick_start = __HAL_TIM_GET_COUNTER(foc->htim5);
    #endif
    
    // 1. 讀取 ADC 數據
    FOC_Handler_ReadADC(foc, ADC1_arr, ADC2_arr, ADC3_arr);
    
    // 2. 電機使能/禁用控制
    FOC_Handler_EnableDisable(foc);
    
    // 3. 更新 CAN 計數器
    CAN_Interface_UpdateCounters(foc->can_interface);
    
    // 4. 角度和速度計算
    FOC_Handler_CalculateAngleSpeed(foc, ADC2_arr);
    
    // 5. 檢查編碼器錯誤
    FOC_Handler_CheckEncoderError(foc, ADC2_arr);
    
    // 6. 更新電壓
    foc->voltage_power_supply = (float)ADC3_arr[0] * (*foc->DCVPLSB);
    foc->voltage_limit = foc->voltage_power_supply;
    
    // 更新全局變量（供motor_control.c使用）
    voltage_power_supply = foc->voltage_power_supply;
    voltage_limit = foc->voltage_limit;
    
    // 7. 電流計算和處理
    FOC_Handler_CalculateCurrent(foc, ADC1_arr);
    
    // 8. FOC 控制
    FOC_Handler_CurrentControl(foc);
    
    // 9. LED 狀態更新
    FOC_Handler_UpdateLED(foc);
    
    // 10. 報告數據
    FOC_Handler_ReportData(foc, ADC1_arr, ADC3_arr);
    
    // 11. 硬件過流檢測
    if(*foc->inverter_state == STATE_RUNNING)
    {
        FOC_CheckHardwareOCP(foc);
    }
    
    // ... (函數剩餘部分不變) ...
    
    HAL_GPIO_TogglePin(LED_TIM_GPIO_Port, LED_TIM_Pin);
}

// ... ( FOC_Handler_ReadADC, FOC_Handler_EnableDisable, FOC_Handler_CalculateAngleSpeed, FOC_Handler_CalculateCurrent ) ...
// ... ( 這些函數保持不變 ) ...

/**
 * @brief ADC 數據讀取
 */
void FOC_Handler_ReadADC(foc_handler_t *foc, uint16_t adc1_arr[4], 
                         uint16_t adc2_arr[4], uint16_t adc3_arr[6])
{
    // 讀取 ADC1 數據並失效快取
    SCB_InvalidateDCache_by_Addr(foc->dma_adc1_arr, sizeof(uint16_t)*4);
    for (size_t i = 0; i < 4; i++)
    {
        adc1_arr[i] = foc->dma_adc1_arr[i];
    }
    
    // 讀取 ADC2 數據並失效快取
    SCB_InvalidateDCache_by_Addr(foc->dma_adc2_arr, sizeof(uint16_t)*4);
    for (size_t i = 0; i < 4; i++)
    {
        adc2_arr[i] = foc->dma_adc2_arr[i];
    }
    
    // 讀取 ADC3 數據並失效快取
    SCB_InvalidateDCache_by_Addr(foc->dma_adc3_arr, sizeof(uint16_t)*6);
    for (size_t i = 0; i < 6; i++)
    {
        adc3_arr[i] = foc->dma_adc3_arr[i];
    }
}

/**
 * @brief 電機使能/禁用控制
 */
void FOC_Handler_EnableDisable(foc_handler_t *foc)
{
    if(*foc->inverter_state == STATE_RUNNING)
    {
        // 處理扭矩斜坡
        FOC_ProcessTorqueRamp(foc);
        HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_SET);
    }
    else
    {
        foc->last_percent = 0.0f;
        HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_RESET);
    }
    
    if(*foc->inverter_state == STATE_READY || *foc->inverter_state == STATE_ERROR)
    {
        FOC_Handler_ResetPID(foc);
    }
}

/**
 * @brief 角度和速度計算
 */
void FOC_Handler_CalculateAngleSpeed(foc_handler_t *foc, uint16_t adc2_arr[4])
{
    // 獲取編碼器角度
    Get_Encoder_Angle(adc2_arr, &foc->angle_now);
    
    // 編碼器欠壓檢測
    for (size_t i = 0; i < 4; i++)
    {
        if(adc2_arr[i] < ENC_UV)
        {
        #ifndef OPEN_LOOP_SPEED
        Enter_ERROR_State(ERROR_ENC);
        #else
        (void)adc2_arr;  // 避免未使用警告
        #endif
        }
    }
    
    // 角度歸一化（使用motor_control.c中的函數）
    foc->angle_now = _normalizeAngle(foc->angle_now);
    
    #ifdef OPEN_LOOP_SPEED
    static float last_angle = 0.0f;
    foc->angle_now = _normalizeAngle(last_angle + open_loop_rpm_var / 60.0f / foc->freq * 2 * M_PI * pole_pairs);
    last_angle = foc->angle_now;
    #endif
    
    // 計算角速度和 RPM
    float angular_vel = 0.0f;
    float raw_RPM = (float)enc_dir * angular_vel / pole_pairs / 2 / M_PI * 60;
    foc->filtered_RPM = LowPassFilter_operator(raw_RPM, foc->filter_RPM);
    
    // FIR 濾波
    arm_fir_f32(foc->fir_RPM_filter, &raw_RPM, &foc->filtered_RPM, 1);
}

/**
 * @brief 電流計算
 */
void FOC_Handler_CalculateCurrent(foc_handler_t *foc, uint16_t adc1_arr[4])
{
    float filtered_Iabc[3] = {0.0f};
    
    // 計算三相電流
    for (int i = 0; i < 3; i++)
    {
        foc->current_phase[i] = (float)(adc1_arr[i] - foc->current_offset[i]) * (*foc->phase_amp_per_LSB);
        
        // 濾波
        filtered_Iabc[i] = LowPassFilter_operator(foc->current_phase[i], &foc->filter_current_Iabc[i]);
    }
    
    // 軟件過流檢測
    FOC_CheckSoftwareOCP(foc, filtered_Iabc);
    
    // Clarke-Park 變換（使用motor_control.c中的函數）
    float Id, Iq;
    cal_Idq(foc->current_phase, _electricalAngle(foc->angle_now, pole_pairs), &Id, &Iq);
    
    foc->filtered_Iq = LowPassFilter_operator(Iq, foc->filter_current_Iq);
    foc->filtered_Id = LowPassFilter_operator(Id, foc->filter_current_Id);
    foc->Ia = sqrtf(foc->filtered_Id * foc->filtered_Id + foc->filtered_Iq * foc->filtered_Iq);
}


/**
 * @brief FOC 電流控制
 */
void FOC_Handler_CurrentControl(foc_handler_t *foc)
{
    // 更新 PID 限制
    foc->pid_controller_current_Ia->limit = foc->voltage_limit;
    foc->pid_controller_current_Id->limit = foc->voltage_limit;
    foc->pid_controller_current_Iq->limit = foc->voltage_limit;
    foc->pid_controller_current_OCP->limit = foc->voltage_limit;
    for(int i = 0; i < 3; i++)
    {
        foc->pid_controller_current_Iabc[i].limit = foc->voltage_limit;
    }
    
    #ifndef SIXSTEP
    
    // --- ↓↓↓ MTPA 邏輯替換原有邏輯 ↓↓↓ ---
    
    // 步驟 1: 更新 MTPA 目標值 (Id, Iq)
    // 這個函數會讀取 foc->last_percent 和 foc->torque_percent_to_nm_factor
    // 並計算 foc->mtpa_Id_target 和 foc->mtpa_Iq_target
    // 它還會處理 T, Is, cos(theta) 的限制
    // 如果 Is > 70A, 它會內部調用 Enter_ERROR_State(ERROR_MTPA_OC) 並返回 1
    if (FOC_Update_MTPA_Targets(foc) != 0)
    {
        // 發生了 MTPA 過流錯誤, Enter_ERROR_State 已經被調用
        // 在 PID 運算前提前退出此函數
        return; 
    }

    // 步驟 2: 使用 MTPA 計算出的 target_Iq 和 target_Id
    float target_Iq = foc->mtpa_Iq_target;
    float target_Id = foc->mtpa_Id_target;

    // PID 控制 (Id 目標不再是 0, 而是 MTPA 計算出的 target_Id)
    foc->Iq_controller_output = PID_operator(target_Iq - foc->filtered_Iq, foc->pid_controller_current_Iq);
    foc->Id_controller_output = PID_operator(target_Id - foc->filtered_Id, foc->pid_controller_current_Id);

    // --- ↑↑↑ MTPA 邏輯結束 ↑↑↑ ---
    
    
    // ABC 軸電流控制
    float Iabc_controller_output[3] = {0.0f};
    float current_phase_dc[3];
    for (size_t i = 0; i < 3; i++)
    {
        current_phase_dc[i] = LowPassFilter_operator(foc->current_phase[i], &foc->filter_crrent_DC_Iabc[i]);
        Iabc_controller_output[i] = PID_operator(-current_phase_dc[i], &foc->pid_controller_current_Iabc[i]);
    }
    
    // DC 控制使能邏輯
    if(fabsf(foc->filtered_RPM) > 1000 && foc->enable_dc_control == 0)
    {
        foc->enable_dc_control = 1;
    }
    else if(fabsf(foc->filtered_RPM) < 750 && foc->enable_dc_control == 1)
    {
        foc->enable_dc_control = 0;
    }
    
    if(!foc->enable_dc_control)
    {
        for (size_t i = 0; i < 3; i++)
        {
            Iabc_controller_output[i] = 0.0f;
            PID_reset(&foc->pid_controller_current_Iabc[i]);
        }
    }
    
    // 過流控制器輸出
    float IqOC_controller_output = 0.0f;
    if(foc->Iq_controller_output > 0)
    {
        IqOC_controller_output = _constrain(
            PID_operator(SOFTOCP - foc->Ia, foc->pid_controller_current_OCP),
            -foc->Iq_controller_output, 0);
    }
    else
    {
        IqOC_controller_output = _constrain(
            PID_operator(-SOFTOCP - foc->Ia, foc->pid_controller_current_OCP),
            0, -foc->Iq_controller_output);
    }

    // 設置相電壓（使用motor_control.c中的函數）
    extern int pole_pairs;
    float Iq_final = foc->Iq_controller_output + IqOC_controller_output;
    setPhaseVoltage(Iq_final, foc->Id_controller_output, 
                    _electricalAngle(foc->angle_now, pole_pairs), foc->htim1->Instance,
                    -Iabc_controller_output[0], -Iabc_controller_output[1], -Iabc_controller_output[2]);
    #endif
    
    #ifdef SIXSTEP
    // ... (SIXSTEP 邏輯不變) ...
    #endif
}

// ... ( FOC_Handler_CheckEncoderError, FOC_Handler_ReportData, FOC_Handler_UpdateLED, FOC_Handler_ResetPID ) ...
// ... ( 這些函數保持不變 ) ...
/**
 * @brief 編碼器錯誤檢測
 */
void FOC_Handler_CheckEncoderError(foc_handler_t *foc, uint16_t adc2_arr[4])
{
    (void)adc2_arr; 
    int8_t enc_err = 0;
    if(foc->angle_now != foc->angle_now)
    {
        enc_err = 1;
    }
    
    *foc->enc_sum -= foc->enc_buf[*foc->enc_index];
    foc->enc_buf[*foc->enc_index] = enc_err;
    *foc->enc_sum += foc->enc_buf[*foc->enc_index];
    
    if(*foc->enc_sum > ENC_TIME / 2)
    {
        if(*foc->inverter_state == STATE_RUNNING)
        {
            #ifndef OPEN_LOOP_SPEED
            Enter_ERROR_State(ERROR_ENC);
            #endif
        }
    }
    
    (*foc->enc_index)++;
    if(*foc->enc_index >= ENC_TIME)
    {
        *foc->enc_index = 0;
    }
}

/**
 * @brief 報告數據
 */
void FOC_Handler_ReportData(foc_handler_t *foc, uint16_t adc1_arr[4], uint16_t adc3_arr[6])
{
    // 準備報告數據
    uint16_t report_DCV = (uint16_t)roundf(foc->voltage_power_supply * 100);
    int16_t report_DCA = (int16_t)roundf((float)(adc1_arr[3] - foc->current_offset[3]) * (*foc->DCAPLSB) * 100);
    
    // 發送心跳
    CAN_Interface_SendHeartbeat(foc->can_interface);
    
    // 發送狀態
    CAN_Interface_SendState(foc->can_interface, report_DCV, report_DCA);
    
    // 發送溫度
    CAN_Interface_SendTemperature(foc->can_interface, adc3_arr);
    
    // 發送參數
    CAN_Interface_SendParameters(foc->can_interface);
    
    // 準備狀態字
    uint16_t report_status = 0;
    if(*foc->inverter_state == STATE_READY)
    {
        report_status |= REPORT_STATUS_READY;
    }
    else if(*foc->inverter_state == STATE_RUNNING)
    {
        report_status |= REPORT_STATUS_ENABLED;
    }
    else if(*foc->inverter_state == STATE_ERROR)
    {
        report_status |= REPORT_STATUS_FAULT;
    }
    
    if(adc3_arr[0] * (*foc->DCVPLSB) > 55)
    {
        report_status |= REPORT_STATUS_HV;
    }
    
    // 發送狀態
    int16_t report_RPM = (int16_t)roundf(foc->filtered_RPM);
    int16_t report_torque = (int16_t)roundf(foc->filtered_Iq / (*foc->max_current) * 1000);
    CAN_Interface_SendStatus(foc->can_interface, report_status, report_torque, report_RPM);
    
    // SD 卡日誌記錄
    float current_phase_dc[3];
    float Iabc_controller_output[3] = {0.0f};
    for(int i = 0; i < 3; i++)
    {
        current_phase_dc[i] = LowPassFilter_operator(foc->current_phase[i], &foc->filter_crrent_DC_Iabc[i]);
        if(foc->enable_dc_control)
        {
            Iabc_controller_output[i] = PID_operator(-current_phase_dc[i], &foc->pid_controller_current_Iabc[i]);
        }
    }
    
    extern float zero_electric_angle;
    SD_Logger_LogData(foc->sd_logger, adc1_arr, foc->dma_adc2_arr, adc3_arr,
                      foc->current_phase, foc->filtered_RPM, foc->filtered_Iq, foc->filtered_Id,
                      current_phase_dc, Iabc_controller_output, foc->RMS_sum, foc->last_percent,
                      report_status, report_DCV, report_DCA,
                      foc->Iq_controller_output, foc->Id_controller_output,
                      foc->angle_now, zero_electric_angle, foc->htim1);
}

/**
 * @brief LED 狀態更新
 */
void FOC_Handler_UpdateLED(foc_handler_t *foc)
{
    if(*foc->indexLED == foc->freq / 2)
    {
        if(*foc->inverter_state == STATE_READY)
        {
            HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
        }
        else if(*foc->inverter_state == STATE_ERROR)
        {
            HAL_GPIO_TogglePin(LED_ERR_GPIO_Port, LED_ERR_Pin);
        }
        
        *foc->indexLED = 0;
    }
    (*foc->indexLED)++;
}

/**
 * @brief PID 控制器重置
 */
void FOC_Handler_ResetPID(foc_handler_t *foc)
{
    PID_reset(foc->pid_controller_current_Id);
    PID_reset(foc->pid_controller_current_Iq);
    PID_reset(foc->pid_controller_current_OCP);
    PID_reset(foc->pid_controller_current_Ia);
    for (size_t i = 0; i < 3; i++)
    {
        PID_reset(&foc->pid_controller_current_Iabc[i]);
    }
}


/* ========== 私有函數實現 ========== */

// --- ↓↓↓ 新增的 MTPA 函數 (共 4 個) ↓↓↓ ---

/**
 * @brief 函數 1: 根據目標轉矩(T)計算 MTPA 電流 (Is)
 * 使用 "Is 是 T 的函數" 的四次多項式
 * 包含限制條件: 0 < T <= 15, Is > 0
 *
 * @param mtpa_torque (T) - 目標轉矩 (Nm)
 * @return float - 計算出的 mtpa_Is
 */
static float FOC_Calculate_mtpa_Is(float mtpa_torque)
{
    // 限制 T: 0 < T <= 15
    // (使用 fmaxf(0.01f, ...) 來滿足 T > 0, 避免 T=0 時的計算)
    float T = fmaxf(0.0f, fminf(mtpa_torque, 15.0f));

    // 擬合方程式: Is = (1.307597e-04 * T^4) - (3.155068e-03 * T^3) + (4.220040e-02 * T^2) + 3.779143 * T + 0.083620
    
    float T2 = T * T;
    float T3 = T2 * T;
    float T4 = T3 * T;

    float mtpa_Is = (1.307597e-04f * T4)
                  + (-3.155068e-03f * T3)
                  + (4.220040e-02f * T2)
                  + (3.779143f * T)
                  + (0.083620f);
                          
    // 限制 Is: Is > 0
    if (mtpa_Is < 0.0f) 
    {
        mtpa_Is = 0.0f;
    }
                          
    return mtpa_Is;
}

/**
 * @brief 函數 2: 根據目標轉矩(T)計算 MTPA cos(theta)
 * 使用 "cos 是 T 的函數" 的四次多項式
 * 包含限制條件: 0 < T <= 15, abs(cos) <= 1
 *
 * @param mtpa_torque (T) - 目標轉矩 (Nm)
 * @return float - 計算出的 mtpa_cos
 */
static float FOC_Calculate_mtpa_cos(float mtpa_torque)
{
    // 限制 T: 0 < T <= 15
    float T = fmaxf(0.0f, fminf(mtpa_torque, 15.0f));

    // 擬合方程式: cos_theta = (-1.012412e-06 * T^4) + (7.442043e-05 * T^3) - (1.469513e-03 * T^2) - (3.805360e-03 * T) - (9.246038e-03)
    
    float T2 = T * T;
    float T3 = T2 * T;
    float T4 = T3 * T;

    float mtpa_cos = (-1.012412e-06f * T4)
                   + (7.442043e-05f * T3)
                   + (-1.469513e-03f * T2)
                   + (-3.805360e-03f * T)
                   + (-9.246038e-03f);
                           
    // 限制 cos: abs(cos) <= 1, 即 -1.0 <= cos <= 1.0
    mtpa_cos = fmaxf(-1.0f, fminf(mtpa_cos, 1.0f));
                           
    return mtpa_cos;
}

/**
 * @brief 函數 3: 根據 mtpa_Is 和 mtpa_cos 計算 Id 和 Iq
 *
 * @param mtpa_Is   - 來自 FOC_Calculate_mtpa_Is 的總電流
 * @param mtpa_cos  - 來自 FOC_Calculate_mtpa_cos 的 cos(theta)
 * @param mtpa_Id   - (輸出) 計算出的 Id 目標
 * @param mtpa_Iq   - (輸出) 計算出的 Iq 目標
 */
static void FOC_Calculate_mtpa_Id_Iq(float mtpa_Is, float mtpa_cos, float *mtpa_Id, float *mtpa_Iq)
{
    // 1. 計算 mtpa_Iq = (mtpa_Is) * (mtpa_cos)
    *mtpa_Iq = mtpa_Is * mtpa_cos;

    // 2. 計算 mtpa_Id = (mtpa_Is) * (sqrt(1 - (mtpa_cos)^2))
    
    float cos_squared = mtpa_cos * mtpa_cos;
    float sin_squared = 1.0f - cos_squared;
    
    // 保護措施：防止浮點數誤差導致 sqrtf 參數為負
    if (sin_squared < 0.0f)
    {
        sin_squared = 0.0f;
    }
    
    // sin(theta) = sqrt(sin(theta)^2)
    float mtpa_sin = sqrtf(sin_squared);
    
    // 根據您的公式計算 mtpa_Id
    *mtpa_Id = mtpa_Is * mtpa_sin;
    
    // 注意: 傳統 FOC 中 Id 通常為負。如果您的坐標系定義 Id 為負, 
    // 您可能需要 *mtpa_Id = -mtpa_Is * mtpa_sin;
    // 但此處完全遵照您提供的公式。
}

/**
 * @brief 根據請求的轉矩百分比計算 MTPA 目標 Id 和 Iq
 * 整合所有 MTPA 計算並處理限制
 *
 * @param foc FOC 控制器句柄
 * @return int - 0 表示成功, 1 表示 MTPA 過流 (Is > 70A)
 */
static int FOC_Update_MTPA_Targets(foc_handler_t *foc)
{
    // 步驟 1: 將目標轉矩百分比轉換成目標轉矩 (Nm)
    // (使用 ramp 後的 'last_percent' 作為輸入)
    float mtpa_torque = foc->last_percent * foc->torque_percent_to_nm_factor;

    // 步驟 2: 經由多項式計算 mtpa_Is (此函數已包含 T>0 和 Is>0 限制)
    float mtpa_Is = FOC_Calculate_mtpa_Is(mtpa_torque);

    // 步驟 3: 檢查 Is > 70A 的 "mtpa_oc" 限制
    if (mtpa_Is > 70.0f)
    {
        // 觸發 MTPA 過流錯誤
        Enter_ERROR_State(ERROR_MTPA_OC); // 假設 ERROR_MTPA_OC 已在 .h 中定義
        
        // 將目標設置為 0 以安全停機
        foc->mtpa_Id_target = 0.0f;
        foc->mtpa_Iq_target = 0.0f;
        return 1; // 返回錯誤
    }

    // 步驟 4: 經由多項式計算 mtpa_cos (此函數已包含 T 和 cos 限制)
    float mtpa_cos = FOC_Calculate_mtpa_cos(mtpa_torque);
    
    // 步驟 5: 計算最終的 Id 和 Iq 目標值，並存入 foc 結構體
    FOC_Calculate_mtpa_Id_Iq(mtpa_Is, mtpa_cos, 
                             &foc->mtpa_Id_target, 
                             &foc->mtpa_Iq_target);
                             
    return 0; // 成功
}

// --- ↑↑↑ 新增的 MTPA 函數 (共 4 個) ↑↑↑ ---


/**
 * @brief 扭矩斜坡處理
 */
static void FOC_ProcessTorqueRamp(foc_handler_t *foc)
{
    // ... (此函數保持不變) ...
    float delta = foc->percent_torque_requested - foc->last_percent;
    delta = _constrain(delta, -foc->max_ramp, foc->max_ramp);
    
    if(foc->last_percent != 0.0f && foc->percent_torque_requested == 0.0f)
    {
        if(foc->fast_stop_enable)
        {
            PID_integral_reset(foc->pid_controller_current_Iq);
            PID_integral_reset(foc->pid_controller_current_Id);
            for (size_t i = 0; i < 3; i++)
            {
                PID_integral_reset(&foc->pid_controller_current_Iabc[i]);
            }
        }
        foc->last_percent = 0.0f;
    }
    else
    {
        foc->last_percent = foc->last_percent + delta;
        foc->last_percent = foc->percent_torque_requested;
    }
}

/**
 * @brief 軟件過流檢測
 */
static void FOC_CheckSoftwareOCP(foc_handler_t *foc, float filtered_Iabc[3])
{
    // ... (此函數保持不變) ...
    uint8_t soft_oc_detected = 0;
    *foc->soft_oc_sum -= foc->soft_oc_buf[*foc->soft_oc_index];
    
    for (int i = 0; i < 3; i++)
    {
        if(filtered_Iabc[i] > ACAOCP || filtered_Iabc[i] < -ACAOCP)
        {
            soft_oc_detected = 1;
        }
    }
    
    foc->soft_oc_buf[*foc->soft_oc_index] = soft_oc_detected;
    *foc->soft_oc_sum += foc->soft_oc_buf[*foc->soft_oc_index];
    
    if(*foc->soft_oc_sum > SOFT_OC_TIME / 2)
    {
        if(*foc->inverter_state == STATE_RUNNING)
        {
            Enter_ERROR_State(ERROR_INSTANT_OC);
        }
    }
    
    (*foc->soft_oc_index)++;
    if(*foc->soft_oc_index == SOFT_OC_TIME)
    {
        *foc->soft_oc_index = 0;
    }
}

/**
 * @brief 硬件過流檢測
 */
static void FOC_CheckHardwareOCP(foc_handler_t *foc)
{
    // ... (此函數保持不變) ...
    *foc->oc_sum -= foc->oc_buf[*foc->oc_index];
    
    if(HAL_GPIO_ReadPin(OC_Fault_GPIO_Port, OC_Fault_Pin) == GPIO_PIN_RESET)
    {
        foc->oc_buf[*foc->oc_index] = 1;
    }
    else
    {
        foc->oc_buf[*foc->oc_index] = 0;
    }
    
    *foc->oc_sum += foc->oc_buf[*foc->oc_index];
    
    if(*foc->oc_sum > HW_OC_TIME / 2)
    {
        Enter_ERROR_State(ERROR_HW_OC);
    }
    
    (*foc->oc_index)++;
    if(*foc->oc_index == HW_OC_TIME)
    {
        *foc->oc_index = 0;
    }
}

/**
 * @brief RMS 更新
 */
#ifdef RMSOCP
static void FOC_UpdateRMS(foc_handler_t *foc, int16_t IU_100, int16_t IV_100, int16_t IW_100)
{
    // ... (此函數保持不變) ...
    // 減去舊值
    for (size_t i = 0; i < 3; i++)
    {
        foc->RMS_sum[i] -= (foc->RMS_buf[i][*foc->indexRMS] * foc->RMS_buf[i][*foc->indexRMS]);
    }
    
    // 更新新值
    foc->RMS_buf[0][*foc->indexRMS] = IU_100;
    foc->RMS_buf[1][*foc->indexRMS] = IV_100;
    foc->RMS_buf[2][*foc->indexRMS] = IW_100;
    
    // 加上新值
    for (size_t i = 0; i < 3; i++)
    {
        foc->RMS_sum[i] += (foc->RMS_buf[i][*foc->indexRMS] * foc->RMS_buf[i][*foc->indexRMS]);
    }
    
    (*foc->indexRMS)++;
    if(*foc->indexRMS == 10000)
    {
        *foc->indexRMS = 0;
    }
    
    // 檢查 RMS 過流
    for (size_t i = 0; i < 3; i++)
    {
        if(foc->RMS_sum[i] / 10000 > MOVRMSOCP)
        {
            Enter_ERROR_State(ERROR_RMS_OC);
        }
    }
}
#endif

/**
 * @brief 時序統計
 */
#ifdef TIMING
void FOC_Handler_TimingStats(foc_handler_t *foc, uint32_t tick_start)
{
    // ... (此函數保持不變) ...
}
#endif