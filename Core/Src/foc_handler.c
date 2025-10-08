/**
 ******************************************************************************
 * @file    foc_handler.c
 * @brief   FOC控制處理器實現文件
 *          封裝定時器中斷中的FOC控制邏輯
 ******************************************************************************
 */

#include "foc_handler.h"
#include "current_sense.h"
#include "string.h"
#include <math.h>

/* ========== 從 main.c 引用全局變量 ========== */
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
extern const float ACAPLSB;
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
extern int dir;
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
    
    // 保護機制緩衝區
    foc->oc_buf = oc_buf;
    foc->oc_index = &oc_index;
    foc->oc_sum = &oc_sum;
    foc->soft_oc_buf = soft_oc_buf;
    foc->soft_oc_index = &soft_oc_index;
    foc->soft_oc_sum = &soft_oc_sum;
    foc->enc_buf = enc_buf;
    foc->enc_index = &enc_index;
    foc->enc_sum = &enc_sum;
    
    // RMS 緩衝區
    foc->RMS_buf = RMS_buf;
    foc->RMS_sum = RMS_sum;
    foc->indexRMS = &indexRMS;
    
    // 接口
    foc->can_interface = &can_interface;
    foc->sd_logger = &sd_logger;
    
    // 計數器和狀態
    foc->indexLED = &indexLED;
    foc->run = &run;
    
    // 定時器
    foc->htim1 = &htim1;
    foc->htim5 = &htim5;
    
    // 配置參數
    foc->freq = FREQ;
    foc->max_current = &max_current;
    foc->ACAPLSB = &ACAPLSB;
    foc->DCVPLSB = &DCVPLSB;
    foc->DCAPLSB = &DCAPLSB;
    foc->Mot_Conv = Mot_Conv;
    foc->Inv_Conv = Inv_Conv;
    foc->MCU_Conv = MCU_Conv;
    foc->max_ramp = max_ramp;
    foc->fast_stop_enable = fast_stop_enable;
    
    #ifdef TIMING
    foc->max_time = &max_time;
    foc->min_time = &min_time;
    foc->prev_time = &prev_time;
    foc->max_btw = &max_btw;
    foc->max_sdwrite = &max_sdwrite;
    foc->loop_time = &loop_time;
    foc->indexTimer = &indexTimer;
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
}

/**
 * @brief FOC控制主處理函數
 * 此函數包含了原 HAL_TIM_PeriodElapsedCallback 中的所有邏輯
 */
void FOC_Handler_Process(foc_handler_t *foc)
{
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
    
    // 12. RMS 過流保護
    #ifdef RMSOCP
    int16_t IU_100 = (int16_t)roundf(foc->current_phase[0]*100);
    int16_t IV_100 = (int16_t)roundf(foc->current_phase[1]*100);
    int16_t IW_100 = (int16_t)roundf(foc->current_phase[2]*100);
    FOC_UpdateRMS(foc, IU_100, IV_100, IW_100);
    #endif
    
    // 13. CAN 超時故障檢測
    #ifdef CAN_OT_FAULT
    if(foc->can_interface->can_timer >= foc->freq && *foc->inverter_state == STATE_RUNNING)
    {
        foc->enable_hw_oc = 0;
        HAL_GPIO_WritePin(Motor_Enable_GPIO_Port, Motor_Enable_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin, GPIO_PIN_RESET);
        *foc->inverter_state = STATE_READY;
    }
    #endif
    
    // 14. 時序統計
    #ifdef TIMING
    FOC_Handler_TimingStats(foc, tick_start);
    #endif
    
    HAL_GPIO_TogglePin(LED_TIM_GPIO_Port, LED_TIM_Pin);
}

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
    foc->zero_cross += cal_angular_vel(foc->angle_now, &angular_vel);
    float raw_RPM = (float)dir * angular_vel / pole_pairs / 2 / M_PI * 60;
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
        foc->current_phase[i] = (float)(adc1_arr[i] - foc->current_offset[i]) * (*foc->ACAPLSB);
        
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
    // 計算目標電流
    float target_Iq = (*foc->max_current) * foc->last_percent;
    
    // PID 控制
    foc->Iq_controller_output = PID_operator(target_Iq - foc->filtered_Iq, foc->pid_controller_current_Iq);
    foc->Id_controller_output = PID_operator(-foc->filtered_Id, foc->pid_controller_current_Id);
    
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
    float target_Iq = (*foc->max_current) * foc->last_percent;
    float Ia_controller_output = PID_operator(target_Iq - foc->Ia, foc->pid_controller_current_Ia);
    extern int pole_pairs;
    setSixStepPhaseVoltage(-Ia_controller_output, _electricalAngle(foc->angle_now, pole_pairs), foc->htim1->Instance);
    #endif
}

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
    foc->zero_cross = 0.0f;  // 重置零交叉計數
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

/**
 * @brief 扭矩斜坡處理
 */
static void FOC_ProcessTorqueRamp(foc_handler_t *foc)
{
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
    *foc->loop_time = __HAL_TIM_GET_COUNTER(foc->htim5) - tick_start;
    
    if(*foc->loop_time > *foc->max_time)
    {
        *foc->max_time = *foc->loop_time;
    }
    
    if(*foc->loop_time < *foc->min_time)
    {
        *foc->min_time = *foc->loop_time;
    }
    
    int btw_time = tick_start - *foc->prev_time;
    if(btw_time > *foc->max_btw)
    {
        *foc->max_btw = btw_time;
    }
    
    *foc->prev_time = tick_start;
    
    if(*foc->indexTimer == foc->freq * 10)
    {
        *foc->max_time = 0;
        *foc->min_time = INT32_MAX;
        *foc->max_btw = 0;
        *foc->indexTimer = 0;
        *foc->max_sdwrite = 0;
    }
    
    (*foc->indexTimer)++;
}
#endif