/**
 ******************************************************************************
 * @file    foc_handler.h
 * @brief   FOC控制處理器頭文件
 * 封裝定時器中斷中的FOC控制邏輯
 ******************************************************************************
 */

#ifndef FOC_HANDLER_H
#define FOC_HANDLER_H

#include "main.h"
#include "pid.h"
#include "lowpass_filter.h"
#include "inverter_state.h"
#include "can_interface.h"
#include "sdlogger.h"
#include "motor_control.h"  // 引用原有的底層motor_control函數
#include "arm_math.h"

/**
 * @brief FOC控制處理器結構體
 * 包含所有FOC控制需要的變量和指針
 */
typedef struct {
    // ===== ADC 數據 =====
    uint16_t *dma_adc1_arr;        // ADC1 DMA緩衝區
    uint16_t *dma_adc2_arr;        // ADC2 DMA緩衝區
    uint16_t *dma_adc3_arr;        // ADC3 DMA緩衝區
    uint16_t *current_offset;      // 電流偏移校準值
    
    // ===== 角度和速度 =====
    float angle_now;               // 當前角度
    float zero_cross;              // 零交叉計數
    float filtered_RPM;            // 濾波後的轉速
    
    // ===== 電流控制 =====
    float current_phase[3];        // 三相電流
    float filtered_Iq;             // 濾波後的Iq電流
    float filtered_Id;             // 濾波後的Id電流
    float Ia;                      // 總電流幅值
    float Iq_controller_output;    // Iq控制器輸出
    float Id_controller_output;    // Id控制器輸出
    
    // ===== 扭矩控制 =====
    float percent_torque_requested; // 請求的扭矩百分比
    float last_percent;            // 上一次的扭矩百分比
    float max_ramp;                // 最大斜坡變化率
    uint8_t fast_stop_enable;      // 快速停止使能
    
    // --- ↓↓↓ MTPA 新增成員 (由此處修改) ↓↓↓ ---
    /**
     * @brief 可調整的參數：將轉矩百分比 (0.0 至 1.0) 轉換為實際轉矩 (例如 Nm) 的係數
     */
    float torque_percent_to_nm_factor; 

    /**
     * @brief MTPA 計算出的目標 Id
     */
    float mtpa_Id_target;

    /**
     * @brief MTPA 計算出的目標 Iq
     */
    float mtpa_Iq_target;
    // --- ↑↑↑ MTPA 新增成員 (修改結束) ↑↑↑ ---
    
    // ===== 電壓 =====
    float voltage_limit;           // 電壓限制
    float voltage_power_supply;    // 供電電壓
    
    // ===== 狀態 =====
    INV_Statustypedef *inverter_state;  // 逆變器狀態
    INV_Errortypedef *error_state;      // 錯誤狀態
    
    // ===== PID 控制器 =====
    pidc_t *pid_controller_current_Iq;   // Iq電流PID控制器
    pidc_t *pid_controller_current_Id;   // Id電流PID控制器
    pidc_t *pid_controller_current_OCP;  // 過流保護PID控制器
    pidc_t *pid_controller_current_Ia;   // Ia電流PID控制器
    pidc_t *pid_controller_current_Iabc; // ABC三相電流PID控制器陣列
    
    // ===== 濾波器 =====
    lpf_t *filter_current_Iq;       // Iq電流低通濾波器
    lpf_t *filter_current_Id;       // Id電流低通濾波器
    lpf_t *filter_current_Iabc;     // ABC電流低通濾波器陣列
    lpf_t *filter_crrent_DC_Iabc;   // DC分量濾波器陣列
    lpf_t *filter_RPM;              // 轉速低通濾波器
    arm_fir_instance_f32 *fir_RPM_filter; // 轉速FIR濾波器
    
    // ===== 保護機制緩衝區 =====
    uint8_t *oc_buf;               // 硬件過流檢測緩衝區
    uint16_t *oc_index;            // 硬件過流緩衝區索引
    uint16_t *oc_sum;              // 硬件過流計數和
    uint8_t *soft_oc_buf;          // 軟件過流檢測緩衝區
    uint16_t *soft_oc_index;       // 軟件過流緩衝區索引
    uint16_t *soft_oc_sum;         // 軟件過流計數和
    uint8_t *enc_buf;              // 編碼器錯誤檢測緩衝區
    uint16_t *enc_index;           // 編碼器錯誤緩衝區索引
    uint16_t *enc_sum;             // 編碼器錯誤計數和
    
    // ===== RMS 計算緩衝區 =====
    int16_t (*RMS_buf)[10000];     // RMS計算緩衝區
    uint32_t *RMS_sum;             // RMS平方和
    uint16_t *indexRMS;            // RMS緩衝區索引
    
    // ===== 接口模組 =====
    can_interface_t *can_interface; // CAN通訊接口
    sd_logger_t *sd_logger;         // SD卡日誌記錄器
    
    // ===== GPIO 狀態 =====
    uint8_t enable_hw_oc;          // 硬件過流保護使能
    uint8_t enable_dc_control;     // DC控制使能
    
    // ===== 計數器 =====
    int *indexLED;                 // LED閃爍計數器
    uint8_t *run;                  // 運行標誌
    
    // ===== 定時器 =====
    TIM_HandleTypeDef *htim1;      // PWM定時器
    TIM_HandleTypeDef *htim5;      // 時間戳定時器
    
    // ===== 配置參數（常量指針） =====
    int freq;                      // 控制頻率
    const float *max_current;      // 最大電流
    const float *phase_amp_per_LSB;          // AC電流ADC轉換係數
    const float *DCVPLSB;          // DC電壓ADC轉換係數
    const float *DCAPLSB;          // DC電流ADC轉換係數
    const int16_t *Mot_Conv;       // 電機溫度轉換表
    const int16_t *Inv_Conv;       // 逆變器溫度轉換表
    const int16_t *MCU_Conv;       // MCU溫度轉換表
    
    // ===== 時序統計（僅在TIMING模式下） =====
    #ifdef TIMING
    int *max_time;                 // 最大執行時間
    int *min_time;                 // 最小執行時間
    int *prev_time;                // 上次時間戳
    int *max_btw;                  // 最大間隔時間
    int *max_sdwrite;              // 最大SD寫入時間
    uint32_t *loop_time;           // 循環執行時間
    int *indexTimer;               // 時序統計計數器
    #endif
    
} foc_handler_t;

/* ========== 公共函數聲明 ========== */

/**
 * @brief 初始化FOC控制處理器
 * @param foc FOC處理器結構體指針
 * @note 自動從main.c中的全局變量獲取所有必要的引用
 * 調用此函數後，FOC處理器即可使用
 */
void FOC_Handler_Init(foc_handler_t *foc);

/**
 * @brief FOC控制主處理函數
 * @param foc FOC處理器結構體指針
 * @note 此函數應在定時器中斷中調用（HAL_TIM_PeriodElapsedCallback）
 * 包含完整的FOC控制流程：ADC讀取、角度計算、電流控制、保護檢測等
 */
void FOC_Handler_Process(foc_handler_t *foc);

/**
 * @brief 讀取ADC數據
 * @param foc FOC處理器結構體指針
 * @param adc1_arr 本地ADC1數據陣列
 * @param adc2_arr 本地ADC2數據陣列
 * @param adc3_arr 本地ADC3數據陣列
 */
void FOC_Handler_ReadADC(foc_handler_t *foc, uint16_t adc1_arr[4], 
                         uint16_t adc2_arr[4], uint16_t adc3_arr[6]);

/**
 * @brief 電機使能/禁用控制
 * @param foc FOC處理器結構體指針
 */
void FOC_Handler_EnableDisable(foc_handler_t *foc);

/**
 * @brief 計算角度和速度
 * @param foc FOC處理器結構體指針
 * @param adc2_arr ADC2數據（編碼器數據）
 */
void FOC_Handler_CalculateAngleSpeed(foc_handler_t *foc, uint16_t adc2_arr[4]);

/**
 * @brief 計算三相電流並進行濾波
 * @param foc FOC處理器結構體指針
 * @param adc1_arr ADC1數據（電流採樣數據）
 */
void FOC_Handler_CalculateCurrent(foc_handler_t *foc, uint16_t adc1_arr[4]);

/**
 * @brief FOC電流控制（PID控制和PWM輸出）
 * @param foc FOC處理器結構體指針
 */
void FOC_Handler_CurrentControl(foc_handler_t *foc);

/**
 * @brief 檢測過流保護
 * @param foc FOC處理器結構體指針
 * @return 0: 正常, 1: 檢測到過流
 */
uint8_t FOC_Handler_CheckOvercurrent(foc_handler_t *foc);

/**
 * @brief 檢測編碼器錯誤
 * @param foc FOC處理器結構體指針
 * @param adc2_arr ADC2數據（編碼器數據）
 */
void FOC_Handler_CheckEncoderError(foc_handler_t *foc, uint16_t adc2_arr[4]);

/**
 * @brief 處理報告數據並發送CAN消息
 * @param foc FOC處理器結構體指針
 * @param adc1_arr ADC1數據
 * @param adc3_arr ADC3數據（電壓、溫度等）
 */
void FOC_Handler_ReportData(foc_handler_t *foc, uint16_t adc1_arr[4], 
                            uint16_t adc3_arr[6]);

/**
 * @brief 更新LED狀態指示
 * @param foc FOC處理器結構體指針
 */
void FOC_Handler_UpdateLED(foc_handler_t *foc);

/**
 * @brief 重置所有PID控制器
 * @param foc FOC處理器結構體指針
 */
void FOC_Handler_ResetPID(foc_handler_t *foc);

#ifdef TIMING
/**
 * @brief 時序統計（性能測試用）
 * @param foc FOC處理器結構體指針
 * @param tick_start 開始時間戳
 */
void FOC_Handler_TimingStats(foc_handler_t *foc, uint32_t tick_start);
#endif

#endif /* FOC_HANDLER_H */