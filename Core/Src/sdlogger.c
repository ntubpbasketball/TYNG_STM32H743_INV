// ====================== sdlogger.c ======================
// 20250923
#include "sdlogger.h"
#include "gpio.h"           // 添加GPIO控制
#include "inverter_state.h" // 添加錯誤類型定義
#include <math.h>           // 添加M_PI定義

// 如果M_PI未定義，手動定義
#ifndef M_PI
  #define M_PI 3.14159265358979323846
#endif

// 外部變量聲明 (來自原main.c)
extern RTC_HandleTypeDef hrtc;
extern RTC_DateTypeDef log_date;
extern RTC_TimeTypeDef log_time;
extern FATFS SDFatFS_RAM;
extern INV_Errortypedef error_state;
extern TIM_HandleTypeDef htim2;
extern uint16_t current_offset[4];  // 添加電流偏移量

// 常數定義 (從main.c複製)
extern const float phase_amp_per_LSB;

void SD_Logger_Init(sd_logger_t* logger, 
                   logger_t (*log_buf_ptr)[2][3600],
                   uint8_t *wr_log_buf_num_ptr,
                   uint16_t *wr_log_index_ptr,
                   uint8_t *last_sec_ptr,
                   uint16_t *log_subsec_ptr,
                   FIL *myfile_ptr,
                   char (*textfpath_ptr)[80],
                   uint8_t *got_date_ptr,
                   uint8_t *last_got_date_ptr,
                   int *max_sd_buf_ptr) {
    
    // 連接到現有的全局變量
    logger->log_buffer = log_buf_ptr;
    logger->write_buffer_index = wr_log_buf_num_ptr;
    logger->write_log_index = wr_log_index_ptr;
    logger->last_second_ptr = last_sec_ptr;
    logger->subsecond_counter = log_subsec_ptr;
    logger->current_file = myfile_ptr;
    logger->current_filename = textfpath_ptr;
    logger->got_date_ptr = got_date_ptr;
    logger->last_got_date_ptr = last_got_date_ptr;
    logger->max_sd_buf_ptr = max_sd_buf_ptr;
    
    // 初始化狀態
    logger->sd_ready = 1;  // 假設SD卡已經在main中初始化
    logger->logging_enabled = 1;
    logger->last_write_time = __HAL_TIM_GET_COUNTER(&htim2);
    logger->last_new_file_time = __HAL_TIM_GET_COUNTER(&htim2);
}

void SD_Logger_LogData(sd_logger_t* logger, 
                      uint16_t ADC1_arr[4], 
                      uint16_t ADC2_arr[4], 
                      uint16_t ADC3_arr[6],
                      float current_phase[3],   // 直接傳入計算好的電流值
                      float filtered_RPM,
                      float filtered_Iq,
                      float filtered_Id,
                      float current_phase_dc[3],
                      float Iabc_controller_output[3],
                      uint32_t RMS_sum[3],
                      float last_percent,
                      uint16_t report_status,
                      uint16_t report_DCV,
                      int16_t report_DCA,
                      float Iq_controller_output,
                      float Id_controller_output,
                      float angle_now,
                      float zero_electric_angle,
                      TIM_HandleTypeDef *htim1) {
    
    if (!logger->logging_enabled) return;
    
    // 計算電流值 (使用傳入的電流值)
    int16_t IU_100 = (int16_t)roundf(current_phase[0] * 100);
    int16_t IV_100 = (int16_t)roundf(current_phase[1] * 100);
    int16_t IW_100 = (int16_t)roundf(current_phase[2] * 100);
    
    // 獲取時間
    HAL_RTC_GetDate(&hrtc, &log_date, RTC_FORMAT_BIN);
    HAL_RTC_GetTime(&hrtc, &log_time, RTC_FORMAT_BIN);
    
    if (log_time.Seconds != *(logger->last_second_ptr)) {
        *(logger->subsecond_counter) = 0;
        *(logger->last_second_ptr) = log_time.Seconds;
    }
    
    // 填充日誌數據 (完全保持原有邏輯)
    logger_t* current_log = &(*logger->log_buffer)[*logger->write_buffer_index][(*logger->write_log_index) % 3600];
    
    current_log->LGHR = log_time.Hours;
    current_log->LGMIN = log_time.Minutes;
    current_log->LGSEC = log_time.Seconds;
    current_log->LGERR = error_state;
    current_log->LGSUBSEC = *(logger->subsecond_counter);
    current_log->LGDCV = report_DCV;
    current_log->LGDCA = report_DCA;
    current_log->LGIU = IU_100;
    current_log->LGIV = IV_100;
    current_log->LGIW = IW_100;
    current_log->LGVQ = (int16_t)roundf(Iq_controller_output * 10);
    current_log->LGVD = (int16_t)roundf(Id_controller_output * 10);
    current_log->LGSINE = ADC2_arr[0] - ADC2_arr[1];
    current_log->LGCOS = ADC2_arr[2] - ADC2_arr[3];
    current_log->LGANG = (uint16_t)roundf(angle_now * 100 * 180 / M_PI);
    current_log->LGTCMD = (int16_t)roundf(last_percent * 1000);
    current_log->LGSTATE = report_status;
    current_log->LGVU = htim1->Instance->CCR1;
    current_log->LGVV = htim1->Instance->CCR2;
    current_log->LGVW = htim1->Instance->CCR3;
    current_log->LGRPM = (int16_t)roundf(filtered_RPM);
    current_log->LGID = (int16_t)roundf(filtered_Id * 100);
    current_log->LGIQ = (int16_t)roundf(filtered_Iq * 10);
    current_log->LGZERO = (uint16_t)roundf(zero_electric_angle * 100);
    current_log->LGDCIU = (int16_t)roundf(current_phase_dc[0] * 100);
    current_log->LGDCIV = (int16_t)roundf(current_phase_dc[1] * 100);
    current_log->LGDCIW = (int16_t)roundf(current_phase_dc[2] * 100);
    current_log->LGVA = (int16_t)roundf(Iabc_controller_output[0] * 10);
    current_log->LGVB = (int16_t)roundf(Iabc_controller_output[1] * 10);
    current_log->LGVC = (int16_t)roundf(Iabc_controller_output[2] * 10);
    current_log->LGRMSIU = (uint16_t)roundf(RMS_sum[0] / 100);
    current_log->LGRMSIV = (uint16_t)roundf(RMS_sum[1] / 100);
    current_log->LGRMSIW = (uint16_t)roundf(RMS_sum[2] / 100);
    current_log->LGLOGBUF = *logger->write_log_index;
    
    (*(logger->subsecond_counter))++;
    (*(logger->write_log_index))++;
}

void SD_Logger_ProcessWrite(sd_logger_t* logger) {
    if (!logger->sd_ready) return;
    
    volatile int sd_now = __HAL_TIM_GET_COUNTER(&htim2);
    
    // 檢查是否需要創建新文件 (保持原有邏輯)
    if (sd_now - logger->last_new_file_time >= 3000000) {
        SD_Logger_CreateNewFile(logger);
        logger->last_new_file_time = sd_now;
    }
    
    // 檢查是否需要寫入數據 (保持原有邏輯)
    if (sd_now - logger->last_write_time >= 1000) {
        HAL_GPIO_WritePin(LED_SD_GPIO_Port, LED_SD_Pin, GPIO_PIN_SET);
        
        // 處理日期更新 (保持原有邏輯)
        if (*(logger->last_got_date_ptr) != *(logger->got_date_ptr)) {
            SD_Logger_CreateNewFile(logger);
        }
        
        // 切換緩衝區 (保持原有邏輯)
        __disable_irq();
        uint8_t buf_num_to_sd = *(logger->write_buffer_index);
        uint16_t index_to_sd = *(logger->write_log_index);
        *(logger->write_buffer_index) ^= 0x1;
        *(logger->write_log_index) = 0;
        __enable_irq();
        
        // 更新統計
        if (*(logger->max_sd_buf_ptr) < index_to_sd) {
            *(logger->max_sd_buf_ptr) = index_to_sd;
        }
        
        // 寫入文件 (保持原有邏輯)
        volatile FRESULT res;
        uint32_t byteswritten;
        res = f_write(logger->current_file, (*logger->log_buffer)[buf_num_to_sd], 
                     index_to_sd * sizeof(logger_t), (void*)&byteswritten);
        
        while (res != FR_OK) {
            if (res == FR_DISK_ERR) {
                f_open(logger->current_file, *logger->current_filename, FA_OPEN_APPEND | FA_WRITE);
            } else {
                break;
            }
            res = f_write(logger->current_file, (*logger->log_buffer)[buf_num_to_sd], 
                         index_to_sd * sizeof(logger_t), (void*)&byteswritten);
            if (res == FR_OK) {
                break;
            }
        }
        f_sync(logger->current_file);
        
        *(logger->last_got_date_ptr) = *(logger->got_date_ptr);
        logger->last_write_time = sd_now;
        
        HAL_GPIO_WritePin(LED_SD_GPIO_Port, LED_SD_Pin, GPIO_PIN_RESET);
    }
    
    // 處理計數器溢出
    if (sd_now - logger->last_write_time < 0) {
        logger->last_write_time = sd_now;
    }
    if (sd_now - logger->last_new_file_time >= 3000000) {
        logger->last_new_file_time = sd_now;
    }
}

void SD_Logger_CreateNewFile(sd_logger_t* logger) {
    f_close(logger->current_file);
    snprintf(*logger->current_filename, 80, FILENAME, 
             (int)log_date.Year + 2000, (int)log_date.Month, (int)log_date.Date,
             (int)log_time.Hours, (int)log_time.Minutes, (int)log_time.Seconds);
    
    volatile FRESULT res = f_open(logger->current_file, *logger->current_filename, 
                                 FA_CREATE_ALWAYS | FA_WRITE);
    if (res == FR_OK) {
        f_close(logger->current_file);
    }
    f_open(logger->current_file, *logger->current_filename, FA_OPEN_APPEND | FA_WRITE);
}

uint8_t SD_Logger_IsReady(sd_logger_t* logger) {
    return logger->sd_ready && logger->logging_enabled;
}

uint16_t SD_Logger_GetBufferUsage(sd_logger_t* logger) {
    return *(logger->write_log_index);
}