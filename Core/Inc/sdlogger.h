// ====================== sdlogger.h ======================
// 20250923
#ifndef SDLOGGER_H
#define SDLOGGER_H

#include "main.h"
#include "fatfs.h"
#include "logger.h"
#include "rtc.h"

typedef struct {
    // 雙緩衝系統 (直接使用原有的全局變量結構)
    logger_t (*log_buffer)[2][3600];  // 指向原有的log_buf
    uint8_t *write_buffer_index;      // 指向原有的wr_log_buf_num
    uint16_t *write_log_index;        // 指向原有的wr_log_index
    
    // 時間管理
    uint32_t last_write_time;
    uint32_t last_new_file_time;
    uint8_t *last_second_ptr;         // 指向原有的last_sec
    uint16_t *subsecond_counter;      // 指向原有的log_subsec
    
    // 文件管理
    FIL *current_file;                // 指向原有的MyFile
    char (*current_filename)[80];     // 指向原有的TextFPath
    
    // 狀態管理
    uint8_t *got_date_ptr;            // 指向原有的got_date
    uint8_t *last_got_date_ptr;       // 指向原有的last_got_date
    int *max_sd_buf_ptr;              // 指向原有的max_sd_buf
    
    // SD卡狀態
    uint8_t sd_ready;
    uint8_t logging_enabled;
    
} sd_logger_t;

// 初始化函數 - 連接到現有的全局變量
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
                   int *max_sd_buf_ptr);

// 數據記錄函數 - 替代原有的記錄邏輯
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
                      TIM_HandleTypeDef *htim1);

// SD卡寫入處理函數 - 替代while(1)中的邏輯
void SD_Logger_ProcessWrite(sd_logger_t* logger);

// 創建新文件函數
void SD_Logger_CreateNewFile(sd_logger_t* logger);

// 狀態查詢函數
uint8_t SD_Logger_IsReady(sd_logger_t* logger);
uint16_t SD_Logger_GetBufferUsage(sd_logger_t* logger);

#endif