/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "gpio.h"
#include "i2c.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "lcd.h"
#include "i2c_mpu6050.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  APP_MPU_NOT_READY = 0U,
  APP_MPU_READY
} app_mpu_state_t;

typedef enum {
  OPENMV_COLOR_WAIT = 0U,
  OPENMV_COLOR_NONE,
  OPENMV_COLOR_RED,
  OPENMV_COLOR_GREEN,
  OPENMV_COLOR_BAD
} openmv_color_t;

typedef enum {
  OPENMV_RISK_NONE = 0U,
  OPENMV_RISK_LOW,
  OPENMV_RISK_MED,
  OPENMV_RISK_HIGH,
  OPENMV_RISK_BAD
} openmv_risk_t;

typedef enum {
  SIM800_STATE_UNKNOWN = 0U,
  SIM800_STATE_NO_AT,
  SIM800_STATE_NO_SIM,
  SIM800_STATE_READY,
  SIM800_STATE_ERROR
} sim800_state_t;

typedef enum {
  SOS_STATE_IDLE = 0U,
  SOS_STATE_SKIP_NO_SIM,
  SOS_STATE_TEST_OK,
  SOS_STATE_SENT,
  SOS_STATE_FAIL
} sos_state_t;

typedef enum {
  GPS_STATE_WAIT = 0U,
  GPS_STATE_RX,
  GPS_STATE_NOFIX,
  GPS_STATE_FIX,
  GPS_STATE_BAD
} gps_state_t;

typedef struct {
  openmv_color_t color;
  int32_t area;
  int32_t cx;
  int32_t cy;
  uint32_t last_rx_tick;
} openmv_result_t;

typedef struct {
  char label[16];
  openmv_risk_t risk;
  int32_t distance_cm;
  int32_t area;
  int32_t cx;
  int32_t cy;
  int32_t w;
  int32_t h;
  uint32_t last_rx_tick;
} openmv_obstacle_t;

typedef struct {
  char status[40];
  char angle[40];
  char accel[40];
  char gyro[40];
  char info[40];
  char spare[40];
} app_lcd_cache_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_LOOP_DELAY_MS       20U
#define APP_LCD_REFRESH_MS      250U
#define APP_MPU_RETRY_MS        1000U
#define APP_MAX_READ_ERRORS     5U
#define APP_LCD_ROW_CHARS       39U
#define OPENMV_RX_LINE_SIZE     96U
#define OPENMV_UART_TIMEOUT_MS  1500U
#define OPENMV_OBSTACLE_TIMEOUT_MS 1800U
#define CI1302_COLOR_VOICE_ENABLE 0U
#define CI1302_SPEAK_COOLDOWN_MS 10000U
#define CI1302_COLOR_MIN_AREA   1L
#define CI1302_ID_DISABLED      0x00U
#define CI1302_ID_RED           0x90U
#define CI1302_ID_GREEN         0x91U
#define CI1302_ID_TREE          0x92U
#define CI1302_ID_TRAFFIC_LIGHT 0x93U
#define CI1302_ID_PERSON        0x94U
#define CI1302_ID_VEHICLE       0x95U
#define CI1302_ID_STEP          0x96U
#define CI1302_ID_OBSTACLE      0x97U
#define CI1302_ID_AVOID         0x98U
#define CI1302_ID_FALL          0x99U
#define CI1302_ID_SOS_SENDING   0x9AU
#define CI1302_ID_GPS_OK        0x9BU
#define CI1302_ID_SYSTEM_READY  0x9CU
#define SIM800_RESPONSE_SIZE    160U
#define SIM800_INIT_RETRY_MS    5000U
#define SIM800_CMD_TIMEOUT_MS   1200U
#define SIM800_SOS_COOLDOWN_MS  10000U
#define SIM800_ENABLE_AT_PROBE  0U
#define SIM800_ENABLE_REAL_SMS  0U
#define SIM800_SOS_PHONE        "13800138000"
#define APP_KEY_DEBOUNCE_MS     800U
#define GPS_RX_LINE_SIZE        96U
#define GPS_UART_TIMEOUT_MS     3000U
#define GPS_URL_SIZE            96U
#define SIM800_ALERT_LINE_SIZE  192U
#define UART4_DEBUG_CONSOLE_ENABLE 1U
#define UART4_DEBUG_RX_LINE_SIZE 128U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* LCD line buffer for ST7789 partial refresh. */
static uint16_t line_buffer[320*2];

lcd_io lcd_io_desc = {
    .spi = &hspi6,
    .rst = {LCD_RST_GPIO_Port, LCD_RST_Pin, 0},
    .bl  = {LCD_PWR_GPIO_Port, LCD_PWR_Pin, 0},
    .cs  = { /* CS */ },
    .dc  = {LCD_DC_GPIO_Port,  LCD_DC_Pin,  0},
    .te  = { /* TE */ }
};

lcd lcd_desc = {
    .io = &lcd_io_desc,
    .line_buffer = line_buffer,
};

/* MPU6050 runtime state. */
mpu_t mpu;
uint8_t fall_flag = 0;
static app_mpu_state_t mpu_state = APP_MPU_NOT_READY;
static uint32_t last_lcd_refresh_tick = 0U;
static uint32_t last_mpu_retry_tick = 0U;
static uint8_t mpu_read_error_count = 0U;
static app_lcd_cache_t lcd_cache;
static openmv_result_t openmv_result = {OPENMV_COLOR_WAIT, 0, 0, 0, 0U};
static openmv_obstacle_t openmv_obstacle = {"NONE", OPENMV_RISK_NONE, 0, 0, 0, 0, 0, 0, 0U};
static uint8_t openmv_rx_byte = 0U;
static char openmv_rx_build[OPENMV_RX_LINE_SIZE];
static char openmv_rx_ready[OPENMV_RX_LINE_SIZE];
static uint8_t openmv_rx_build_len = 0U;
static volatile uint8_t openmv_line_ready = 0U;
static volatile uint32_t openmv_rx_count = 0U;
static volatile uint32_t openmv_frame_count = 0U;
static volatile uint32_t openmv_overflow_count = 0U;
static openmv_color_t ci1302_last_spoken_color = OPENMV_COLOR_WAIT;
static uint32_t ci1302_last_speak_tick = 0U;
static uint8_t ci1302_last_speak_id = 0U;
static uint32_t ci1302_tx_count = 0U;
static HAL_StatusTypeDef ci1302_last_tx_status = HAL_OK;
static char sim800_response[SIM800_RESPONSE_SIZE];
static sim800_state_t sim800_state = SIM800_STATE_UNKNOWN;
static sos_state_t sos_state = SOS_STATE_IDLE;
static uint32_t sim800_current_baud = 9600U;
static uint32_t sim800_last_check_tick = 0U;
static uint32_t sim800_at_ok_count = 0U;
static uint32_t sos_last_trigger_tick = 0U;
static uint8_t sos_fall_latched = 0U;
static uint32_t key_last_trigger_tick = 0U;
static uint8_t gps_rx_byte = 0U;
static char gps_rx_build[GPS_RX_LINE_SIZE];
static char gps_rx_ready[GPS_RX_LINE_SIZE];
static uint8_t gps_rx_build_len = 0U;
static volatile uint8_t gps_line_ready = 0U;
static volatile uint32_t gps_rx_count = 0U;
static volatile uint32_t gps_frame_count = 0U;
static volatile uint32_t gps_overflow_count = 0U;
static gps_state_t gps_state = GPS_STATE_WAIT;
static uint8_t gps_fix_valid = 0U;
static uint8_t gps_satellites = 0U;
static char gps_lat[14] = "--";
static char gps_lon[14] = "--";
static char gps_lat_dir[2] = "";
static char gps_lon_dir[2] = "";
static uint32_t gps_last_rx_tick = 0U;
static char uart4_debug_rx_build[UART4_DEBUG_RX_LINE_SIZE];
static uint8_t uart4_debug_rx_build_len = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_ShowLayout(void);
static void App_ShowMpuError(uint8_t id);
static void App_ShowMpuData(const mpu_t *sensor, uint8_t is_fall);
static void App_ResetDisplayCache(void);
static void App_UpdateRow(uint16_t y, char *cache, size_t cache_size,
                          uint16_t color, const char *text);
static void App_OpenMVStartReceive(void);
static void App_OpenMVHandleByte(uint8_t ch);
static void App_OpenMVSendCommand(const char *cmd);
static void App_OpenMVPoll(void);
static void App_OpenMVParseLine(const char *line);
static void App_OpenMVParseObstacleLine(const char *line);
static openmv_risk_t App_OpenMVRiskFromText(const char *risk);
static const char *App_OpenMVRiskText(openmv_risk_t risk);
static void App_ShowOpenMVData(void);
static void App_CI1302SpeakId(uint8_t id);
static void App_CI1302ProcessOpenMV(void);
static void App_CI1302ProcessObstacle(void);
static uint8_t App_CI1302ObstacleId(const char *label);
static void App_SIM800Init(void);
static void App_SIM800Poll(void);
static uint8_t App_SIM800Command(const char *cmd, const char *expect,
                                 uint32_t timeout_ms);
static void App_SIM800SetBaud(uint32_t baud);
static uint8_t App_SIM800FindBaud(void);
static void App_SIM800Probe(void);
static uint8_t App_SIM800SendSms(const char *phone, const char *msg);
static const char *App_SIM800StateText(void);
static const char *App_SOSStateText(void);
static void App_SOSProcess(uint8_t is_fall);
static void App_SOSTrigger(uint8_t from_fall);
static void App_GPSStartReceive(void);
static void App_GPSHandleByte(uint8_t ch);
static void App_GPSPoll(void);
static void App_GPSParseLine(const char *line);
static uint8_t App_GPSHasFix(void);
static uint8_t App_GPSIsNmeaType(const char *line, const char *type);
static float App_GPSNmeaToDecimal(const char *coord, char hemisphere);
static const char *App_GPSStateText(void);
static void App_UART4SendString(const char *text);
static void App_GPSBuildAlertMessage(char *dst, size_t dst_size,
                                     uint8_t from_fall);
static void App_UART4SendGpsStatus(const char *source);
static void App_UART4DebugPoll(void);
static void App_UART4DebugHandleByte(uint8_t ch);
static void App_UART4DebugProcessLine(const char *line);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_ResetDisplayCache(void)
{
  (void)memset(&lcd_cache, 0, sizeof(lcd_cache));
}

static void App_UpdateRow(uint16_t y, char *cache, size_t cache_size,
                          uint16_t color, const char *text)
{
  char row[APP_LCD_ROW_CHARS + 1U];
  uint32_t i = 0U;

  if ((cache == NULL) || (text == NULL) || (cache_size == 0U)) {
    return;
  }

  while ((i < APP_LCD_ROW_CHARS) && (text[i] != '\0')) {
    row[i] = text[i];
    i++;
  }
  while (i < APP_LCD_ROW_CHARS) {
    row[i] = ' ';
    i++;
  }
  row[APP_LCD_ROW_CHARS] = '\0';

  if (strcmp(cache, row) != 0) {
    (void)strncpy(cache, row, cache_size - 1U);
    cache[cache_size - 1U] = '\0';
    lcd_set_font(&lcd_desc, FONT_DEFAULT, color, BLACK);
    lcd_print(&lcd_desc, 0, y, "%s", row);
  }
}

static void App_ShowLayout(void)
{
  lcd_clear(&lcd_desc, BLACK);
  App_ResetDisplayCache();
  lcd_set_font(&lcd_desc, FONT_DEFAULT, WHITE, BLACK);
  lcd_print(&lcd_desc, 0, 0, "SMART CANE OPENMV+MPU");
  lcd_draw_line(&lcd_desc, 0, 18, 319, 18, DARKBLUE);
  App_UpdateRow(24, lcd_cache.status, sizeof(lcd_cache.status), YELLOW,
                "Fall: --   State: STARTING");
  App_UpdateRow(48, lcd_cache.angle, sizeof(lcd_cache.angle), LIGHTBLUE,
                "OpenMV: WAIT UART");
  App_UpdateRow(72, lcd_cache.accel, sizeof(lcd_cache.accel), LIGHTBLUE,
                "Roll:   --.-  Pitch:   --.-");
  App_UpdateRow(96, lcd_cache.gyro, sizeof(lcd_cache.gyro), LIGHTBLUE,
                "Acc : X ----- Y ----- Z -----");
  App_UpdateRow(120, lcd_cache.info, sizeof(lcd_cache.info), WHITE,
                "Gyro: X ----- Y ----- Z -----");
  App_UpdateRow(144, lcd_cache.spare, sizeof(lcd_cache.spare), WHITE,
                "SIM:CHECK SOS:IDLE AT:0");
}

static void App_ShowMpuError(uint8_t id)
{
  char row[40];

  App_UpdateRow(24, lcd_cache.status, sizeof(lcd_cache.status), RED,
                "Fall: --   State: MPU ERROR");
  App_ShowOpenMVData();
  (void)snprintf(row, sizeof(row), "WHO : 0x%02X   Check sensor type", id);
  App_UpdateRow(72, lcd_cache.accel, sizeof(lcd_cache.accel), RED, row);
  App_UpdateRow(96, lcd_cache.gyro, sizeof(lcd_cache.gyro), WHITE,
                "Acc : no data");
  App_UpdateRow(120, lcd_cache.info, sizeof(lcd_cache.info), WHITE,
                "Gyro: no data");
  App_UpdateRow(144, lcd_cache.spare, sizeof(lcd_cache.spare), WHITE,
                "SIM:CHECK SOS:IDLE AT:0");
}

static void App_ShowMpuData(const mpu_t *sensor, uint8_t is_fall)
{
  char row[40];

  if (is_fall) {
    App_UpdateRow(24, lcd_cache.status, sizeof(lcd_cache.status), RED,
                  "Fall: YES  State: FALL DOWN");
  } else {
    App_UpdateRow(24, lcd_cache.status, sizeof(lcd_cache.status), GREEN,
                  "Fall: NO   State: NORMAL");
  }

  App_ShowOpenMVData();

  (void)snprintf(row, sizeof(row), "Roll:%7.1f  Pitch:%7.1f",
                 sensor->roll, sensor->pitch);
  App_UpdateRow(72, lcd_cache.accel, sizeof(lcd_cache.accel), LIGHTBLUE, row);

  (void)snprintf(row, sizeof(row), "Acc :X%6d Y%6d Z%6d",
                 (int)sensor->ax, (int)sensor->ay, (int)sensor->az);
  App_UpdateRow(96, lcd_cache.gyro, sizeof(lcd_cache.gyro), LIGHTBLUE, row);

  (void)snprintf(row, sizeof(row), "Gyro:X%6d Y%6d Z%6d",
                 (int)sensor->gx, (int)sensor->gy, (int)sensor->gz);
  App_UpdateRow(120, lcd_cache.info, sizeof(lcd_cache.info), WHITE, row);

  (void)snprintf(row, sizeof(row), "GPS:%s S:%u RX:%lu",
                 App_GPSStateText(), (unsigned int)gps_satellites,
                 (unsigned long)gps_frame_count);
  App_UpdateRow(144, lcd_cache.spare, sizeof(lcd_cache.spare), WHITE, row);
}

static void App_OpenMVParseLine(const char *line)
{
  char color[8];
  long area = 0;
  long cx = 0;
  long cy = 0;

  if (line == NULL) {
    return;
  }

  if (strncmp(line, "OBJ,", 4U) == 0) {
    App_OpenMVParseObstacleLine(line);
    return;
  }

  if (sscanf(line, "%7[^,],%ld,%ld,%ld", color, &area, &cx, &cy) != 4) {
    openmv_result.color = OPENMV_COLOR_BAD;
    openmv_result.area = 0;
    openmv_result.cx = 0;
    openmv_result.cy = 0;
    openmv_result.last_rx_tick = HAL_GetTick();
    return;
  }

  if (strcmp(color, "RED") == 0) {
    openmv_result.color = OPENMV_COLOR_RED;
  } else if (strcmp(color, "GREEN") == 0) {
    openmv_result.color = OPENMV_COLOR_GREEN;
  } else if (strcmp(color, "NONE") == 0) {
    openmv_result.color = OPENMV_COLOR_NONE;
  } else {
    openmv_result.color = OPENMV_COLOR_BAD;
  }

  openmv_result.area = (int32_t)area;
  openmv_result.cx = (int32_t)cx;
  openmv_result.cy = (int32_t)cy;
  openmv_result.last_rx_tick = HAL_GetTick();
}

static openmv_risk_t App_OpenMVRiskFromText(const char *risk)
{
  if (risk == NULL) {
    return OPENMV_RISK_BAD;
  }
  if (strcmp(risk, "HIGH") == 0) {
    return OPENMV_RISK_HIGH;
  }
  if (strcmp(risk, "MED") == 0) {
    return OPENMV_RISK_MED;
  }
  if (strcmp(risk, "LOW") == 0) {
    return OPENMV_RISK_LOW;
  }
  if (strcmp(risk, "NONE") == 0) {
    return OPENMV_RISK_NONE;
  }
  return OPENMV_RISK_BAD;
}

static const char *App_OpenMVRiskText(openmv_risk_t risk)
{
  switch (risk) {
    case OPENMV_RISK_HIGH:
      return "HIGH";
    case OPENMV_RISK_MED:
      return "MED";
    case OPENMV_RISK_LOW:
      return "LOW";
    case OPENMV_RISK_BAD:
      return "BAD";
    default:
      return "NONE";
  }
}

static void App_OpenMVParseObstacleLine(const char *line)
{
  char label[16];
  char risk_text[8];
  long distance = 0;
  long area = 0;
  long cx = 0;
  long cy = 0;
  long w = 0;
  long h = 0;

  if (sscanf(line, "OBJ,%15[^,],%7[^,],%ld,%ld,%ld,%ld,%ld,%ld",
             label, risk_text, &distance, &area, &cx, &cy, &w, &h) != 8) {
    openmv_obstacle.risk = OPENMV_RISK_BAD;
    openmv_obstacle.last_rx_tick = HAL_GetTick();
    return;
  }

  (void)strncpy(openmv_obstacle.label, label, sizeof(openmv_obstacle.label) - 1U);
  openmv_obstacle.label[sizeof(openmv_obstacle.label) - 1U] = '\0';
  openmv_obstacle.risk = App_OpenMVRiskFromText(risk_text);
  openmv_obstacle.distance_cm = (int32_t)distance;
  openmv_obstacle.area = (int32_t)area;
  openmv_obstacle.cx = (int32_t)cx;
  openmv_obstacle.cy = (int32_t)cy;
  openmv_obstacle.w = (int32_t)w;
  openmv_obstacle.h = (int32_t)h;
  openmv_obstacle.last_rx_tick = HAL_GetTick();
}

static void App_OpenMVStartReceive(void)
{
  openmv_rx_build_len = 0U;
  openmv_line_ready = 0U;
  openmv_rx_count = 0U;
  openmv_frame_count = 0U;
  openmv_overflow_count = 0U;
  (void)HAL_UART_Receive_IT(&huart1, &openmv_rx_byte, 1U);
}

static void App_OpenMVSendCommand(const char *cmd)
{
  if (cmd == NULL) {
    return;
  }

  (void)HAL_UART_Transmit(&huart1, (uint8_t *)cmd,
                          (uint16_t)strlen(cmd), 100U);
}

static void App_OpenMVHandleByte(uint8_t ch)
{
  openmv_rx_count++;

  if (ch == '\r') {
    return;
  }

  if (ch == '\n') {
    if ((openmv_rx_build_len > 0U) && (openmv_line_ready == 0U)) {
      uint8_t i;
      for (i = 0U; i < openmv_rx_build_len; i++) {
        openmv_rx_ready[i] = openmv_rx_build[i];
      }
      openmv_rx_ready[openmv_rx_build_len] = '\0';
      openmv_line_ready = 1U;
      openmv_frame_count++;
    }
    openmv_rx_build_len = 0U;
    return;
  }

  if (openmv_rx_build_len < (OPENMV_RX_LINE_SIZE - 1U)) {
    openmv_rx_build[openmv_rx_build_len++] = (char)ch;
  } else {
    openmv_rx_build_len = 0U;
    openmv_overflow_count++;
  }
}

static void App_GPSStartReceive(void)
{
  gps_rx_build_len = 0U;
  gps_line_ready = 0U;
  gps_rx_count = 0U;
  gps_frame_count = 0U;
  gps_overflow_count = 0U;
  gps_state = GPS_STATE_WAIT;
  (void)HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
}

static void App_GPSHandleByte(uint8_t ch)
{
  gps_rx_count++;
  gps_last_rx_tick = HAL_GetTick();

  if (ch == '\r') {
    return;
  }

  if (ch == '\n') {
    if ((gps_rx_build_len > 0U) && (gps_line_ready == 0U)) {
      uint8_t i;
      for (i = 0U; i < gps_rx_build_len; i++) {
        gps_rx_ready[i] = gps_rx_build[i];
      }
      gps_rx_ready[gps_rx_build_len] = '\0';
      gps_line_ready = 1U;
      gps_frame_count++;
    }
    gps_rx_build_len = 0U;
    return;
  }

  if (gps_rx_build_len < (GPS_RX_LINE_SIZE - 1U)) {
    gps_rx_build[gps_rx_build_len++] = (char)ch;
  } else {
    gps_rx_build_len = 0U;
    gps_overflow_count++;
  }
}

static void App_GPSCopyField(char *dst, size_t dst_size,
                             const char *src, size_t len)
{
  size_t n;

  if ((dst == NULL) || (src == NULL) || (dst_size == 0U)) {
    return;
  }

  n = (len < (dst_size - 1U)) ? len : (dst_size - 1U);
  (void)memcpy(dst, src, n);
  dst[n] = '\0';
}

static uint8_t App_GPSHasFix(void)
{
  return ((gps_fix_valid != 0U) &&
          (gps_lat[0] != '\0') &&
          (gps_lat[0] != '-') &&
          (gps_lon[0] != '\0') &&
          (gps_lon[0] != '-') &&
          (gps_lat_dir[0] != '\0') &&
          (gps_lon_dir[0] != '\0')) ? 1U : 0U;
}

static uint8_t App_GPSIsNmeaType(const char *line, const char *type)
{
  const char *payload;

  if ((line == NULL) || (type == NULL)) {
    return 0U;
  }

  payload = (line[0] == '$') ? (line + 1) : line;

  if (strncmp(payload, type, 3U) == 0) {
    return 1U;
  }
  if ((payload[0] != '\0') &&
      (payload[1] != '\0') &&
      (strncmp(payload + 2, type, 3U) == 0)) {
    return 1U;
  }

  return 0U;
}

static float App_GPSNmeaToDecimal(const char *coord, char hemisphere)
{
  float raw;
  int degrees;
  float minutes;
  float decimal;

  if ((coord == NULL) || (coord[0] == '\0') || (coord[0] == '-')) {
    return 0.0f;
  }

  raw = (float)atof(coord);
  degrees = (int)(raw / 100.0f);
  minutes = raw - ((float)degrees * 100.0f);
  decimal = (float)degrees + (minutes / 60.0f);

  if ((hemisphere == 'S') || (hemisphere == 'W')) {
    decimal = -decimal;
  }

  return decimal;
}

static void App_UART4SendString(const char *text)
{
  if (text == NULL) {
    return;
  }

  (void)HAL_UART_Transmit(&huart4, (uint8_t *)text,
                          (uint16_t)strlen(text), 1000U);
}

static void App_GPSBuildAlertMessage(char *dst, size_t dst_size,
                                     uint8_t from_fall)
{
  const char *event = (from_fall != 0U) ? "fall detected" : "SOS button pressed";

  if ((dst == NULL) || (dst_size == 0U)) {
    return;
  }

  if (App_GPSHasFix() != 0U) {
    float lat_dec = App_GPSNmeaToDecimal(gps_lat, gps_lat_dir[0]);
    float lon_dec = App_GPSNmeaToDecimal(gps_lon, gps_lon_dir[0]);

    (void)snprintf(dst, dst_size,
                   "Smart cane alert: %s. GPS: %.6f,%.6f https://maps.google.com/?q=%.6f,%.6f",
                   event, lat_dec, lon_dec, lat_dec, lon_dec);
  } else {
    (void)snprintf(dst, dst_size,
                   "Smart cane alert: %s. GPS: %s, satellites: %u.",
                   event, App_GPSStateText(), (unsigned int)gps_satellites);
  }
}

static void App_UART4SendGpsStatus(const char *source)
{
  char line[SIM800_ALERT_LINE_SIZE];
  char url[GPS_URL_SIZE];
  const char *src = (source != NULL) ? source : "QUERY";

  if (App_GPSHasFix() != 0U) {
    float lat_dec = App_GPSNmeaToDecimal(gps_lat, gps_lat_dir[0]);
    float lon_dec = App_GPSNmeaToDecimal(gps_lon, gps_lon_dir[0]);

    (void)snprintf(url, sizeof(url),
                   "https://maps.google.com/?q=%.6f,%.6f",
                   lat_dec, lon_dec);
    (void)snprintf(line, sizeof(line),
                   "SMART_CANE_GPS,SRC=%s,GPS=FIX,SAT=%u,RX=%lu,FRM=%lu,LAT=%.6f,LON=%.6f,URL=%s\r\n",
                   src, (unsigned int)gps_satellites,
                   (unsigned long)gps_rx_count,
                   (unsigned long)gps_frame_count,
                   lat_dec, lon_dec, url);
  } else {
    (void)snprintf(line, sizeof(line),
                   "SMART_CANE_GPS,SRC=%s,GPS=%s,SAT=%u,RX=%lu,FRM=%lu,LAT=--,LON=--,URL=NO_FIX\r\n",
                   src, App_GPSStateText(), (unsigned int)gps_satellites,
                   (unsigned long)gps_rx_count,
                   (unsigned long)gps_frame_count);
  }

  App_UART4SendString(line);
}

static void App_UART4DebugProcessLine(const char *line)
{
  if (line == NULL) {
    return;
  }

  if ((strcmp(line, "GPS?") == 0) ||
      (strcmp(line, "GPS") == 0) ||
      (strcmp(line, "gps?") == 0) ||
      (strcmp(line, "gps") == 0)) {
    App_UART4SendGpsStatus("QUERY");
  } else if ((strncmp(line, "$GP", 3U) == 0) ||
             (strncmp(line, "$GN", 3U) == 0)) {
    gps_last_rx_tick = HAL_GetTick();
    gps_rx_count += (uint32_t)strlen(line);
    gps_frame_count++;
    App_GPSParseLine(line);
    App_UART4SendGpsStatus("MOCK");
  } else if ((strcmp(line, "HELP") == 0) ||
             (strcmp(line, "help") == 0) ||
             (strcmp(line, "?") == 0)) {
    App_UART4SendString("SMART_CANE_CMD,GPS?=print GPS status,$GPRMC/$GPGGA=mock GPS\r\n");
  } else {
    App_UART4SendString("SMART_CANE_ERR,UNKNOWN_CMD,TRY=GPS?\r\n");
  }
}

static void App_UART4DebugHandleByte(uint8_t ch)
{
  if ((ch == '\r') || (ch == '\n')) {
    if (uart4_debug_rx_build_len > 0U) {
      uart4_debug_rx_build[uart4_debug_rx_build_len] = '\0';
      App_UART4DebugProcessLine(uart4_debug_rx_build);
      uart4_debug_rx_build_len = 0U;
    }
    return;
  }

  if (uart4_debug_rx_build_len < (UART4_DEBUG_RX_LINE_SIZE - 1U)) {
    uart4_debug_rx_build[uart4_debug_rx_build_len++] = (char)ch;
  } else {
    uart4_debug_rx_build_len = 0U;
    App_UART4SendString("SMART_CANE_ERR,CMD_TOO_LONG\r\n");
  }
}

static void App_UART4DebugPoll(void)
{
#if (UART4_DEBUG_CONSOLE_ENABLE != 0U)
  uint8_t ch = 0U;
  uint8_t guard = 0U;

  while ((guard < 16U) &&
         (HAL_UART_Receive(&huart4, &ch, 1U, 0U) == HAL_OK)) {
    App_UART4DebugHandleByte(ch);
    guard++;
  }
#endif
}

static void App_GPSParseRMC(const char *line)
{
  const char *p = line;
  const char *field_start = line;
  uint8_t field = 0U;

  while (*p != '\0') {
    if ((*p == ',') || (*p == '*')) {
      size_t len = (size_t)(p - field_start);

      if ((field == 2U) && (len > 0U)) {
        gps_fix_valid = (field_start[0] == 'A') ? 1U : 0U;
      } else if (field == 3U) {
        App_GPSCopyField(gps_lat, sizeof(gps_lat), field_start, len);
      } else if (field == 4U) {
        App_GPSCopyField(gps_lat_dir, sizeof(gps_lat_dir), field_start, len);
      } else if (field == 5U) {
        App_GPSCopyField(gps_lon, sizeof(gps_lon), field_start, len);
      } else if (field == 6U) {
        App_GPSCopyField(gps_lon_dir, sizeof(gps_lon_dir), field_start, len);
      }

      if (*p == '*') {
        break;
      }
      field++;
      field_start = p + 1;
    }
    p++;
  }
}

static void App_GPSParseGGA(const char *line)
{
  const char *p = line;
  const char *field_start = line;
  uint8_t field = 0U;

  while (*p != '\0') {
    if ((*p == ',') || (*p == '*')) {
      size_t len = (size_t)(p - field_start);

      if (field == 2U) {
        App_GPSCopyField(gps_lat, sizeof(gps_lat), field_start, len);
      } else if (field == 3U) {
        App_GPSCopyField(gps_lat_dir, sizeof(gps_lat_dir), field_start, len);
      } else if (field == 4U) {
        App_GPSCopyField(gps_lon, sizeof(gps_lon), field_start, len);
      } else if (field == 5U) {
        App_GPSCopyField(gps_lon_dir, sizeof(gps_lon_dir), field_start, len);
      } else if ((field == 6U) && (len > 0U)) {
        gps_fix_valid = (field_start[0] != '0') ? 1U : 0U;
      } else if (field == 7U) {
        char sats[4] = {0};
        App_GPSCopyField(sats, sizeof(sats), field_start, len);
        gps_satellites = (uint8_t)atoi(sats);
      }

      if (*p == '*') {
        break;
      }
      field++;
      field_start = p + 1;
    }
    p++;
  }
}

static void App_GPSParseLine(const char *line)
{
  if (line == NULL) {
    return;
  }

  if (App_GPSIsNmeaType(line, "RMC") != 0U) {
    App_GPSParseRMC(line);
  } else if (App_GPSIsNmeaType(line, "GGA") != 0U) {
    App_GPSParseGGA(line);
  }

  if (gps_fix_valid != 0U) {
    gps_state = GPS_STATE_FIX;
  } else {
    gps_state = GPS_STATE_NOFIX;
  }
}

static void App_GPSPoll(void)
{
  char line[GPS_RX_LINE_SIZE];
  uint32_t now = HAL_GetTick();

  if (gps_line_ready != 0U) {
    __disable_irq();
    (void)strncpy(line, gps_rx_ready, sizeof(line) - 1U);
    line[sizeof(line) - 1U] = '\0';
    gps_line_ready = 0U;
    __enable_irq();
    App_GPSParseLine(line);
  }

  if ((gps_last_rx_tick == 0U) ||
      ((now - gps_last_rx_tick) > GPS_UART_TIMEOUT_MS)) {
    gps_state = GPS_STATE_WAIT;
  } else if ((gps_state == GPS_STATE_WAIT) && (gps_rx_count > 0U)) {
    gps_state = GPS_STATE_RX;
  }
}

static const char *App_GPSStateText(void)
{
  switch (gps_state) {
    case GPS_STATE_RX:
      return "RX";
    case GPS_STATE_NOFIX:
      return "NOFIX";
    case GPS_STATE_FIX:
      return "FIX";
    case GPS_STATE_BAD:
      return "BAD";
    default:
      return "WAIT";
  }
}

static void App_OpenMVPoll(void)
{
  char line[OPENMV_RX_LINE_SIZE];

  if (openmv_line_ready != 0U) {
    __disable_irq();
    (void)strncpy(line, openmv_rx_ready, sizeof(line) - 1U);
    line[sizeof(line) - 1U] = '\0';
    openmv_line_ready = 0U;
    __enable_irq();
    App_OpenMVParseLine(line);
  }
}

static void App_ShowOpenMVData(void)
{
  char row[40];
  uint16_t color = WHITE;
  uint32_t now = HAL_GetTick();

  if ((openmv_obstacle.last_rx_tick != 0U) &&
      ((now - openmv_obstacle.last_rx_tick) <= OPENMV_OBSTACLE_TIMEOUT_MS) &&
      (openmv_obstacle.risk != OPENMV_RISK_NONE)) {
    if (openmv_obstacle.risk == OPENMV_RISK_HIGH) {
      color = RED;
    } else if (openmv_obstacle.risk == OPENMV_RISK_MED) {
      color = YELLOW;
    } else {
      color = WHITE;
    }
    (void)snprintf(row, sizeof(row), "OBS:%s %s D:%ldcm A:%ld",
                   openmv_obstacle.label,
                   App_OpenMVRiskText(openmv_obstacle.risk),
                   (long)openmv_obstacle.distance_cm,
                   (long)openmv_obstacle.area);
    App_UpdateRow(48, lcd_cache.angle, sizeof(lcd_cache.angle), color, row);
    return;
  }

  if ((openmv_result.last_rx_tick == 0U) ||
      ((now - openmv_result.last_rx_tick) > OPENMV_UART_TIMEOUT_MS)) {
    (void)snprintf(row, sizeof(row), "OpenMV: WAIT Rx:%lu Frm:%lu",
                   (unsigned long)openmv_rx_count,
                   (unsigned long)openmv_frame_count);
    App_UpdateRow(48, lcd_cache.angle, sizeof(lcd_cache.angle), YELLOW,
                  row);
    return;
  }

  switch (openmv_result.color) {
    case OPENMV_COLOR_RED:
      color = RED;
      (void)snprintf(row, sizeof(row), "OpenMV: RED   A:%ld X:%ld Y:%ld",
                     (long)openmv_result.area, (long)openmv_result.cx,
                     (long)openmv_result.cy);
      break;

    case OPENMV_COLOR_GREEN:
      color = GREEN;
      (void)snprintf(row, sizeof(row), "OpenMV: GREEN A:%ld X:%ld Y:%ld",
                     (long)openmv_result.area, (long)openmv_result.cx,
                     (long)openmv_result.cy);
      break;

    case OPENMV_COLOR_NONE:
      color = WHITE;
      (void)snprintf(row, sizeof(row), "OpenMV: NONE  A:0 X:0 Y:0");
      break;

    default:
      color = YELLOW;
      (void)snprintf(row, sizeof(row), "OpenMV: BAD FRAME Rx:%lu Ov:%lu",
                     (unsigned long)openmv_rx_count,
                     (unsigned long)openmv_overflow_count);
      break;
  }

  App_UpdateRow(48, lcd_cache.angle, sizeof(lcd_cache.angle), color, row);
}

static void App_CI1302SpeakId(uint8_t id)
{
  uint8_t frame[5] = {0xAAU, 0x55U, 0xFFU, id, 0xFBU};

  if (id == CI1302_ID_DISABLED) {
    return;
  }

  ci1302_last_tx_status = HAL_UART_Transmit(&huart2, frame, sizeof(frame), 100U);
  ci1302_last_speak_id = id;
  ci1302_last_speak_tick = HAL_GetTick();
  ci1302_tx_count++;
}

static uint8_t App_CI1302ObstacleId(const char *label)
{
  if (label == NULL) {
    return CI1302_ID_OBSTACLE;
  }
  if (strcmp(label, "person") == 0) {
    return CI1302_ID_PERSON;
  }
  if ((strcmp(label, "vehicle") == 0) ||
      (strcmp(label, "car") == 0) ||
      (strcmp(label, "bike") == 0) ||
      (strcmp(label, "bicycle") == 0) ||
      (strcmp(label, "motorcycle") == 0)) {
    return CI1302_ID_VEHICLE;
  }
  if ((strcmp(label, "step") == 0) ||
      (strcmp(label, "stairs") == 0) ||
      (strcmp(label, "curb") == 0)) {
    return CI1302_ID_STEP;
  }
  if ((strcmp(label, "tree") == 0) ||
      (strcmp(label, "pole") == 0)) {
    return CI1302_ID_TREE;
  }
  if (strcmp(label, "traffic_light") == 0) {
    return CI1302_ID_TRAFFIC_LIGHT;
  }
  return CI1302_ID_OBSTACLE;
}

static void App_CI1302ProcessObstacle(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t speak_id;

  if ((openmv_obstacle.last_rx_tick == 0U) ||
      ((now - openmv_obstacle.last_rx_tick) > OPENMV_OBSTACLE_TIMEOUT_MS)) {
    return;
  }

  if ((openmv_obstacle.risk != OPENMV_RISK_MED) &&
      (openmv_obstacle.risk != OPENMV_RISK_HIGH)) {
    return;
  }

  speak_id = App_CI1302ObstacleId(openmv_obstacle.label);
  if ((now - ci1302_last_speak_tick) >= CI1302_SPEAK_COOLDOWN_MS) {
    App_CI1302SpeakId(speak_id);
  }
}

static void App_CI1302ProcessOpenMV(void)
{
#if (CI1302_COLOR_VOICE_ENABLE != 0U)
  openmv_color_t target = OPENMV_COLOR_NONE;
  uint8_t speak_id = 0U;
  uint32_t now = HAL_GetTick();

  if ((openmv_result.last_rx_tick == 0U) ||
      ((now - openmv_result.last_rx_tick) > OPENMV_UART_TIMEOUT_MS)) {
    return;
  }

  if ((openmv_result.color == OPENMV_COLOR_RED) &&
      (openmv_result.area >= CI1302_COLOR_MIN_AREA)) {
    target = OPENMV_COLOR_RED;
    speak_id = CI1302_ID_RED;
  } else if ((openmv_result.color == OPENMV_COLOR_GREEN) &&
             (openmv_result.area >= CI1302_COLOR_MIN_AREA)) {
    target = OPENMV_COLOR_GREEN;
    speak_id = CI1302_ID_GREEN;
  } else {
    ci1302_last_spoken_color = OPENMV_COLOR_NONE;
    return;
  }

  if (((now - ci1302_last_speak_tick) >= CI1302_SPEAK_COOLDOWN_MS) &&
      ((target != ci1302_last_spoken_color) ||
       (speak_id != ci1302_last_speak_id))) {
    App_CI1302SpeakId(speak_id);
    ci1302_last_spoken_color = target;
  }
#else
  ci1302_last_spoken_color = OPENMV_COLOR_NONE;
#endif
}

static uint8_t App_SIM800Contains(const char *text)
{
  return ((text != NULL) && (strstr(sim800_response, text) != NULL)) ? 1U : 0U;
}

static uint8_t App_SIM800Command(const char *cmd, const char *expect,
                                 uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  size_t len = 0U;
  uint8_t ch = 0U;

  (void)memset(sim800_response, 0, sizeof(sim800_response));

  if (cmd != NULL) {
    (void)HAL_UART_Transmit(&huart4, (uint8_t *)cmd, (uint16_t)strlen(cmd), 300U);
  }

  while ((HAL_GetTick() - start) < timeout_ms) {
    if (HAL_UART_Receive(&huart4, &ch, 1U, 20U) == HAL_OK) {
      if (len < (sizeof(sim800_response) - 1U)) {
        sim800_response[len++] = (char)ch;
        sim800_response[len] = '\0';
      }

      if ((expect != NULL) && App_SIM800Contains(expect)) {
        return 1U;
      }
      if (App_SIM800Contains("ERROR")) {
        return 0U;
      }
    }
  }

  if (expect == NULL) {
    return (len > 0U) ? 1U : 0U;
  }

  return App_SIM800Contains(expect);
}

static void App_SIM800SetBaud(uint32_t baud)
{
  if (huart4.Init.BaudRate == baud) {
    sim800_current_baud = baud;
    return;
  }

  (void)HAL_UART_DeInit(&huart4);
  huart4.Init.BaudRate = baud;
  (void)HAL_UART_Init(&huart4);
  sim800_current_baud = baud;
  HAL_Delay(100U);
}

static uint8_t App_SIM800FindBaud(void)
{
  static const uint32_t baud_list[] = {9600U, 115200U, 57600U, 38400U, 19200U};
  uint32_t i;

  for (i = 0U; i < (sizeof(baud_list) / sizeof(baud_list[0])); i++) {
    App_SIM800SetBaud(baud_list[i]);
    if (App_SIM800Command("AT\r\n", "OK", SIM800_CMD_TIMEOUT_MS) != 0U) {
      return 1U;
    }
  }

  return 0U;
}

static void App_SIM800Probe(void)
{
  if (App_SIM800Command("AT\r\n", "OK", SIM800_CMD_TIMEOUT_MS) == 0U) {
    if (App_SIM800FindBaud() == 0U) {
      sim800_state = SIM800_STATE_NO_AT;
      return;
    }
  }

  sim800_at_ok_count++;
  (void)App_SIM800Command("ATE0\r\n", "OK", SIM800_CMD_TIMEOUT_MS);
  (void)App_SIM800Command("AT+CMGF=1\r\n", "OK", SIM800_CMD_TIMEOUT_MS);

  (void)App_SIM800Command("AT+CPIN?\r\n", NULL, SIM800_CMD_TIMEOUT_MS);

  if (App_SIM800Contains("READY")) {
    sim800_state = SIM800_STATE_READY;
  } else if (App_SIM800Contains("SIM") || App_SIM800Contains("NOT INSERTED") ||
             App_SIM800Contains("NOT READY") || App_SIM800Contains("ERROR")) {
    sim800_state = SIM800_STATE_NO_SIM;
  } else {
    sim800_state = SIM800_STATE_ERROR;
  }
}

static void App_SIM800Init(void)
{
#if (SIM800_ENABLE_AT_PROBE != 0U)
  sim800_state = SIM800_STATE_UNKNOWN;
  HAL_Delay(1200U);
  App_SIM800Probe();
  sim800_last_check_tick = HAL_GetTick();
#else
  sim800_state = SIM800_STATE_NO_AT;
  sim800_last_check_tick = HAL_GetTick();
  App_UART4SendString("SMART_CANE_UART4_READY,CMD=GPS?\r\n");
#endif
}

static void App_SIM800Poll(void)
{
#if (SIM800_ENABLE_AT_PROBE != 0U)
  uint32_t now = HAL_GetTick();

  if ((now - sim800_last_check_tick) >= SIM800_INIT_RETRY_MS) {
    sim800_last_check_tick = now;
    App_SIM800Probe();
  }
#endif
}

static uint8_t App_SIM800SendSms(const char *phone, const char *msg)
{
  char cmd[40];

  if ((phone == NULL) || (msg == NULL)) {
    return 0U;
  }

  if (sim800_state != SIM800_STATE_READY) {
    return 0U;
  }

  if (App_SIM800Command("AT+CMGF=1\r\n", "OK", SIM800_CMD_TIMEOUT_MS) == 0U) {
    return 0U;
  }

  (void)snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"\r\n", phone);
  if (App_SIM800Command(cmd, ">", 3000U) == 0U) {
    return 0U;
  }

  (void)HAL_UART_Transmit(&huart4, (uint8_t *)msg, (uint16_t)strlen(msg), 1000U);
  {
    uint8_t ctrl_z = 0x1AU;
    (void)HAL_UART_Transmit(&huart4, &ctrl_z, 1U, 100U);
  }

  return App_SIM800Command(NULL, "OK", 10000U);
}

static const char *App_SIM800StateText(void)
{
  switch (sim800_state) {
    case SIM800_STATE_NO_AT:
      return "NOAT";
    case SIM800_STATE_NO_SIM:
      return "NOSIM";
    case SIM800_STATE_READY:
      return "READY";
    case SIM800_STATE_ERROR:
      return "ERR";
    default:
      return "CHECK";
  }
}

static const char *App_SOSStateText(void)
{
  switch (sos_state) {
    case SOS_STATE_SKIP_NO_SIM:
      return "SKIP";
    case SOS_STATE_TEST_OK:
      return "TEST";
    case SOS_STATE_SENT:
      return "SENT";
    case SOS_STATE_FAIL:
      return "FAIL";
    default:
      return "IDLE";
  }
}

static void App_SOSTrigger(uint8_t from_fall)
{
  uint32_t now = HAL_GetTick();
  char msg[SIM800_ALERT_LINE_SIZE];

  if ((from_fall == 0U) &&
      (sos_last_trigger_tick != 0U) &&
      ((now - sos_last_trigger_tick) < SIM800_SOS_COOLDOWN_MS)) {
    return;
  }
  sos_last_trigger_tick = now;
  App_GPSBuildAlertMessage(msg, sizeof(msg), from_fall);

  App_CI1302SpeakId((from_fall != 0U) ? CI1302_ID_FALL : CI1302_ID_SOS_SENDING);
  if (from_fall != 0U) {
    App_OpenMVSendCommand("FALL\n");
  }
  App_UART4SendGpsStatus((from_fall != 0U) ? "FALL" : "KEY");

  if (sim800_state == SIM800_STATE_READY) {
#if (SIM800_ENABLE_REAL_SMS != 0U)
    sos_state = App_SIM800SendSms(SIM800_SOS_PHONE, msg) ? SOS_STATE_SENT : SOS_STATE_FAIL;
#else
    (void)msg;
    sos_state = SOS_STATE_TEST_OK;
#endif
  } else {
    (void)msg;
    sos_state = SOS_STATE_SKIP_NO_SIM;
  }
}

static void App_SOSProcess(uint8_t is_fall)
{
  uint32_t now = HAL_GetTick();
  GPIO_PinState key_state = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);

  if ((key_state == GPIO_PIN_RESET) &&
      ((now - key_last_trigger_tick) >= APP_KEY_DEBOUNCE_MS)) {
    key_last_trigger_tick = now;
    App_SOSTrigger(0U);
  }

  if (is_fall != 0U) {
    if (sos_fall_latched == 0U) {
      sos_fall_latched = 1U;
      App_SOSTrigger(1U);
    }
  } else {
    sos_fall_latched = 0U;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    App_OpenMVHandleByte(openmv_rx_byte);
    (void)HAL_UART_Receive_IT(&huart1, &openmv_rx_byte, 1U);
  } else if (huart->Instance == USART3) {
    App_GPSHandleByte(gps_rx_byte);
    (void)HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    (void)HAL_UART_Receive_IT(&huart1, &openmv_rx_byte, 1U);
  } else if (huart->Instance == USART3) {
    (void)HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_SPI6_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  lcd_init_dev(&lcd_desc, LCD_1_47_INCH, LCD_ROTATE_90);
  App_OpenMVStartReceive();
  App_GPSStartReceive();
  App_ShowLayout();
  HAL_Delay(800U);
  App_CI1302SpeakId(CI1302_ID_SYSTEM_READY);
  App_SIM800Init();
  if (MPU6050_Init() == HAL_OK) {
    mpu_state = APP_MPU_READY;
  } else {
    mpu_state = APP_MPU_NOT_READY;
    App_ShowMpuError(MPU6050_ReadID());
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    App_OpenMVPoll();
    App_GPSPoll();
    App_UART4DebugPoll();
    App_SIM800Poll();

    if (mpu_state != APP_MPU_READY) {
      if ((now - last_mpu_retry_tick) >= APP_MPU_RETRY_MS) {
        last_mpu_retry_tick = now;
        App_ShowLayout();
        if (MPU6050_Init() == HAL_OK) {
          mpu_state = APP_MPU_READY;
          mpu_read_error_count = 0U;
        } else {
          App_ShowMpuError(MPU6050_ReadID());
        }
      }
      if ((now - last_lcd_refresh_tick) >= APP_LCD_REFRESH_MS) {
        last_lcd_refresh_tick = now;
        App_ShowOpenMVData();
      }
      App_SOSProcess(0U);
      App_CI1302ProcessObstacle();
      App_CI1302ProcessOpenMV();
      HAL_Delay(APP_LOOP_DELAY_MS);
      continue;
    }

    if (MPU6050_ReadData(&mpu) == HAL_OK) {
      mpu_read_error_count = 0U;
      MPU6050_GetAngle(&mpu);
      fall_flag = MPU_Check_Fall(&mpu);
    } else {
      fall_flag = 0U;
      if (++mpu_read_error_count >= APP_MAX_READ_ERRORS) {
        mpu_state = APP_MPU_NOT_READY;
        App_ShowMpuError(MPU6050_ReadID());
      }
    }

    App_SOSProcess(fall_flag);
    if (fall_flag == 0U) {
      App_CI1302ProcessObstacle();
      App_CI1302ProcessOpenMV();
    }

    if ((now - last_lcd_refresh_tick) >= APP_LCD_REFRESH_MS) {
      last_lcd_refresh_tick = now;
      if (mpu_state == APP_MPU_READY) {
        App_ShowMpuData(&mpu, fall_flag);
      }
    }

    HAL_Delay(APP_LOOP_DELAY_MS);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}


/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

