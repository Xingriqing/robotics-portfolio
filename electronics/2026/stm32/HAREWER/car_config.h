#ifndef __CAR_CONFIG_H
#define __CAR_CONFIG_H

#include "stm32f10x.h"

typedef struct
{
    int32_t kp_x100;
    int32_t ki_x100;
    int32_t kd_x100;
    int32_t speed;
} TaskPidParameters;

#define CAR_CONFIG_SPEED_MIN          10
#define CAR_CONFIG_SPEED_MAX          60
#define CAR_CONFIG_SPEED_DEFAULT      24
#define CAR_CONFIG_BALL_SPEED_DEFAULT 20
#define CAR_CONFIG_GYRO_DAMPING_MIN       (-50)
#define CAR_CONFIG_GYRO_DAMPING_MAX         50
#define CAR_CONFIG_GYRO_DAMPING_DEFAULT       8
#define CAR_CONFIG_SOFT_START_MIN_MS        500
#define CAR_CONFIG_SOFT_START_MAX_MS       8000
#define CAR_CONFIG_SOFT_START_DEFAULT_MS   4000
#define CAR_CONFIG_TASK4_ENCODER_MIN      500
#define CAR_CONFIG_TASK4_ENCODER_MAX   200000
#define CAR_CONFIG_TASK4_ENCODER_DEFAULT 10166
#define CAR_CONFIG_TASK56_SLOWDOWN_MIN      500
#define CAR_CONFIG_TASK56_SLOWDOWN_MAX   200000
#define CAR_CONFIG_TASK5_SLOWDOWN_DEFAULT  40925
#define CAR_CONFIG_TASK6_SLOWDOWN_DEFAULT  18000

/* Bottom-car task numbers are the original competition requirement numbers. */
typedef enum
{
    CAR_TASK_2 = 2,
    CAR_TASK_3 = 3,
    CAR_TASK_4 = 4,
    CAR_TASK_5 = 5,
    CAR_TASK_6 = 6
} CarTaskNumber;

/*
 * Line-following tasks own independent PID/speed profiles. TASK 3 is the
 * stationary ball sequence and therefore has no wheel PID profile.
 */
typedef struct
{
    int32_t selected_task;
    TaskPidParameters task_2_pid;
    TaskPidParameters task_4_pid;
    TaskPidParameters task_5_pid;
    TaskPidParameters task_6_pid;
    /* Legacy Flash field retained for compatibility; control no longer uses it. */
    int32_t task_4_encoder_target_counts;
    /* Legacy V7 storage retained for Flash compatibility; no longer used. */
    int32_t task_5_encoder_slowdown_counts;
    int32_t task_6_encoder_slowdown_counts;
    /* Signed PWM/(deg/s), stored x100. Shared by TASK 2/4/5/6. */
    int32_t gyro_damping_x100;
    /* Global KEY1 rounded-trapezoidal ramp shared by TASK 4/5/6. */
    int32_t soft_start_duration_ms;
} CarParameters;

typedef enum
{
    CAR_CONFIG_SAVE_OK = 0,
    CAR_CONFIG_SAVE_ERASE_ERROR,
    CAR_CONFIG_SAVE_WRITE_ERROR,
    CAR_CONFIG_SAVE_VERIFY_ERROR
} CarConfigSaveResult;

/*
 * The STM32F103RC has 256 KB Flash and 2 KB erase pages. The final two
 * pages are reserved for alternating, power-loss-tolerant parameter copies.
 * Keep the Keil IROM size at 0x3F000 so application code cannot enter them.
 */
#define CAR_CONFIG_FLASH_PAGE_A       0x0803F000UL
#define CAR_CONFIG_FLASH_PAGE_B       0x0803F800UL
#define CAR_CONFIG_FLASH_PAGE_SIZE    0x00000800UL

uint8_t CarConfig_Init(void);
const CarParameters *CarConfig_Get(void);
const TaskPidParameters *CarConfig_GetSelectedPid(void);
TaskPidParameters *CarConfig_GetTaskPid(CarParameters *parameters,
                                        uint8_t task_number);
uint8_t CarConfig_IsSupportedTask(uint8_t task_number);
void CarConfig_Apply(const CarParameters *parameters);
void CarConfig_LoadDefaults(void);
void CarConfig_Sanitize(CarParameters *parameters);
CarConfigSaveResult CarConfig_Save(void);
uint8_t CarConfig_IsDirty(void);
uint8_t CarConfig_HasSavedCopy(void);

#endif
