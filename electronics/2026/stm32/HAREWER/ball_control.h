#ifndef __BALL_CONTROL_H
#define __BALL_CONTROL_H

#include "stm32f10x.h"

/*
 * Orange Pi UART protocol and stepper safety layer.
 *
 * Host UART TX -> U27 pin 3 UART4_RX (PC11); grounds must be connected.
 * Host UART RX <- U27 pin 2 UART4_TX (PC10).
 *
 * Both UARTs use 115200 baud, 8 data bits, no parity and 1 stop bit.
 * Both boards are 3.3 V TTL. Keep their normal power supplies separate and
 * do not connect U27 pin 1 (VCC) between the two boards.
 */
#define BALL_CONTROL_UART_BAUD_RATE          115200UL

/* Every protocol frame is AA 55 TYPE DATA0 DATA1 SEQ AUX CRC8. */
#define BALL_FRAME_TYPE_MOTOR_CONTROL            0x21U
#define BALL_FRAME_TYPE_TASK_EVENT               0x31U
#define BALL_FRAME_TYPE_HOST_STATUS              0x33U
#define BALL_FRAME_TYPE_TASK_COMMAND             0x34U

/* TYPE_TASK_EVENT DATA0=task number, DATA1=event, AUX=result/reserved. */
#define BALL_TASK_EVENT_SELECTED                  0x01U
#define BALL_TASK_EVENT_COMPLETED                 0x02U
#define BALL_TASK_RESULT_OK                       0x00U

/* 0x33 VALUE status bits; AUX carries the host's current task number. */
#define BALL_HOST_STATUS_PROGRAM_RUNNING          0x0001U
#define BALL_HOST_STATUS_VISION_READY             0x0002U
#define BALL_HOST_STATUS_CONTROLLER_READY         0x0004U
#define BALL_HOST_STATUS_TASK_ACTIVE              0x0008U
#define BALL_HOST_STATUS_CONTROL_ENABLED          0x0010U
#define BALL_HOST_STATUS_REQUIRED_READY \
    (BALL_HOST_STATUS_PROGRAM_RUNNING | \
     BALL_HOST_STATUS_VISION_READY | \
     BALL_HOST_STATUS_CONTROLLER_READY)

/* 0x34 VALUE is signed target position in 0.1 cm; AUX is task number. */
#define BALL_TASK6_TARGET_MIN_TENTHS_CM              (-135)
#define BALL_TASK6_TARGET_MAX_TENTHS_CM                135

/* Keep the host's original signed-RPM field and range unchanged. */
#define BALL_CONTROL_MAX_SPEED_RPM               120U
/* Internally map +/-120 to bounded absolute CPOS endpoints. */
#define BALL_CONTROL_MAX_TARGET_CPOS            30000L

/* EMM native absolute-position mode: CPOS is converted to 0xFD pulses. */
#define BALL_POSITION_DEADBAND_CPOS                 80L
#define BALL_POSITION_MOVE_SPEED_RPM               80U

#define BALL_CONTROL_STALE_STOP_MS                100U
#define BALL_CONTROL_LINK_ERROR_MS                500U

/* Dashboard/menu link indication expires if valid protocol frames stop. */
#define BALL_CONTROL_HOST_LINK_TIMEOUT_MS         1000U

typedef enum
{
    BALL_CONTROL_STOPPED = 0,
    BALL_CONTROL_WAITING_HOST,
    BALL_CONTROL_DRIVING_POSITIVE,
    BALL_CONTROL_DRIVING_NEGATIVE,
    BALL_CONTROL_HOLDING,
    BALL_CONTROL_SAFETY_LIMIT,
    BALL_CONTROL_LINK_ERROR
} BallControlState;

typedef struct
{
    uint8_t connected;
    uint8_t last_frame_type;
    uint8_t last_sequence;
    uint8_t last_aux;
    uint8_t last_task_number;
    uint8_t last_task_event;
    uint8_t last_task_result;
    int16_t last_control_rpm;
    uint32_t received_byte_count;
    uint32_t valid_frame_count;
    uint32_t motor_frame_count;
    uint32_t task_frame_count;
    uint32_t transmitted_frame_count;
    uint32_t invalid_frame_count;
    uint32_t uart_error_count;
    uint32_t last_frame_age_ms;
} BallControlUartStatus;

typedef struct
{
    uint8_t connected;
    uint8_t status_fresh;
    uint8_t program_running;
    uint8_t vision_ready;
    uint8_t controller_ready;
    uint8_t task_active;
    uint8_t control_enabled;
    uint8_t current_task;
    uint16_t flags;
} BallControlHostStatus;

void BallControl_Init(void);
/* The application task gate decides when fresh 0x21 frames may run. */
void BallControl_Stop(void);
void BallControl_Update(void);

/* Send one operator-confirmed task and optional TASK6 0.1 cm target. */
uint8_t BallControl_SendTaskSelection(uint8_t task_number,
                                      int16_t target_tenths_cm);
/* Queue the latest planned/wheel 0x32 sample without blocking the main loop. */
void BallControl_ServiceAccelerationTelemetry(void);
/* Consume one matching completion returned by the Orange Pi. */
uint8_t BallControl_TakeTaskCompletion(uint8_t expected_task_number,
                                       uint8_t *result);

BallControlState BallControl_GetState(void);
uint8_t BallControl_IsActive(void);
uint8_t BallControl_HasCommand(void);
uint8_t BallControl_IsHostConnected(void);
uint8_t BallControl_IsHostProgramReady(void);
void BallControl_GetHostStatus(BallControlHostStatus *status);
void BallControl_GetUartStatus(BallControlUartStatus *status);
int16_t BallControl_GetCommandRpm(void);
uint32_t BallControl_GetFrameCount(void);
uint32_t BallControl_GetElapsedMs(void);

#endif
