#ifndef __JY901S_H
#define __JY901S_H

#include "stm32f10x.h"

/*
 * WIT JY901S standard UART connection on the expansion board:
 *
 *   JY901S RX -> PA2 / USART2_TX
 *   JY901S TX -> PA3 / USART2_RX
 *   JY901S VCC -> VCC
 *   JY901S GND -> GND
 *
 * The module uses 8 data bits, no parity and one stop bit. JY901S normally
 * ships at 9600 baud. Override this macro at project level if the module has
 * previously been configured to another baud rate.
 *
 * JY901S_Init() only starts reception. It deliberately does not change the
 * module algorithm, calibration or saved configuration.
 */
#ifndef JY901S_USART_BAUD_RATE
#define JY901S_USART_BAUD_RATE        9600UL
#endif

#define JY901S_DATA_ACCELERATION      0x01U
#define JY901S_DATA_ANGULAR_VELOCITY  0x02U
#define JY901S_DATA_ANGLE             0x04U
#define JY901S_DATA_ALL               0x07U

/*
 * Converted engineering values from the module's standard 0x51, 0x52 and
 * 0x53 packets. Angles use the module's own internal attitude solution.
 */
typedef struct
{
    float acceleration_x_g;
    float acceleration_y_g;
    float acceleration_z_g;
    float angular_velocity_x_dps;
    float angular_velocity_y_dps;
    float angular_velocity_z_dps;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float temperature_c;
    uint8_t valid_flags;
    uint32_t valid_frame_count;
    uint32_t acceleration_frame_count;
    uint32_t angular_velocity_frame_count;
    uint32_t checksum_error_count;
    uint32_t overrun_error_count;
} JY901S_Data;

void JY901S_Init(void);

/*
 * Copies one interrupt-safe snapshot and returns its valid_flags.
 *
 * Example:
 *   JY901S_Data imu;
 *   if ((JY901S_GetData(&imu) & JY901S_DATA_ANGLE) != 0U)
 *   {
 *       yaw = imu.yaw_deg;
 *   }
 */
uint8_t JY901S_GetData(JY901S_Data *data);
uint8_t JY901S_HasData(uint8_t required_flags);
uint8_t JY901S_IsReceiving(void);

/*
 * Low-level WIT register command:
 *   FF AA register value_low value_high
 *
 * This function does not unlock or save configuration automatically.
 * It is provided for later calibration/output-rate/zero-angle operations
 * without forcing any sensor configuration change during normal startup.
 */
void JY901S_WriteRegister(uint8_t register_address, uint16_t value);

#endif
