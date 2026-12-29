#include "car_config.h"
#include "stm32f10x_flash.h"
#include <stddef.h>
#include <string.h>

#define CAR_CONFIG_MAGIC             0x43415250UL
#define CAR_CONFIG_FORMAT_VERSION    7U
#define CAR_CONFIG_PREVIOUS_VERSION  6U
#define CAR_CONFIG_VERSION_5         5U
#define CAR_CONFIG_VERSION_4         4U
#define CAR_CONFIG_VERSION_3         3U
#define CAR_CONFIG_LEGACY_VERSION    2U
#define CAR_CONFIG_COMMIT_MARKER     0x5AA5C33CUL
#define CAR_CONFIG_TASK5_OLD_SLOWDOWN_DEFAULT 18000
#define CAR_CONFIG_OLDER_SOFT_START_DEFAULT_MS   1000
#define CAR_CONFIG_PREVIOUS_SOFT_START_DEFAULT_MS 2000
#define CAR_CONFIG_LAST_SOFT_START_DEFAULT_MS     3000

typedef struct
{
    int32_t kp_x100;
    int32_t ki_x100;
    int32_t kd_x100;
} TaskPidParametersV2;

typedef struct
{
    int32_t selected_task;
    TaskPidParametersV2 task_2_pid;
    TaskPidParametersV2 task_4_pid;
    TaskPidParametersV2 task_5_pid;
    TaskPidParametersV2 task_6_pid;
} CarParametersV2;

typedef struct
{
    int32_t selected_task;
    TaskPidParameters task_2_pid;
    TaskPidParameters task_4_pid;
    TaskPidParameters task_5_pid;
    TaskPidParameters task_6_pid;
} CarParametersV3;

typedef struct
{
    int32_t selected_task;
    TaskPidParameters task_2_pid;
    TaskPidParameters task_4_pid;
    TaskPidParameters task_5_pid;
    TaskPidParameters task_6_pid;
    int32_t task_4_encoder_target_counts;
} CarParametersV4;

typedef struct
{
    int32_t selected_task;
    TaskPidParameters task_2_pid;
    TaskPidParameters task_4_pid;
    TaskPidParameters task_5_pid;
    TaskPidParameters task_6_pid;
    int32_t task_4_encoder_target_counts;
    int32_t gyro_damping_x100;
} CarParametersV5;

typedef struct
{
    int32_t selected_task;
    TaskPidParameters task_2_pid;
    TaskPidParameters task_4_pid;
    TaskPidParameters task_5_pid;
    TaskPidParameters task_6_pid;
    int32_t task_4_encoder_target_counts;
    int32_t gyro_damping_x100;
    int32_t soft_start_duration_ms;
} CarParametersV6;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParameters parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecord;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParametersV6 parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecordV6;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParametersV5 parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecordV5;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParametersV4 parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecordV4;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParametersV3 parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecordV3;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t sequence;
    CarParametersV2 parameters;
    uint32_t crc32;
    uint32_t commit_marker;
} CarConfigFlashRecordV2;

/*
 * Version-2 records were written by the previous firmware. These checks
 * make any compiler layout change fail at build time instead of silently
 * misreading an old Flash record.
 */
typedef char CarConfigV2PayloadSizeCheck[
    (sizeof(CarParametersV2) == 52U) ? 1 : -1];
typedef char CarConfigV2RecordSizeCheck[
    (sizeof(CarConfigFlashRecordV2) == 72U) ? 1 : -1];
typedef char CarConfigV3PayloadSizeCheck[
    (sizeof(CarParametersV3) == 68U) ? 1 : -1];
typedef char CarConfigV3RecordSizeCheck[
    (sizeof(CarConfigFlashRecordV3) == 88U) ? 1 : -1];
typedef char CarConfigV4PayloadSizeCheck[
    (sizeof(CarParametersV4) == 72U) ? 1 : -1];
typedef char CarConfigV4RecordSizeCheck[
    (sizeof(CarConfigFlashRecordV4) == 92U) ? 1 : -1];
typedef char CarConfigV5PayloadSizeCheck[
    (sizeof(CarParametersV5) == 76U) ? 1 : -1];
typedef char CarConfigV5RecordSizeCheck[
    (sizeof(CarConfigFlashRecordV5) == 96U) ? 1 : -1];
typedef char CarConfigV6PayloadSizeCheck[
    (sizeof(CarParametersV6) == 80U) ? 1 : -1];
typedef char CarConfigV6RecordSizeCheck[
    (sizeof(CarConfigFlashRecordV6) == 100U) ? 1 : -1];
typedef char CarConfigV7PayloadSizeCheck[
    (sizeof(CarParameters) == 88U) ? 1 : -1];
typedef char CarConfigV7RecordSizeCheck[
    (sizeof(CarConfigFlashRecord) == 108U) ? 1 : -1];

static CarParameters car_parameters;
static CarParameters car_saved_parameters;
static uint32_t car_saved_sequence = 0U;
static uint32_t car_saved_page = 0U;
static uint8_t car_has_saved_copy = 0U;
static uint8_t car_needs_format_upgrade = 0U;

static int32_t CarConfig_Clamp(int32_t value,
                               int32_t minimum,
                               int32_t maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static void CarConfig_SetDefaults(CarParameters *parameters)
{
    parameters->selected_task = CAR_TASK_2;

    parameters->task_2_pid.kp_x100 = 1000;
    parameters->task_2_pid.ki_x100 = 0;
    parameters->task_2_pid.kd_x100 = 200;
    parameters->task_2_pid.speed = CAR_CONFIG_SPEED_DEFAULT;
    parameters->task_4_pid = parameters->task_2_pid;
    parameters->task_5_pid = parameters->task_2_pid;
    parameters->task_6_pid = parameters->task_2_pid;
    parameters->task_4_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
    parameters->task_5_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
    parameters->task_6_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
    parameters->task_4_encoder_target_counts =
        CAR_CONFIG_TASK4_ENCODER_DEFAULT;
    parameters->task_5_encoder_slowdown_counts =
        CAR_CONFIG_TASK5_SLOWDOWN_DEFAULT;
    parameters->task_6_encoder_slowdown_counts =
        CAR_CONFIG_TASK6_SLOWDOWN_DEFAULT;
    parameters->gyro_damping_x100 =
        CAR_CONFIG_GYRO_DAMPING_DEFAULT;
    parameters->soft_start_duration_ms =
        CAR_CONFIG_SOFT_START_DEFAULT_MS;
}

static uint8_t CarConfig_UpgradeBallTaskSpeedDefaults(
    CarParameters *parameters)
{
    uint8_t changed = 0U;

    if (parameters->task_4_pid.speed == CAR_CONFIG_SPEED_DEFAULT)
    {
        parameters->task_4_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
        changed = 1U;
    }
    if (parameters->task_5_pid.speed == CAR_CONFIG_SPEED_DEFAULT)
    {
        parameters->task_5_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
        changed = 1U;
    }
    if (parameters->task_6_pid.speed == CAR_CONFIG_SPEED_DEFAULT)
    {
        parameters->task_6_pid.speed = CAR_CONFIG_BALL_SPEED_DEFAULT;
        changed = 1U;
    }

    return changed;
}

uint8_t CarConfig_IsSupportedTask(uint8_t task_number)
{
    return ((task_number == (uint8_t)CAR_TASK_2) ||
            (task_number == (uint8_t)CAR_TASK_3) ||
            (task_number == (uint8_t)CAR_TASK_4) ||
            (task_number == (uint8_t)CAR_TASK_5) ||
            (task_number == (uint8_t)CAR_TASK_6)) ? 1U : 0U;
}

TaskPidParameters *CarConfig_GetTaskPid(CarParameters *parameters,
                                        uint8_t task_number)
{
    if (parameters == 0)
    {
        return 0;
    }

    switch (task_number)
    {
        case CAR_TASK_2:
            return &parameters->task_2_pid;
        case CAR_TASK_4:
            return &parameters->task_4_pid;
        case CAR_TASK_5:
            return &parameters->task_5_pid;
        case CAR_TASK_6:
            return &parameters->task_6_pid;
        default:
            return 0;
    }
}

static void CarConfig_SanitizePid(TaskPidParameters *pid)
{
    pid->kp_x100 = CarConfig_Clamp(pid->kp_x100, 0, 5000);
    pid->ki_x100 = CarConfig_Clamp(pid->ki_x100, 0, 1000);
    pid->kd_x100 = CarConfig_Clamp(pid->kd_x100, 0, 3000);
    pid->speed = CarConfig_Clamp(pid->speed,
                                 CAR_CONFIG_SPEED_MIN,
                                 CAR_CONFIG_SPEED_MAX);
}

void CarConfig_Sanitize(CarParameters *parameters)
{
    if (parameters == 0)
    {
        return;
    }

    if (CarConfig_IsSupportedTask(
            (uint8_t)parameters->selected_task) == 0U)
    {
        parameters->selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePid(&parameters->task_2_pid);
    CarConfig_SanitizePid(&parameters->task_4_pid);
    CarConfig_SanitizePid(&parameters->task_5_pid);
    CarConfig_SanitizePid(&parameters->task_6_pid);
    parameters->task_4_encoder_target_counts =
        CarConfig_Clamp(parameters->task_4_encoder_target_counts,
                        CAR_CONFIG_TASK4_ENCODER_MIN,
                        CAR_CONFIG_TASK4_ENCODER_MAX);
    parameters->task_5_encoder_slowdown_counts =
        CarConfig_Clamp(parameters->task_5_encoder_slowdown_counts,
                        CAR_CONFIG_TASK56_SLOWDOWN_MIN,
                        CAR_CONFIG_TASK56_SLOWDOWN_MAX);
    parameters->task_6_encoder_slowdown_counts =
        CarConfig_Clamp(parameters->task_6_encoder_slowdown_counts,
                        CAR_CONFIG_TASK56_SLOWDOWN_MIN,
                        CAR_CONFIG_TASK56_SLOWDOWN_MAX);
    parameters->gyro_damping_x100 =
        CarConfig_Clamp(parameters->gyro_damping_x100,
                        CAR_CONFIG_GYRO_DAMPING_MIN,
                        CAR_CONFIG_GYRO_DAMPING_MAX);
    parameters->soft_start_duration_ms =
        CarConfig_Clamp(parameters->soft_start_duration_ms,
                        CAR_CONFIG_SOFT_START_MIN_MS,
                        CAR_CONFIG_SOFT_START_MAX_MS);
}

static uint32_t CarConfig_Crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t byte_index;
    uint8_t bit_index;

    for (byte_index = 0U; byte_index < length; ++byte_index)
    {
        crc ^= data[byte_index];
        for (bit_index = 0U; bit_index < 8U; ++bit_index)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return ~crc;
}

static uint8_t CarConfig_ParametersValid(const CarParameters *parameters)
{
    CarParameters checked;

    checked = *parameters;
    CarConfig_Sanitize(&checked);
    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ? 1U : 0U;
}

static uint8_t CarConfig_ParametersV6Valid(
    const CarParametersV6 *parameters)
{
    CarParametersV6 checked;

    checked = *parameters;
    if (CarConfig_IsSupportedTask(
            (uint8_t)checked.selected_task) == 0U)
    {
        checked.selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePid(&checked.task_2_pid);
    CarConfig_SanitizePid(&checked.task_4_pid);
    CarConfig_SanitizePid(&checked.task_5_pid);
    CarConfig_SanitizePid(&checked.task_6_pid);
    checked.task_4_encoder_target_counts =
        CarConfig_Clamp(checked.task_4_encoder_target_counts,
                        CAR_CONFIG_TASK4_ENCODER_MIN,
                        CAR_CONFIG_TASK4_ENCODER_MAX);
    checked.gyro_damping_x100 =
        CarConfig_Clamp(checked.gyro_damping_x100,
                        CAR_CONFIG_GYRO_DAMPING_MIN,
                        CAR_CONFIG_GYRO_DAMPING_MAX);
    checked.soft_start_duration_ms =
        CarConfig_Clamp(checked.soft_start_duration_ms,
                        CAR_CONFIG_SOFT_START_MIN_MS,
                        CAR_CONFIG_SOFT_START_MAX_MS);

    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ?
           1U : 0U;
}

static uint8_t CarConfig_ParametersV5Valid(
    const CarParametersV5 *parameters)
{
    CarParametersV5 checked;

    checked = *parameters;
    if (CarConfig_IsSupportedTask(
            (uint8_t)checked.selected_task) == 0U)
    {
        checked.selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePid(&checked.task_2_pid);
    CarConfig_SanitizePid(&checked.task_4_pid);
    CarConfig_SanitizePid(&checked.task_5_pid);
    CarConfig_SanitizePid(&checked.task_6_pid);
    checked.task_4_encoder_target_counts =
        CarConfig_Clamp(checked.task_4_encoder_target_counts,
                        CAR_CONFIG_TASK4_ENCODER_MIN,
                        CAR_CONFIG_TASK4_ENCODER_MAX);
    checked.gyro_damping_x100 =
        CarConfig_Clamp(checked.gyro_damping_x100,
                        CAR_CONFIG_GYRO_DAMPING_MIN,
                        CAR_CONFIG_GYRO_DAMPING_MAX);

    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ?
           1U : 0U;
}

static uint8_t CarConfig_ParametersV4Valid(
    const CarParametersV4 *parameters)
{
    CarParametersV4 checked;

    checked = *parameters;
    if (CarConfig_IsSupportedTask(
            (uint8_t)checked.selected_task) == 0U)
    {
        checked.selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePid(&checked.task_2_pid);
    CarConfig_SanitizePid(&checked.task_4_pid);
    CarConfig_SanitizePid(&checked.task_5_pid);
    CarConfig_SanitizePid(&checked.task_6_pid);
    checked.task_4_encoder_target_counts =
        CarConfig_Clamp(checked.task_4_encoder_target_counts,
                        CAR_CONFIG_TASK4_ENCODER_MIN,
                        CAR_CONFIG_TASK4_ENCODER_MAX);

    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ?
           1U : 0U;
}

static uint8_t CarConfig_ParametersV3Valid(
    const CarParametersV3 *parameters)
{
    CarParametersV3 checked;

    checked = *parameters;
    if (CarConfig_IsSupportedTask(
            (uint8_t)checked.selected_task) == 0U)
    {
        checked.selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePid(&checked.task_2_pid);
    CarConfig_SanitizePid(&checked.task_4_pid);
    CarConfig_SanitizePid(&checked.task_5_pid);
    CarConfig_SanitizePid(&checked.task_6_pid);

    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ?
           1U : 0U;
}

static void CarConfig_SanitizePidV2(TaskPidParametersV2 *pid)
{
    pid->kp_x100 = CarConfig_Clamp(pid->kp_x100, 0, 5000);
    pid->ki_x100 = CarConfig_Clamp(pid->ki_x100, 0, 1000);
    pid->kd_x100 = CarConfig_Clamp(pid->kd_x100, 0, 3000);
}

static uint8_t CarConfig_ParametersV2Valid(
    const CarParametersV2 *parameters)
{
    CarParametersV2 checked;

    checked = *parameters;
    if (CarConfig_IsSupportedTask(
            (uint8_t)checked.selected_task) == 0U)
    {
        checked.selected_task = CAR_TASK_2;
    }
    CarConfig_SanitizePidV2(&checked.task_2_pid);
    CarConfig_SanitizePidV2(&checked.task_4_pid);
    CarConfig_SanitizePidV2(&checked.task_5_pid);
    CarConfig_SanitizePidV2(&checked.task_6_pid);

    return (memcmp(&checked, parameters, sizeof(checked)) == 0) ?
           1U : 0U;
}

static void CarConfig_MigrateV2(const CarParametersV2 *old_parameters,
                                CarParameters *new_parameters)
{
    CarConfig_SetDefaults(new_parameters);
    new_parameters->selected_task = old_parameters->selected_task;

    new_parameters->task_2_pid.kp_x100 =
        old_parameters->task_2_pid.kp_x100;
    new_parameters->task_2_pid.ki_x100 =
        old_parameters->task_2_pid.ki_x100;
    new_parameters->task_2_pid.kd_x100 =
        old_parameters->task_2_pid.kd_x100;

    new_parameters->task_4_pid.kp_x100 =
        old_parameters->task_4_pid.kp_x100;
    new_parameters->task_4_pid.ki_x100 =
        old_parameters->task_4_pid.ki_x100;
    new_parameters->task_4_pid.kd_x100 =
        old_parameters->task_4_pid.kd_x100;

    new_parameters->task_5_pid.kp_x100 =
        old_parameters->task_5_pid.kp_x100;
    new_parameters->task_5_pid.ki_x100 =
        old_parameters->task_5_pid.ki_x100;
    new_parameters->task_5_pid.kd_x100 =
        old_parameters->task_5_pid.kd_x100;

    new_parameters->task_6_pid.kp_x100 =
        old_parameters->task_6_pid.kp_x100;
    new_parameters->task_6_pid.ki_x100 =
        old_parameters->task_6_pid.ki_x100;
    new_parameters->task_6_pid.kd_x100 =
        old_parameters->task_6_pid.kd_x100;

    CarConfig_Sanitize(new_parameters);
}

static void CarConfig_MigrateV3(const CarParametersV3 *old_parameters,
                                 CarParameters *new_parameters)
{
    CarConfig_SetDefaults(new_parameters);
    new_parameters->selected_task = old_parameters->selected_task;
    new_parameters->task_2_pid = old_parameters->task_2_pid;
    new_parameters->task_4_pid = old_parameters->task_4_pid;
    new_parameters->task_5_pid = old_parameters->task_5_pid;
    new_parameters->task_6_pid = old_parameters->task_6_pid;
    (void)CarConfig_UpgradeBallTaskSpeedDefaults(new_parameters);
    CarConfig_Sanitize(new_parameters);
}

static void CarConfig_MigrateV4(const CarParametersV4 *old_parameters,
                                CarParameters *new_parameters)
{
    CarConfig_SetDefaults(new_parameters);
    new_parameters->selected_task = old_parameters->selected_task;
    new_parameters->task_2_pid = old_parameters->task_2_pid;
    new_parameters->task_4_pid = old_parameters->task_4_pid;
    new_parameters->task_5_pid = old_parameters->task_5_pid;
    new_parameters->task_6_pid = old_parameters->task_6_pid;
    new_parameters->task_4_encoder_target_counts =
        old_parameters->task_4_encoder_target_counts;
    (void)CarConfig_UpgradeBallTaskSpeedDefaults(new_parameters);
    CarConfig_Sanitize(new_parameters);
}

static void CarConfig_MigrateV5(const CarParametersV5 *old_parameters,
                                 CarParameters *new_parameters)
{
    CarConfig_SetDefaults(new_parameters);
    new_parameters->selected_task = old_parameters->selected_task;
    new_parameters->task_2_pid = old_parameters->task_2_pid;
    new_parameters->task_4_pid = old_parameters->task_4_pid;
    new_parameters->task_5_pid = old_parameters->task_5_pid;
    new_parameters->task_6_pid = old_parameters->task_6_pid;
    new_parameters->task_4_encoder_target_counts =
        old_parameters->task_4_encoder_target_counts;
    new_parameters->gyro_damping_x100 =
        old_parameters->gyro_damping_x100;
    (void)CarConfig_UpgradeBallTaskSpeedDefaults(new_parameters);
    CarConfig_Sanitize(new_parameters);
}

static void CarConfig_MigrateV6(const CarParametersV6 *old_parameters,
                                 CarParameters *new_parameters)
{
    CarConfig_SetDefaults(new_parameters);
    new_parameters->selected_task = old_parameters->selected_task;
    new_parameters->task_2_pid = old_parameters->task_2_pid;
    new_parameters->task_4_pid = old_parameters->task_4_pid;
    new_parameters->task_5_pid = old_parameters->task_5_pid;
    new_parameters->task_6_pid = old_parameters->task_6_pid;
    new_parameters->task_4_encoder_target_counts =
        old_parameters->task_4_encoder_target_counts;
    new_parameters->gyro_damping_x100 =
        old_parameters->gyro_damping_x100;
    if ((old_parameters->soft_start_duration_ms ==
         CAR_CONFIG_OLDER_SOFT_START_DEFAULT_MS) ||
        (old_parameters->soft_start_duration_ms ==
         CAR_CONFIG_PREVIOUS_SOFT_START_DEFAULT_MS) ||
        (old_parameters->soft_start_duration_ms ==
         CAR_CONFIG_LAST_SOFT_START_DEFAULT_MS))
    {
        new_parameters->soft_start_duration_ms =
            CAR_CONFIG_SOFT_START_DEFAULT_MS;
    }
    else
    {
        new_parameters->soft_start_duration_ms =
            old_parameters->soft_start_duration_ms;
    }
    (void)CarConfig_UpgradeBallTaskSpeedDefaults(new_parameters);
    CarConfig_Sanitize(new_parameters);
}

static uint8_t CarConfig_RecordValid(
    const CarConfigFlashRecord *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_FORMAT_VERSION) ||
        (record->payload_size != sizeof(CarParameters)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecord, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersValid(&record->parameters);
}

static uint8_t CarConfig_RecordV6Valid(
    const CarConfigFlashRecordV6 *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_PREVIOUS_VERSION) ||
        (record->payload_size != sizeof(CarParametersV6)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecordV6, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersV6Valid(&record->parameters);
}

static uint8_t CarConfig_RecordV5Valid(
    const CarConfigFlashRecordV5 *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_VERSION_5) ||
        (record->payload_size != sizeof(CarParametersV5)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecordV5, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersV5Valid(&record->parameters);
}

static uint8_t CarConfig_RecordV4Valid(
    const CarConfigFlashRecordV4 *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_VERSION_4) ||
        (record->payload_size != sizeof(CarParametersV4)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecordV4, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersV4Valid(&record->parameters);
}

static uint8_t CarConfig_RecordV3Valid(
    const CarConfigFlashRecordV3 *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_VERSION_3) ||
        (record->payload_size != sizeof(CarParametersV3)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecordV3, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersV3Valid(&record->parameters);
}

static uint8_t CarConfig_RecordV2Valid(
    const CarConfigFlashRecordV2 *record)
{
    uint32_t calculated_crc;

    if ((record->magic != CAR_CONFIG_MAGIC) ||
        (record->version != CAR_CONFIG_LEGACY_VERSION) ||
        (record->payload_size != sizeof(CarParametersV2)) ||
        (record->commit_marker != CAR_CONFIG_COMMIT_MARKER))
    {
        return 0U;
    }

    calculated_crc = CarConfig_Crc32(
        (const uint8_t *)record,
        (uint32_t)offsetof(CarConfigFlashRecordV2, crc32));
    if (calculated_crc != record->crc32)
    {
        return 0U;
    }

    return CarConfig_ParametersV2Valid(&record->parameters);
}

static uint8_t CarConfig_SequenceNewer(uint32_t first,
                                       uint32_t second)
{
    return (((int32_t)(first - second)) > 0) ? 1U : 0U;
}

uint8_t CarConfig_Init(void)
{
    const CarConfigFlashRecord *record_a;
    const CarConfigFlashRecord *record_b;
    const CarConfigFlashRecordV6 *record_a_v6;
    const CarConfigFlashRecordV6 *record_b_v6;
    const CarConfigFlashRecordV5 *record_a_v5;
    const CarConfigFlashRecordV5 *record_b_v5;
    const CarConfigFlashRecordV4 *record_a_v4;
    const CarConfigFlashRecordV4 *record_b_v4;
    const CarConfigFlashRecordV3 *record_a_v3;
    const CarConfigFlashRecordV3 *record_b_v3;
    const CarConfigFlashRecordV2 *record_a_v2;
    const CarConfigFlashRecordV2 *record_b_v2;
    const CarConfigFlashRecord *selected_record = 0;
    const CarConfigFlashRecordV6 *selected_record_v6 = 0;
    const CarConfigFlashRecordV5 *selected_record_v5 = 0;
    const CarConfigFlashRecordV4 *selected_record_v4 = 0;
    const CarConfigFlashRecordV3 *selected_record_v3 = 0;
    const CarConfigFlashRecordV2 *selected_record_v2 = 0;
    uint32_t sequence_a = 0U;
    uint32_t sequence_b = 0U;
    uint8_t valid_a;
    uint8_t valid_b;
    uint8_t valid_a_v6;
    uint8_t valid_b_v6;
    uint8_t valid_a_v5;
    uint8_t valid_b_v5;
    uint8_t valid_a_v4;
    uint8_t valid_b_v4;
    uint8_t valid_a_v3;
    uint8_t valid_b_v3;
    uint8_t valid_a_v2;
    uint8_t valid_b_v2;

    record_a =
        (const CarConfigFlashRecord *)CAR_CONFIG_FLASH_PAGE_A;
    record_b =
        (const CarConfigFlashRecord *)CAR_CONFIG_FLASH_PAGE_B;
    record_a_v6 =
        (const CarConfigFlashRecordV6 *)CAR_CONFIG_FLASH_PAGE_A;
    record_b_v6 =
        (const CarConfigFlashRecordV6 *)CAR_CONFIG_FLASH_PAGE_B;
    record_a_v5 =
        (const CarConfigFlashRecordV5 *)CAR_CONFIG_FLASH_PAGE_A;
    record_b_v5 =
        (const CarConfigFlashRecordV5 *)CAR_CONFIG_FLASH_PAGE_B;
    record_a_v4 =
        (const CarConfigFlashRecordV4 *)CAR_CONFIG_FLASH_PAGE_A;
    record_b_v4 =
        (const CarConfigFlashRecordV4 *)CAR_CONFIG_FLASH_PAGE_B;
    record_a_v3 =
        (const CarConfigFlashRecordV3 *)CAR_CONFIG_FLASH_PAGE_A;
    record_b_v3 =
        (const CarConfigFlashRecordV3 *)CAR_CONFIG_FLASH_PAGE_B;
    record_a_v2 =
        (const CarConfigFlashRecordV2 *)CAR_CONFIG_FLASH_PAGE_A;
    record_b_v2 =
        (const CarConfigFlashRecordV2 *)CAR_CONFIG_FLASH_PAGE_B;

    valid_a = CarConfig_RecordValid(record_a);
    valid_b = CarConfig_RecordValid(record_b);
    valid_a_v6 = CarConfig_RecordV6Valid(record_a_v6);
    valid_b_v6 = CarConfig_RecordV6Valid(record_b_v6);
    valid_a_v5 = CarConfig_RecordV5Valid(record_a_v5);
    valid_b_v5 = CarConfig_RecordV5Valid(record_b_v5);
    valid_a_v4 = CarConfig_RecordV4Valid(record_a_v4);
    valid_b_v4 = CarConfig_RecordV4Valid(record_b_v4);
    valid_a_v3 = CarConfig_RecordV3Valid(record_a_v3);
    valid_b_v3 = CarConfig_RecordV3Valid(record_b_v3);
    valid_a_v2 = CarConfig_RecordV2Valid(record_a_v2);
    valid_b_v2 = CarConfig_RecordV2Valid(record_b_v2);

    if (valid_a != 0U)
    {
        sequence_a = record_a->sequence;
    }
    else if (valid_a_v6 != 0U)
    {
        sequence_a = record_a_v6->sequence;
    }
    else if (valid_a_v5 != 0U)
    {
        sequence_a = record_a_v5->sequence;
    }
    else if (valid_a_v4 != 0U)
    {
        sequence_a = record_a_v4->sequence;
    }
    else if (valid_a_v3 != 0U)
    {
        sequence_a = record_a_v3->sequence;
    }
    else if (valid_a_v2 != 0U)
    {
        sequence_a = record_a_v2->sequence;
    }

    if (valid_b != 0U)
    {
        sequence_b = record_b->sequence;
    }
    else if (valid_b_v6 != 0U)
    {
        sequence_b = record_b_v6->sequence;
    }
    else if (valid_b_v5 != 0U)
    {
        sequence_b = record_b_v5->sequence;
    }
    else if (valid_b_v4 != 0U)
    {
        sequence_b = record_b_v4->sequence;
    }
    else if (valid_b_v3 != 0U)
    {
        sequence_b = record_b_v3->sequence;
    }
    else if (valid_b_v2 != 0U)
    {
        sequence_b = record_b_v2->sequence;
    }

    if (((valid_a != 0U) ||
         (valid_a_v6 != 0U) ||
         (valid_a_v5 != 0U) ||
         (valid_a_v4 != 0U) ||
         (valid_a_v3 != 0U) ||
         (valid_a_v2 != 0U)) &&
        ((valid_b != 0U) ||
         (valid_b_v6 != 0U) ||
         (valid_b_v5 != 0U) ||
         (valid_b_v4 != 0U) ||
         (valid_b_v3 != 0U) ||
         (valid_b_v2 != 0U)))
    {
        if (CarConfig_SequenceNewer(sequence_b, sequence_a) != 0U)
        {
            car_saved_page = CAR_CONFIG_FLASH_PAGE_B;
            if (valid_b != 0U)
            {
                selected_record = record_b;
            }
            else if (valid_b_v6 != 0U)
            {
                selected_record_v6 = record_b_v6;
            }
            else if (valid_b_v5 != 0U)
            {
                selected_record_v5 = record_b_v5;
            }
            else if (valid_b_v4 != 0U)
            {
                selected_record_v4 = record_b_v4;
            }
            else if (valid_b_v3 != 0U)
            {
                selected_record_v3 = record_b_v3;
            }
            else
            {
                selected_record_v2 = record_b_v2;
            }
        }
        else
        {
            car_saved_page = CAR_CONFIG_FLASH_PAGE_A;
            if (valid_a != 0U)
            {
                selected_record = record_a;
            }
            else if (valid_a_v6 != 0U)
            {
                selected_record_v6 = record_a_v6;
            }
            else if (valid_a_v5 != 0U)
            {
                selected_record_v5 = record_a_v5;
            }
            else if (valid_a_v4 != 0U)
            {
                selected_record_v4 = record_a_v4;
            }
            else if (valid_a_v3 != 0U)
            {
                selected_record_v3 = record_a_v3;
            }
            else
            {
                selected_record_v2 = record_a_v2;
            }
        }
    }
    else if ((valid_a != 0U) ||
              (valid_a_v6 != 0U) ||
              (valid_a_v5 != 0U) ||
              (valid_a_v4 != 0U) ||
              (valid_a_v3 != 0U) ||
             (valid_a_v2 != 0U))
    {
        car_saved_page = CAR_CONFIG_FLASH_PAGE_A;
        if (valid_a != 0U)
        {
            selected_record = record_a;
        }
        else if (valid_a_v6 != 0U)
        {
            selected_record_v6 = record_a_v6;
        }
        else if (valid_a_v5 != 0U)
        {
            selected_record_v5 = record_a_v5;
        }
        else if (valid_a_v4 != 0U)
        {
            selected_record_v4 = record_a_v4;
        }
        else if (valid_a_v3 != 0U)
        {
            selected_record_v3 = record_a_v3;
        }
        else
        {
            selected_record_v2 = record_a_v2;
        }
    }
    else if ((valid_b != 0U) ||
              (valid_b_v6 != 0U) ||
              (valid_b_v5 != 0U) ||
              (valid_b_v4 != 0U) ||
              (valid_b_v3 != 0U) ||
             (valid_b_v2 != 0U))
    {
        car_saved_page = CAR_CONFIG_FLASH_PAGE_B;
        if (valid_b != 0U)
        {
            selected_record = record_b;
        }
        else if (valid_b_v6 != 0U)
        {
            selected_record_v6 = record_b_v6;
        }
        else if (valid_b_v5 != 0U)
        {
            selected_record_v5 = record_b_v5;
        }
        else if (valid_b_v4 != 0U)
        {
            selected_record_v4 = record_b_v4;
        }
        else if (valid_b_v3 != 0U)
        {
            selected_record_v3 = record_b_v3;
        }
        else
        {
            selected_record_v2 = record_b_v2;
        }
    }

    if (selected_record != 0)
    {
        car_parameters = selected_record->parameters;
        car_saved_parameters = selected_record->parameters;
        car_saved_sequence = selected_record->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 0U;

        /*
         * The first V7 build shipped TASK 5 SLOW CNT as 18000 before a real
         * lap was measured. Upgrade only that untouched old default; preserve
         * every value that the operator has already calibrated manually.
         */
        if (car_parameters.task_5_encoder_slowdown_counts ==
            CAR_CONFIG_TASK5_OLD_SLOWDOWN_DEFAULT)
        {
            car_parameters.task_5_encoder_slowdown_counts =
                CAR_CONFIG_TASK5_SLOWDOWN_DEFAULT;
            car_needs_format_upgrade = 1U;
        }
        /*
         * Upgrade either untouched historical launch profile to the gentler
         * current default. Preserve every duration tuned to another value.
         */
        if ((car_parameters.soft_start_duration_ms ==
             CAR_CONFIG_OLDER_SOFT_START_DEFAULT_MS) ||
            (car_parameters.soft_start_duration_ms ==
             CAR_CONFIG_PREVIOUS_SOFT_START_DEFAULT_MS) ||
            (car_parameters.soft_start_duration_ms ==
             CAR_CONFIG_LAST_SOFT_START_DEFAULT_MS))
        {
            car_parameters.soft_start_duration_ms =
                CAR_CONFIG_SOFT_START_DEFAULT_MS;
            car_needs_format_upgrade = 1U;
        }
        if (CarConfig_UpgradeBallTaskSpeedDefaults(
                &car_parameters) != 0U)
        {
            car_needs_format_upgrade = 1U;
        }
        return 1U;
    }

    if (selected_record_v6 != 0)
    {
        CarConfig_MigrateV6(&selected_record_v6->parameters,
                            &car_parameters);
        car_saved_parameters = car_parameters;
        car_saved_sequence = selected_record_v6->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 1U;
        return 1U;
    }

    if (selected_record_v5 != 0)
    {
        CarConfig_MigrateV5(&selected_record_v5->parameters,
                            &car_parameters);
        car_saved_parameters = car_parameters;
        car_saved_sequence = selected_record_v5->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 1U;
        return 1U;
    }

    if (selected_record_v4 != 0)
    {
        CarConfig_MigrateV4(&selected_record_v4->parameters,
                            &car_parameters);
        car_saved_parameters = car_parameters;
        car_saved_sequence = selected_record_v4->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 1U;
        return 1U;
    }

    if (selected_record_v3 != 0)
    {
        CarConfig_MigrateV3(&selected_record_v3->parameters,
                            &car_parameters);
        car_saved_parameters = car_parameters;
        car_saved_sequence = selected_record_v3->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 1U;
        return 1U;
    }

    if (selected_record_v2 != 0)
    {
        CarConfig_MigrateV2(&selected_record_v2->parameters,
                            &car_parameters);
        car_saved_parameters = car_parameters;
        car_saved_sequence = selected_record_v2->sequence;
        car_has_saved_copy = 1U;
        car_needs_format_upgrade = 1U;
        return 1U;
    }

    CarConfig_SetDefaults(&car_parameters);
    car_saved_parameters = car_parameters;
    car_saved_sequence = 0U;
    car_saved_page = 0U;
    car_has_saved_copy = 0U;
    car_needs_format_upgrade = 0U;
    return 0U;
}

const CarParameters *CarConfig_Get(void)
{
    return &car_parameters;
}

const TaskPidParameters *CarConfig_GetSelectedPid(void)
{
    return CarConfig_GetTaskPid(
        &car_parameters,
        (uint8_t)car_parameters.selected_task);
}

void CarConfig_Apply(const CarParameters *parameters)
{
    if (parameters == 0)
    {
        return;
    }

    car_parameters = *parameters;
    CarConfig_Sanitize(&car_parameters);
}

void CarConfig_LoadDefaults(void)
{
    CarConfig_SetDefaults(&car_parameters);
}

uint8_t CarConfig_IsDirty(void)
{
    if (car_needs_format_upgrade != 0U)
    {
        return 1U;
    }

    return (memcmp(&car_parameters,
                   &car_saved_parameters,
                   sizeof(car_parameters)) != 0) ? 1U : 0U;
}

uint8_t CarConfig_HasSavedCopy(void)
{
    return car_has_saved_copy;
}

static CarConfigSaveResult CarConfig_WriteRecord(
    uint32_t page_address,
    const CarConfigFlashRecord *record)
{
    const uint16_t *halfwords;
    uint32_t address;
    uint32_t halfword_index;
    uint32_t body_halfword_count;
    uint32_t primask;
    FLASH_Status flash_status;
    CarConfigSaveResult result = CAR_CONFIG_SAVE_OK;

    halfwords = (const uint16_t *)record;
    body_halfword_count =
        (uint32_t)offsetof(CarConfigFlashRecord, commit_marker) / 2U;

    primask = __get_PRIMASK();
    __disable_irq();
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP |
                    FLASH_FLAG_PGERR |
                    FLASH_FLAG_WRPRTERR);

    flash_status = FLASH_ErasePage(page_address);
    if (flash_status != FLASH_COMPLETE)
    {
        result = CAR_CONFIG_SAVE_ERASE_ERROR;
    }

    address = page_address;
    for (halfword_index = 0U;
         (halfword_index < body_halfword_count) &&
         (result == CAR_CONFIG_SAVE_OK);
         ++halfword_index)
    {
        flash_status = FLASH_ProgramHalfWord(
            address,
            halfwords[halfword_index]);
        if (flash_status != FLASH_COMPLETE)
        {
            result = CAR_CONFIG_SAVE_WRITE_ERROR;
        }
        address += 2U;
    }

    /*
     * The marker is written last. A reset during erase/programming leaves
     * this page invalid, so the untouched alternate page remains usable.
     */
    if (result == CAR_CONFIG_SAVE_OK)
    {
        halfword_index = body_halfword_count;
        flash_status = FLASH_ProgramHalfWord(
            address,
            halfwords[halfword_index]);
        if (flash_status == FLASH_COMPLETE)
        {
            flash_status = FLASH_ProgramHalfWord(
                address + 2U,
                halfwords[halfword_index + 1U]);
        }
        if (flash_status != FLASH_COMPLETE)
        {
            result = CAR_CONFIG_SAVE_WRITE_ERROR;
        }
    }

    FLASH_Lock();
    if (primask == 0U)
    {
        __enable_irq();
    }
    return result;
}

CarConfigSaveResult CarConfig_Save(void)
{
    CarConfigFlashRecord record;
    uint32_t target_page;
    CarConfigSaveResult result;

    /*
     * Avoid consuming an erase cycle when the user selects SAVE again
     * without changing anything. A first-boot default still gets written.
     */
    if ((car_has_saved_copy != 0U) &&
        (CarConfig_IsDirty() == 0U))
    {
        return CAR_CONFIG_SAVE_OK;
    }

    memset(&record, 0xFF, sizeof(record));
    record.magic = CAR_CONFIG_MAGIC;
    record.version = CAR_CONFIG_FORMAT_VERSION;
    record.payload_size = sizeof(CarParameters);
    record.sequence = car_saved_sequence + 1U;
    record.parameters = car_parameters;
    CarConfig_Sanitize(&record.parameters);
    record.crc32 = CarConfig_Crc32(
        (const uint8_t *)&record,
        (uint32_t)offsetof(CarConfigFlashRecord, crc32));
    record.commit_marker = CAR_CONFIG_COMMIT_MARKER;

    target_page = (car_saved_page == CAR_CONFIG_FLASH_PAGE_A) ?
                  CAR_CONFIG_FLASH_PAGE_B :
                  CAR_CONFIG_FLASH_PAGE_A;

    result = CarConfig_WriteRecord(target_page, &record);
    if (result != CAR_CONFIG_SAVE_OK)
    {
        return result;
    }

    if (CarConfig_RecordValid(
            (const CarConfigFlashRecord *)target_page) == 0U)
    {
        return CAR_CONFIG_SAVE_VERIFY_ERROR;
    }

    car_parameters = record.parameters;
    car_saved_parameters = record.parameters;
    car_saved_sequence = record.sequence;
    car_saved_page = target_page;
    car_has_saved_copy = 1U;
    car_needs_format_upgrade = 0U;
    return CAR_CONFIG_SAVE_OK;
}
