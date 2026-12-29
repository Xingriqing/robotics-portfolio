/* Extracted ramp and portable ROS-mode adapter. No HAL or motor driver. */
#include <stdint.h>

#define ROS_COMMAND_TIMEOUT_TICKS 40
#define ROS_LINEAR_ACCEL_STEP_MM_S 5.0f
#define ROS_LINEAR_SPEED_LIMIT_MM_S 750.0f
#define ROS_MAX_TURN_TARGET 3000.0f

typedef struct {
    float target_mm_s, ramped_mm_s, turn_target;
    uint8_t ticks;
} Command;

static float Ros_Accel_Ramp_Float(float current, float target, float step)
{
	if(target > 0)
	{
		if(current < 0) return 0;
		if(target > current + step) return current + step;
		return target;
	}
	if(target < 0)
	{
		return target;
	}
	return target;
}


static float clamp(float v, float limit)
{
    return v > limit ? limit : (v < -limit ? -limit : v);
}

/* Call after frame validation and conversion to controller units. */
void command_received(Command *c, float speed_mm_s, float turn_target)
{
    c->target_mm_s = clamp(speed_mm_s, ROS_LINEAR_SPEED_LIMIT_MM_S);
    c->turn_target = clamp(turn_target, ROS_MAX_TURN_TARGET);
    c->ticks = 0;
}

/* Call once per ROS-mode control tick, with serialized access to c. */
void command_tick(Command *c)
{
    if (++c->ticks >= ROS_COMMAND_TIMEOUT_TICKS) {
        c->ticks = 0;
        c->target_mm_s = 0;
        c->turn_target = 0;
    }
    c->ramped_mm_s = Ros_Accel_Ramp_Float(c->ramped_mm_s, c->target_mm_s,
                                         ROS_LINEAR_ACCEL_STEP_MM_S);
}
