#include "../balance/firmware/command.c"

int main(void)
{
    Command c = {0};
    command_received(&c, 900, -4000);
    if (c.target_mm_s != 750 || c.turn_target != -3000) return 1;
    for (int i = 0; i < 39; ++i) command_tick(&c);
    if (c.ramped_mm_s != 195) return 2;
    command_tick(&c);
    if (c.ramped_mm_s != 0 || c.turn_target != 0) return 3;
    command_received(&c, -80, 0);
    command_tick(&c);
    if (c.ramped_mm_s != -80) return 4;
    command_received(&c, 100, 0);
    command_tick(&c);
    if (c.ramped_mm_s != 0) return 5;
    command_tick(&c);
    return c.ramped_mm_s == 5 ? 0 : 6;
}
