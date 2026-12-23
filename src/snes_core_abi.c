/* Firmware dropped the draw_error_screen trampoline from the shared SDK
 * bridge; this core still uses it for load-time error screens. */
#ifndef HOST_BUILD
#include "gw_core_bridge.h"

void core_draw_error_screen(const char *main_line, const char *line_1, const char *line_2)
{
    gw_firmware_abi()->draw_error_screen(main_line, line_1, line_2);
}
#endif
