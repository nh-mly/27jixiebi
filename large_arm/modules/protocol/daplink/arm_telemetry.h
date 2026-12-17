#ifndef ARM_TELEMETRY_H
#define ARM_TELEMETRY_H

#include <stdint.h>

/* Read-only joint-angle telemetry over UART7 (115200 8N1, PE7/PE8).
 * Sends AL feedback frames to the wireless DAP; never accepts motion targets. */

void ArmTelemetryInit(void);

/* Call at 100 Hz from the control task. Frames are limited to 20 Hz and sent
 * with HAL_UART_Transmit_IT so the control loop is not blocked. */
void ArmTelemetryPoll(uint32_t now_ms, const float actual_rad[6],
                      uint8_t valid_mask, uint8_t fault_code);

#endif /* ARM_TELEMETRY_H */
