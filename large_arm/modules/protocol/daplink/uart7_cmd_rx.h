#ifndef UART7_CMD_RX_H
#define UART7_CMD_RX_H

#include <stdint.h>

/* Receive-only 0x0302 frame monitor on UART7 (115200 8N1, PE7/PE8).
 * It validates length/CRC8/CRC16/cmd_id and records the latest payload,
 * but never feeds commands to the manipulator control loop. */

extern volatile uint32_t g_u7_cmd_rx_bytes;
extern volatile uint32_t g_u7_cmd_valid_count;
extern volatile uint32_t g_u7_cmd_crc_error_count;
extern volatile uint32_t g_u7_cmd_length_error_count;
extern volatile uint32_t g_u7_cmd_id_error_count;
extern volatile uint32_t g_u7_cmd_last_seq;
extern volatile uint32_t g_u7_cmd_last_rx_ms;
extern volatile float g_u7_cmd_last_joint[6];
extern volatile uint8_t g_u7_cmd_last_button[6];

void Uart7CmdRxInit(void);
void Uart7CmdRxService(void);

/* Returns 1 once for every newly received valid frame (used for serial ACK). */
uint8_t Uart7CmdRxTakeAck(uint32_t *seq, uint32_t *count);

#endif /* UART7_CMD_RX_H */
