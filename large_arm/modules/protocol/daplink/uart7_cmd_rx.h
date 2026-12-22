#ifndef UART7_CMD_RX_H
#define UART7_CMD_RX_H

#include <stdint.h>

/* UART7 (115200 8N1, PE7/PE8): validated 0x0302 motion and 0x0303 payload requests.
 * Parsing only caches requests; manipulator.c decides whether to apply them. */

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
uint8_t Uart7PayloadTake(uint8_t *seq, float values[6], uint8_t buttons[6]);
void Uart7PayloadReply(uint8_t seq, const float values[6], const uint8_t buttons[6]);
uint8_t Uart7PayloadTransmit(void);

#endif /* UART7_CMD_RX_H */
