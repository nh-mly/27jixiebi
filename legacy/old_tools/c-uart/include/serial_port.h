/*
 * Minimal blocking-with-timeout serial port abstraction.
 *
 * POSIX implementation: src/serial_posix.c  (termios)
 * Windows implementation: src/serial_win32.c (Win32 comm API)
 *
 * Only 8N1 is used: the CtrBoard UART5 link is 115200 8N1.
 */
#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    void *handle; /* Win32 HANDLE */
    int fd;       /* POSIX file descriptor, -1 when unused */
} serial_port;

/*
 * Returns 0 on success, negative on failure.
 *    -1 cannot open the device
 *    -2 cannot configure it
 *    -3 unsupported baud rate
 */
int serial_open(serial_port *port, const char *path, int baud);

/*
 * Wait up to timeout_ms for data.
 * Returns the number of bytes read (> 0), 0 on timeout, negative on error.
 */
int serial_read(serial_port *port, uint8_t *buf, size_t cap, int timeout_ms);

void serial_close(serial_port *port);

const char *serial_last_error(void);

#endif /* SERIAL_PORT_H */
