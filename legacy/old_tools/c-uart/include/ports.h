/*
 * Enumerate candidate serial ports.
 *
 * POSIX: scan the usual USB serial device nodes under /dev.
 * Windows: read HKEY_LOCAL_MACHINE\HARDWARE\DEVICEMAP\SERIALCOMM.
 *
 * The list is informational only: a port may still be unusable because of
 * permissions, or because it is not the device you think it is.
 */
#ifndef PORTS_H
#define PORTS_H

/* Print one line per candidate port. Returns the number found. */
int ports_list(void);

#endif /* PORTS_H */
