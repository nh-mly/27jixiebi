/* Windows serial backend using the Win32 communication API. */
#include "serial_port.h"

#include <windows.h>

#include <stdio.h>
#include <string.h>

static char last_error[256];

static void set_error(const char *what, DWORD code)
{
    if (code != 0) {
        snprintf(last_error, sizeof(last_error), "%s (Win32 error %lu)", what,
                 (unsigned long)code);
    } else {
        snprintf(last_error, sizeof(last_error), "%s", what);
    }
}

const char *serial_last_error(void)
{
    return last_error;
}

int serial_open(serial_port *port, const char *path, int baud)
{
    char full[512];
    DCB dcb;
    COMMTIMEOUTS timeouts;
    HANDLE handle;

    port->fd = -1;
    port->handle = NULL;
    last_error[0] = '\0';

    /* "COM3" must become "\\.\COM3" to reach ports above COM9 and to avoid
     * the legacy PATH search. Paths already carrying the prefix pass through.
     */
    if (strncmp(path, "\\\\.\\", 4) == 0 || strncmp(path, "//./", 4) == 0) {
        snprintf(full, sizeof(full), "%s", path);
    } else {
        snprintf(full, sizeof(full), "\\\\.\\%s", path);
    }

    handle = CreateFileA(full, GENERIC_READ | GENERIC_WRITE, 0, NULL,
                         OPEN_EXISTING, 0, NULL);
    if (handle == INVALID_HANDLE_VALUE) {
        set_error("CreateFile", GetLastError());
        return -1;
    }

    SetupComm(handle, 4096, 4096);
    PurgeComm(handle, PURGE_RXCLEAR | PURGE_TXCLEAR);

    memset(&dcb, 0, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(handle, &dcb)) {
        set_error("GetCommState", GetLastError());
        CloseHandle(handle);
        return -2;
    }

    dcb.BaudRate = (DWORD)baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;

    if (!SetCommState(handle, &dcb)) {
        set_error("SetCommState", GetLastError());
        CloseHandle(handle);
        return -2;
    }

    /* Return as soon as any byte is available; otherwise wait timeout_ms. */
    memset(&timeouts, 0, sizeof(timeouts));
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
    timeouts.ReadTotalTimeoutConstant = 200;
    if (!SetCommTimeouts(handle, &timeouts)) {
        set_error("SetCommTimeouts", GetLastError());
        CloseHandle(handle);
        return -2;
    }

    port->handle = handle;
    return 0;
}

int serial_read(serial_port *port, uint8_t *buf, size_t cap, int timeout_ms)
{
    COMMTIMEOUTS timeouts;
    DWORD got = 0;
    HANDLE handle = (HANDLE)port->handle;

    if (handle == NULL) {
        return -1;
    }

    /* Keep the blocking time in step with the caller's request. */
    memset(&timeouts, 0, sizeof(timeouts));
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
    timeouts.ReadTotalTimeoutConstant = (DWORD)(timeout_ms > 0 ? timeout_ms : 1);
    SetCommTimeouts(handle, &timeouts);

    if (!ReadFile(handle, buf, (DWORD)cap, &got, NULL)) {
        set_error("ReadFile", GetLastError());
        return -1;
    }
    return (int)got;
}

void serial_close(serial_port *port)
{
    if (port->handle != NULL) {
        CloseHandle((HANDLE)port->handle);
        port->handle = NULL;
    }
}
