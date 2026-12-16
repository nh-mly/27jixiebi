/* POSIX (Linux/macOS) serial backend using termios. */
#include "serial_port.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

static char last_error[256];

static void set_error(const char *what, const char *detail)
{
    if (detail && detail[0]) {
        snprintf(last_error, sizeof(last_error), "%s: %s", what, detail);
    } else {
        snprintf(last_error, sizeof(last_error), "%s", what);
    }
}

const char *serial_last_error(void)
{
    return last_error;
}

static int baud_to_speed(int baud, speed_t *out)
{
    switch (baud) {
    case 9600:    *out = B9600;    return 0;
    case 19200:   *out = B19200;   return 0;
    case 38400:   *out = B38400;   return 0;
    case 57600:   *out = B57600;   return 0;
    case 115200:  *out = B115200;  return 0;
    case 230400:  *out = B230400;  return 0;
#ifdef B460800
    case 460800:  *out = B460800;  return 0;
#endif
#ifdef B921600
    case 921600:  *out = B921600;  return 0;
#endif
    default:      return -1;
    }
}

int serial_open(serial_port *port, const char *path, int baud)
{
    speed_t speed;
    struct termios tio;
    int fd;

    port->fd = -1;
    port->handle = NULL;

    if (baud_to_speed(baud, &speed) != 0) {
        set_error("unsupported baud rate", NULL);
        return -3;
    }

    fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        set_error("open", strerror(errno));
        return -1;
    }

    memset(&tio, 0, sizeof(tio));
    if (tcgetattr(fd, &tio) != 0) {
        set_error("tcgetattr", strerror(errno));
        close(fd);
        return -2;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(tcflag_t)(CSTOPB | PARENB);
#ifdef CRTSCTS
    tio.c_cflag &= ~(tcflag_t)CRTSCTS;
#endif
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    if (cfsetispeed(&tio, speed) != 0 || cfsetospeed(&tio, speed) != 0) {
        set_error("cfset[ios]speed", strerror(errno));
        close(fd);
        return -2;
    }
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        set_error("tcsetattr", strerror(errno));
        close(fd);
        return -2;
    }

    tcflush(fd, TCIFLUSH);
    port->fd = fd;
    last_error[0] = '\0';
    return 0;
}

int serial_read(serial_port *port, uint8_t *buf, size_t cap, int timeout_ms)
{
    fd_set readfds;
    struct timeval tv;
    int ready;
    ssize_t n;

    if (port->fd < 0) {
        return -1;
    }

    FD_ZERO(&readfds);
    FD_SET(port->fd, &readfds);
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    ready = select(port->fd + 1, &readfds, NULL, NULL, &tv);
    if (ready < 0) {
        if (errno == EINTR) {
            return 0;
        }
        set_error("select", strerror(errno));
        return -1;
    }
    if (ready == 0) {
        return 0;
    }

    n = read(port->fd, buf, cap);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
            return 0;
        }
        set_error("read", strerror(errno));
        return -1;
    }
    return (int)n;
}

void serial_close(serial_port *port)
{
    if (port->fd >= 0) {
        close(port->fd);
        port->fd = -1;
    }
}
