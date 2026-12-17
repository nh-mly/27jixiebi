/* POSIX port enumeration. */
#include "ports.h"

#include <glob.h>
#include <stdio.h>

static int add_pattern(const char *pattern, int count)
{
    glob_t matches;
    int rc = glob(pattern, 0, NULL, &matches);

    if (rc == 0) {
        for (size_t i = 0; i < matches.gl_pathc; ++i) {
            printf("  %s\n", matches.gl_pathv[i]);
            ++count;
        }
    }
    globfree(&matches);
    return count;
}

int ports_list(void)
{
    int count = 0;

    count = add_pattern("/dev/ttyUSB*", count);
    count = add_pattern("/dev/ttyACM*", count);
    count = add_pattern("/dev/ttyAMA*", count);
    count = add_pattern("/dev/ttyCH343USB*", count);

    if (count == 0) {
        printf("  (no USB serial port found)\n");
        printf("  check the cable and run: lsusb; dmesg | tail\n");
    }
    return count;
}
