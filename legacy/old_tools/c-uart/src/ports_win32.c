/* Windows port enumeration via the SERIALCOMM device map. */
#include "ports.h"

#include <windows.h>

#include <stdio.h>

int ports_list(void)
{
    HKEY key;
    int count = 0;

    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0,
                      KEY_READ, &key) != ERROR_SUCCESS) {
        printf("  (no serial port registered)\n");
        return 0;
    }

    for (;;) {
        char value_name[256];
        char port_name[256];
        DWORD name_len = (DWORD)sizeof(value_name);
        DWORD data_len = (DWORD)sizeof(port_name);
        DWORD type = 0;
        LONG rc;

        rc = RegEnumValueA(key, (DWORD)count, value_name, &name_len, NULL, &type,
                           (BYTE *)port_name, &data_len);
        if (rc != ERROR_SUCCESS) {
            break;
        }
        printf("  %-10s (%s)\n", port_name, value_name);
        ++count;
    }

    RegCloseKey(key);

    if (count == 0) {
        printf("  (no serial port registered)\n");
    }
    return count;
}
