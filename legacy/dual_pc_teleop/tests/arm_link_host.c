/* Desktop-only test harness. The board builds arm_link.c alone. */
#include "arm_link.h"

#include <inttypes.h>
#include <stdio.h>

int main(void)
{
    arm_link_t link;
    if (!arm_link_init(&link, 1, 0x10)) {
        return 1;
    }
    char event;
    uint32_t now;
    while (scanf(" %c %" SCNu32, &event, &now) == 2) {
        unsigned mask, fault;
        if (event == 'B') {
            if (scanf("%u", &mask) != 1) {
                return 2;
            }
            printf("%d\n", arm_link_init(&link, now, (uint8_t)mask));
        } else if (event == 'T') {
            const float test[ARM_LINK_AXES] = {0.125f, -0.25f, 0.375f, -0.5f, 0.625f, -0.75f};
            uint8_t frame[ARM_LINK_FRAME_SIZE];
            arm_link_feedback(&link, now, test, 0x3f, 0, frame);
            for (size_t i = 0; i < sizeof(frame); ++i) printf("%02x", (unsigned)frame[i]);
            puts("");
        } else if (event == 'F') {
            float actual[ARM_LINK_AXES] = {0};
            uint8_t frame[ARM_LINK_FRAME_SIZE];
            if (scanf("%u %u %f", &mask, &fault, &actual[4]) != 3) {
                return 3;
            }
            arm_link_feedback(&link, now, actual, (uint8_t)mask, (uint8_t)fault, frame);
            for (size_t i = 0; i < sizeof(frame); ++i) {
                printf("%02x", (unsigned)frame[i]);
            }
            puts("");
        } else if (event == 'R') {
            uint8_t chunk[512];
            unsigned count;
            if (scanf("%u", &count) != 1 || count > sizeof(chunk)) {
                return 4;
            }
            for (unsigned i = 0; i < count; ++i) {
                if (scanf("%2hhx", &chunk[i]) != 1) {
                    return 5;
                }
            }
            arm_link_feed(&link, chunk, count, now);
            puts("OK");
        } else if (event == 'P') {
            arm_link_target_t out;
            bool valid = arm_link_poll(&link, now, &out);
            printf("%d %u %" PRIu32 " %.9g\n", valid, (unsigned)out.mask, out.sequence, out.target_rad[4]);
        } else {
            return 6;
        }
        fflush(stdout);
    }
    return 0;
}
