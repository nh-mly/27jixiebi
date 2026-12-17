/*
 * gravity-cli - feed encoder angles on stdin, get the firmware's gravity
 * compensation torques on stdout.
 *
 * Input : one line, six floats, encoder angles in radians
 *         (exactly the value the firmware reads from motor[i].para.pos).
 * Output: one line, six torques in N.m, printed with 6 decimals.
 *
 * The model itself is not reimplemented here: it is the firmware's own
 * gravity_comp.c / gravity_math.c / gravity_identified.c, linked in unchanged.
 */
#include <stdio.h>

#include "gravity_config.h"

int main(void)
{
    char line[512];

    while (fgets(line, sizeof(line), stdin) != NULL) {
        float encoder[ROBOT_DOF];
        float torque[ROBOT_DOF];

        if (sscanf(line, "%f %f %f %f %f %f",
                   &encoder[0], &encoder[1], &encoder[2],
                   &encoder[3], &encoder[4], &encoder[5]) != ROBOT_DOF) {
            continue; /* skip comments, headers, blank lines */
        }

        GravityComp_Calculate(encoder, torque);

        for (int i = 0; i < ROBOT_DOF; ++i) {
            printf("%s%.6f", i ? " " : "", torque[i]);
        }
        putchar('\n');
        fflush(stdout);
    }
    return 0;
}
