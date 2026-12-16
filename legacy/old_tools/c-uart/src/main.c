/*
 * arm-sim - read one motor's angle from the CtrBoard UART telemetry stream.
 *
 * This is the first stage of the PC-side framework:
 *   - open a serial port (or replay a captured binary file)
 *   - find frames, verify CRC8/CRC16
 *   - print motor[N] angle in rad and deg, plus the other axes for context
 *
 * No control commands are ever sent: this tool is read-only.
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "frames.h"
#include "ports.h"
#include "serial_port.h"

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <windows.h>
static double now_seconds(void)
{
    LARGE_INTEGER freq;
    LARGE_INTEGER counter;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&counter);
    return (double)counter.QuadPart / (double)freq.QuadPart;
}
#else
#include <time.h>
static double now_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}
#endif

#define ACC_CAP 8192

static volatile sig_atomic_t g_stop = 0;

static void on_sigint(int sig)
{
    (void)sig;
    g_stop = 1;
}

typedef struct {
    int frames_total;
    int frames[3];
    long bytes;
    long resync_drops;
} stats_t;

static void usage(void)
{
    printf(
        "arm-sim - read motor angles from CtrBoard UART frames (read-only)\n"
        "\n"
        "Usage:\n"
        "  arm-sim --port DEVICE [options]\n"
        "  arm-sim --replay FILE [options]\n"
        "\n"
        "  --port DEVICE       serial device: /dev/ttyUSB0 (Linux) or COM3 (Windows)\n"
        "  --list              show candidate serial ports and exit\n"
        "  --baud N            baud rate (default 115200)\n"
        "  --motor N           which axis to highlight, 0..5 (default 0)\n"
        "  --replay FILE       parse a captured byte stream instead of a serial port\n"
        "  --stdin             read the byte stream from standard input (pipe mode)\n"
        "  --record FILE       save every received byte to FILE\n"
        "  --csv FILE          write one row per parsed frame to FILE\n"
        "  --raw               hex dump incoming bytes, do not parse\n"
        "  --once              exit after the first valid frame\n"
        "  --timeout SEC       exit with code 2 if no frame arrives within SEC\n"
        "  --help              show this text\n"
        "\n"
        "Frames understood:\n"
        "  58B  A5 5A | seq | tick | q[6] | tau[6] | CRC16   gravity capture mode\n"
        "  39B  A5 | len | seq | CRC8 | cmd 0x0302 | 6x float | CRC16  angle mode\n"
        "   8B  A5 5A | torque | CRC16   J0 feedback\n"
        "\n"
        "Examples:\n"
        "  arm-sim --port /dev/ttyUSB0 --baud 115200 --motor 0\n"
        "  arm-sim --port COM3 --raw\n"
        "  arm-sim --replay tests/sample_frames.bin --motor 0\n"
        "  socat /dev/ttyUSB0 - | arm-sim --stdin --motor 0\n");
}

static int parse_int(const char *text, int *out)
{
    char *end = NULL;
    long value;

    errno = 0;
    value = strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0') {
        return -1;
    }
    *out = (int)value;
    return 0;
}

static int kind_index(frame_kind_t kind)
{
    switch (kind) {
    case FRAME_ANGLE_0302:
        return 0;
    case FRAME_GRAVITY_CAPTURE:
        return 1;
    case FRAME_J0_TORQUE:
        return 2;
    default:
        return 0;
    }
}

static void print_frame(const frame_t *frame, int motor, double t, int index)
{
    const double rad = 3.14159265358979323846;

    if (frame->kind == FRAME_GRAVITY_CAPTURE) {
        printf("#%-6d %7.3fs %-7s seq=%-5u tick=%-8u "
               "motor[%d] q=%+.5f rad (%+.2f deg) | tau_meas=%+.3f",
               index, t, frame_kind_name(frame->kind), (unsigned)frame->seq,
               (unsigned)frame->tick_ms, motor, frame->value[motor],
               frame->value[motor] * 180.0 / rad, frame->aux[motor]);
        printf(" | q=[");
        for (int i = 0; i < 6; ++i) {
            printf("%s%+.4f", i ? " " : "", frame->value[i]);
        }
        printf("] tau=[");
        for (int i = 0; i < 6; ++i) {
            printf("%s%+.3f", i ? " " : "", frame->aux[i]);
        }
        printf("]\n");
        return;
    }

    if (frame->kind == FRAME_ANGLE_0302) {
        printf("#%-6d %7.3fs %-7s seq=%-5u "
               "motor[%d] enc=%+.5f rad (%+.2f deg) | enc=[",
               index, t, frame_kind_name(frame->kind), (unsigned)frame->seq,
               motor, frame->value[motor], frame->value[motor] * 180.0 / rad);
        for (int i = 0; i < 6; ++i) {
            printf("%s%+.4f", i ? " " : "", frame->value[i]);
        }
        printf("]\n");
        return;
    }

    printf("#%-6d %7.3fs %-7s torque=%+.4f N.m\n", index, t,
           frame_kind_name(frame->kind), frame->value[0]);
}

static void write_csv_row(FILE *csv, const frame_t *frame, double t)
{
    if (csv == NULL) {
        return;
    }
    fprintf(csv, "%.6f,%s,%u,%u", t, frame_kind_name(frame->kind),
            (unsigned)frame->seq, (unsigned)frame->tick_ms);
    for (int i = 0; i < 6; ++i) {
        fprintf(csv, ",%.6f", frame->value[i]);
    }
    for (int i = 0; i < 6; ++i) {
        fprintf(csv, ",%.6f", frame->aux[i]);
    }
    fputc('\n', csv);
}

static void drain_buffer(uint8_t *acc, size_t *acc_len, int motor, double start,
                         FILE *csv, stats_t *stats, int *frame_index, int once)
{
    while (*acc_len > 0) {
        frame_t frame;
        int r = frame_try_parse(acc, *acc_len, &frame);

        if (r == 0) {
            break; /* need more bytes */
        }
        if (r < 0) {
            memmove(acc, acc + 1, *acc_len - 1);
            --*acc_len;
            ++stats->resync_drops;
            continue;
        }

        ++*frame_index;
        ++stats->frames_total;
        ++stats->frames[kind_index(frame.kind)];
        print_frame(&frame, motor, now_seconds() - start, *frame_index);
        write_csv_row(csv, &frame, now_seconds() - start);

        if (frame.size < *acc_len) {
            memmove(acc, acc + frame.size, *acc_len - frame.size);
        }
        *acc_len -= frame.size;

        if (once) {
            g_stop = 1;
            return;
        }
    }
}

static void hexdump(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        printf("%02X%s", data[i], ((i % 16) == 15) ? "\n" : " ");
    }
    if ((len % 16) != 0) {
        printf("\n");
    }
}

static void print_summary(const stats_t *stats, double start, int include_rate)
{
    double elapsed = now_seconds() - start;
    double rate = elapsed > 0.0 ? (double)stats->frames_total / elapsed : 0.0;

    printf("\n--- summary ---\n");
    printf("bytes=%ld frames=%d (0x0302=%d capture=%d j0=%d) resync_drops=%ld\n",
           stats->bytes, stats->frames_total, stats->frames[0], stats->frames[1],
           stats->frames[2], stats->resync_drops);
    if (include_rate) {
        printf("duration=%.2fs rate=%.1f frames/s\n", elapsed, rate);
    } else {
        printf("duration=%.2fs (replay, rate not reported)\n", elapsed);
    }
    if (stats->frames_total == 0) {
        printf("no valid frame received: check port name, baud rate and firmware mode\n");
    }
}

int main(int argc, char **argv)
{
    const char *port_path = NULL;
    const char *replay_path = NULL;
    int stdin_mode = 0;
    const char *record_path = NULL;
    const char *csv_path = NULL;
    int baud = 115200;
    int motor = 0;
    int raw = 0;
    int once = 0;
    int timeout_s = 0;
    int frame_index = 0;

    stats_t stats;
    uint8_t *acc = NULL;
    size_t acc_len = 0;
    FILE *csv = NULL;
    FILE *record = NULL;
    double start;
    double last_frame_time;

    memset(&stats, 0, sizeof(stats));

    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
            usage();
            return 0;
        } else if (strcmp(arg, "--port") == 0 && i + 1 < argc) {
            port_path = argv[++i];
        } else if (strcmp(arg, "--replay") == 0 && i + 1 < argc) {
            replay_path = argv[++i];
        } else if (strcmp(arg, "--record") == 0 && i + 1 < argc) {
            record_path = argv[++i];
        } else if (strcmp(arg, "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (strcmp(arg, "--baud") == 0 && i + 1 < argc) {
            if (parse_int(argv[++i], &baud) != 0) {
                fprintf(stderr, "invalid --baud value\n");
                return 1;
            }
        } else if (strcmp(arg, "--motor") == 0 && i + 1 < argc) {
            if (parse_int(argv[++i], &motor) != 0 || motor < 0 || motor > 5) {
                fprintf(stderr, "--motor must be 0..5\n");
                return 1;
            }
        } else if (strcmp(arg, "--timeout") == 0 && i + 1 < argc) {
            if (parse_int(argv[++i], &timeout_s) != 0 || timeout_s < 0) {
                fprintf(stderr, "invalid --timeout value\n");
                return 1;
            }
        } else if (strcmp(arg, "--list") == 0) {
            printf("candidate serial ports:\n");
            ports_list();
            return 0;
        } else if (strcmp(arg, "--stdin") == 0) {
            stdin_mode = 1;
        } else if (strcmp(arg, "--raw") == 0) {
            raw = 1;
        } else if (strcmp(arg, "--once") == 0) {
            once = 1;
        } else {
            fprintf(stderr, "unknown argument: %s\n", arg);
            usage();
            return 1;
        }
    }

    if ((port_path != NULL) + (replay_path != NULL) + stdin_mode != 1) {
        fprintf(stderr, "use exactly one of --port, --replay or --stdin\n");
        usage();
        return 1;
    }

    acc = (uint8_t *)malloc(ACC_CAP);
    if (acc == NULL) {
        fprintf(stderr, "out of memory\n");
        return 1;
    }

    if (csv_path != NULL) {
        csv = fopen(csv_path, "w");
        if (csv == NULL) {
            fprintf(stderr, "cannot open --csv file: %s\n", csv_path);
            free(acc);
            return 1;
        }
        fprintf(csv, "time_s,kind,seq,tick_ms,v0,v1,v2,v3,v4,v5,a0,a1,a2,a3,a4,a5\n");
    }
    if (record_path != NULL) {
        record = fopen(record_path, "wb");
        if (record == NULL) {
            fprintf(stderr, "cannot open --record file: %s\n", record_path);
            if (csv != NULL) {
                fclose(csv);
            }
            free(acc);
            return 1;
        }
    }

    signal(SIGINT, on_sigint);
    start = now_seconds();
    last_frame_time = start;

    if (replay_path != NULL) {
        FILE *in = fopen(replay_path, "rb");
        long size;

        if (in == NULL) {
            fprintf(stderr, "cannot open replay file: %s\n", replay_path);
            goto cleanup;
        }
        if (fseek(in, 0, SEEK_END) != 0 || (size = ftell(in)) < 0 ||
            fseek(in, 0, SEEK_SET) != 0) {
            fprintf(stderr, "cannot size replay file\n");
            fclose(in);
            goto cleanup;
        }
        if ((unsigned long)size > (unsigned long)ACC_CAP) {
            fprintf(stderr, "replay file larger than %d bytes is not supported\n",
                    ACC_CAP);
            fclose(in);
            goto cleanup;
        }
        acc_len = fread(acc, 1, ACC_CAP, in);
        fclose(in);
        stats.bytes = (long)acc_len;
        if (raw) {
            hexdump(acc, acc_len);
            print_summary(&stats, start, 0);
            fflush(stdout);
            goto cleanup;
        }
        drain_buffer(acc, &acc_len, motor, start, csv, &stats, &frame_index, once);
        if (acc_len > 0 && stats.frames_total > 0 && !once && !g_stop) {
            printf("\nnote: %u trailing byte(s) did not form a complete frame\n",
                   (unsigned)acc_len);
        }
        print_summary(&stats, start, 0);
        fflush(stdout);
        goto cleanup;
    }

    if (stdin_mode) {
        uint8_t chunk[1024];
        size_t n;

#ifdef _WIN32
        _setmode(_fileno(stdin), _O_BINARY);
#endif
        while (!g_stop && (n = fread(chunk, 1, sizeof(chunk), stdin)) > 0) {
            stats.bytes += (long)n;
            if (record != NULL) {
                fwrite(chunk, 1, n, record);
            }
            if (raw) {
                hexdump(chunk, n);
                continue;
            }
            if (acc_len + n > ACC_CAP) {
                fprintf(stderr, "parser buffer overflow, dropping data\n");
                acc_len = 0;
            }
            memcpy(acc + acc_len, chunk, n);
            acc_len += n;
            drain_buffer(acc, &acc_len, motor, start, csv, &stats, &frame_index, once);
            fflush(stdout);
        }
        if (acc_len > 0 && stats.frames_total > 0 && !once && !g_stop) {
            printf("\nnote: %u trailing byte(s) did not form a complete frame\n",
                   (unsigned)acc_len);
        }
        if (!raw) {
            print_summary(&stats, start, 1);
        }
        fflush(stdout);
        goto cleanup;
    }

    {
        serial_port port;
        int rc = serial_open(&port, port_path, baud);

        if (rc != 0) {
            fprintf(stderr, "cannot open %s: %s\n", port_path, serial_last_error());
            fprintf(stderr, "candidate ports on this machine:\n");
            ports_list();
            goto cleanup;
        }
        printf("listening on %s @ %d 8N1, highlight motor[%d] (Ctrl+C to stop)\n",
               port_path, baud, motor);
        fflush(stdout);

        while (!g_stop) {
            uint8_t chunk[1024];
            int n;

            if (raw) {
                n = serial_read(&port, chunk, sizeof(chunk), 200);
                if (n > 0) {
                    stats.bytes += n;
                    if (record != NULL) {
                        fwrite(chunk, 1, (size_t)n, record);
                    }
                    for (int i = 0; i < n; ++i) {
                        printf("%02X%s", chunk[i], ((i % 16) == 15) ? "\n" : " ");
                    }
                    if ((n % 16) != 0) {
                        printf("\n");
                    }
                    fflush(stdout);
                } else if (n < 0) {
                    fprintf(stderr, "serial read error: %s\n", serial_last_error());
                    break;
                }
                continue;
            }

            n = serial_read(&port, chunk, sizeof(chunk), 200);
            if (n < 0) {
                fprintf(stderr, "serial read error: %s\n", serial_last_error());
                break;
            }
            if (n == 0) {
                if (timeout_s > 0 &&
                    (now_seconds() - last_frame_time) > (double)timeout_s) {
                    fprintf(stderr, "\nno frame within %d s, giving up\n", timeout_s);
                    serial_close(&port);
                    print_summary(&stats, start, 1);
                    fflush(stdout);
                    if (csv != NULL) {
                        fclose(csv);
                    }
                    if (record != NULL) {
                        fclose(record);
                    }
                    free(acc);
                    return 2;
                }
                continue;
            }

            stats.bytes += n;
            if (record != NULL) {
                fwrite(chunk, 1, (size_t)n, record);
            }
            if (acc_len + (size_t)n > ACC_CAP) {
                fprintf(stderr, "parser buffer overflow, dropping data\n");
                acc_len = 0;
            }
            memcpy(acc + acc_len, chunk, (size_t)n);
            acc_len += (size_t)n;

            drain_buffer(acc, &acc_len, motor, start, csv, &stats, &frame_index, once);
            if (stats.frames_total > 0) {
                last_frame_time = now_seconds();
            }
            fflush(stdout);
        }

        serial_close(&port);
        if (!raw) {
            print_summary(&stats, start, 1);
        }
        fflush(stdout);
    }

cleanup:
    if (csv != NULL) {
        fclose(csv);
    }
    if (record != NULL) {
        fclose(record);
    }
    free(acc);
    return 0;
}
