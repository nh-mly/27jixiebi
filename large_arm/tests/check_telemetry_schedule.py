"""Exercise the production UART7 scheduler under continuous command acknowledgements."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="gcc")
    args = parser.parse_args()
    compiler = shutil.which(args.compiler)
    if compiler is None:
        parser.error("compiler not found")
    source = (ROOT / "modules/protocol/daplink/arm_telemetry.c").read_text(encoding="utf-8")
    helpers = source[source.index("static uint16_t append_text"):source.index("static uint32_t make_boot_id")]
    poll = source[source.index("void ArmTelemetryPoll"):]
    stub = r'''
#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#define HAL_UART_STATE_READY 0
#define HAL_OK 0
#define TELEMETRY_PERIOD_MS 50U
#define ARM_LINK_FRAME_SIZE 74
static struct {int gState;} huart7;
static int s_link;
static uint8_t s_frame[74],s_ack[48],s_ready=1,s_sent_once;
static uint32_t s_last_ms,now,telemetry,ack,payload,last_telemetry;
void Uart7CmdRxService(void) {}
int Uart7PayloadTransmit(void) {
    if(now%50!=10)return 0;
    ++payload;huart7.gState=1;return 1;
}
int Uart7CmdRxTakeAck(uint32_t *seq,uint32_t *count) {*seq=now;*count=now;return 1;}
void arm_link_feedback(int *link,uint32_t ms,const float a[6],uint8_t valid,uint8_t fault,uint8_t out[74]) {
    (void)link;(void)a;(void)valid;(void)fault;(void)out;
    if(telemetry)assert(ms-last_telemetry<=50);
    last_telemetry=ms;
}
int HAL_UART_Transmit_IT(void *uart,uint8_t *data,uint16_t len) {
    (void)uart;
    if(data==s_frame){assert(len==74);++telemetry;}else ++ack;
    huart7.gState=1;return HAL_OK;
}
'''
    test = r'''
int main(void) {
    float a[6]={0};
    for(now=0;now<=1000;now+=10) {
        huart7.gState=HAL_UART_STATE_READY;
        ArmTelemetryPoll(now,a,63,0);
    }
    assert(telemetry==21 && payload==20 && ack>0);
    puts("PASS telemetry remains 20Hz with continuous ACKs and payload replies");
    return 0;
}
'''
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="telemetry_schedule_") as folder:
        temp = Path(folder)
        host, exe = temp / "host.c", temp / "host.exe"
        host.write_text(stub + helpers + poll + test, encoding="utf-8")
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", str(host),
                        "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe)], env=env, check=True)


if __name__ == "__main__":
    main()
