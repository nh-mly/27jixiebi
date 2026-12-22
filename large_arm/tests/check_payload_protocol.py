"""Cross-check Python payload framing with actual MCU UART parser using desktop stubs."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent / "small_arm"))
from communication.payload import frame, ReplyDecoder, SET


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--compiler", default="gcc")
    args = p.parse_args()
    compiler = shutil.which(args.compiler)
    if compiler is None:
        p.error("compiler not found")
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="payload_uart_") as folder:
        temp = Path(folder)
        (temp / "main.h").write_text('''#pragma once
#include <stdint.h>
#define UART7 ((void*)7)
#define HAL_UART_STATE_READY 0
#define HAL_OK 0
typedef struct {void *Instance; int gState; int RxState;} UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
int HAL_UART_Receive_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
int HAL_UART_Transmit_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
static inline uint32_t __get_PRIMASK(void) {return 0;}
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
''')
        (temp / "usart.h").write_text('#include "main.h"\nextern UART_HandleTypeDef huart7;\n')
        (temp / "custom_controller.h").write_text('''#define CC_CMD_ID 0x0302U
#define CC_JOINT_NUM 6U
#define CC_BUTTON_NUM 6U
#define CC_FRAME_OVERHEAD 9U
#define CC_PAYLOAD_SIZE 30U
''')
        exe = temp / "protocol.exe"
        subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I"+folder,
                        "-Imodules/protocol/daplink", "-Imodules/referee", "tests/payload_protocol_host.c",
                        "modules/protocol/daplink/uart7_cmd_rx.c", "modules/referee/crc_ref.c",
                        "-o", str(exe)], cwd=ROOT, env=env, check=True)
        values = (1.05, 28, .2, .1, 0, .05)
        packet = frame(19, SET, "2kg", 1, values, -1)
        result = subprocess.run([str(exe)], input=packet.hex(), capture_output=True, text=True,
                                env=env, check=True)
        reply, = ReplyDecoder().feed(bytes.fromhex(result.stdout.strip()))
        assert reply["seq"] == 19 and reply["joint"] == 1 and reply["direction"] == -1
        assert all(abs(a-b) < 1e-6 for a, b in zip(reply["values"], values))
    print("PASS Python/MCU payload framing, split receive, CRC rejection, reply and legacy command isolation")


if __name__ == "__main__":
    main()
