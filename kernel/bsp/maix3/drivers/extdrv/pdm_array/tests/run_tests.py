#!/usr/bin/env python3
"""Exercise the capture controls on the host without a BSP build or an FPGA."""
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent


def main():
    with tempfile.TemporaryDirectory(prefix="pdm-array-tests-") as tmp:
        build = Path(tmp)
        # test_core.c supplies the BSP types and operations used by the core.
        (build / "drivers").mkdir()
        for name in ("rtthread.h", "rtdevice.h", "drivers/spi.h", "rtdbg.h",
                     "dfs_poll.h", "drv_gpio.h", "context.h", "tick.h"):
            (build / name).touch()
        binary = build / "test_core"
        subprocess.run([
            os.environ.get("HOST_CC", "gcc"), "-std=gnu99", "-O2", "-g",
            "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
            "-ffunction-sections", "-Wl,--gc-sections", "-I", str(build),
            "-I", str(HERE.parent / "inc"), str(HERE / "test_core.c"), "-o", str(binary)
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
