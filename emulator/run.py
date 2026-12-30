"""Run one locally built image, failing on a hang, exception or early exit."""

import subprocess
import sys
from pathlib import Path

qemu, image = sys.argv[1:]
expected = {"demo.elf": "ACS demo OK", "suite.elf": "compatibility OK"}[Path(image).name]
command = [
    qemu,
    "-M",
    "olimex-stm32-h405",
    "-nographic",
    "-monitor",
    "none",
    "-serial",
    "none",
    "-icount",
    "shift=0,sleep=off",
    "-semihosting-config",
    "enable=on,target=native",
    "-kernel",
    image,
]
try:
    result = subprocess.run(
        command,
        check=False,
        timeout=20,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
except subprocess.TimeoutExpired as exc:
    sys.exit(f"{image} timed out after {exc.timeout} s")
print(result.stdout, end="")
if result.returncode or not result.stdout.rstrip().endswith(expected):
    sys.exit(f"{image} failed (QEMU exit code {result.returncode})")
