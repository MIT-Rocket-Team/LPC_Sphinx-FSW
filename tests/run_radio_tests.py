"""Compile both board variants with the host C compiler and a register-level HAL fake."""
import pathlib
import subprocess
import tempfile
root = pathlib.Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="rfm95-tests-") as directory:
    for ground in (0, 1):
        binary = str(pathlib.Path(directory) / f"radio-{ground}")
        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
            f"-DRADIO_BOARD_GROUND={ground}",
            "-Itests/radio_mock", "-IPlatform/STM/rfm95w",
            "tests/test_radio.c", "Platform/STM/rfm95w/rfm95w_drv.c",
            "Platform/STM/rfm95w/radio_board.c", "-o", binary,
        ], cwd=root, check=True)
        subprocess.run([binary], check=True)
