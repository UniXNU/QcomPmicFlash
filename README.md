# QcomPmicFlash

Pure-kernel Qualcomm PM8550 4-channel MVFLASH LED driver over SPMI (`PPID 0x1ee`).
Supports dual-LED `flash0`+`flash1` hardware-timed strobe (up to 1500 mA / 1280 ms) and thermal-safe continuous `torch0`+`torch1` control with 16 KiB page-safe MMIO mapping.
Run host unit tests with `clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined tests/fuxi_flash_host.c`.
