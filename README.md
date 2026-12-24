# QcomPmicFlash

Pure-kernel Qualcomm PM8550 4-channel MVFLASH LED & standalone iOS Torch driver over SM8550 SPMI Arbiter v7 (`SID 1`, `0xee00`, `PPID 0x1ee`, subtype `0x07`, with 3-channel PMI8998/PM8150 fallback).

## Components
- `FuxiFlashCore.h` — Freestanding C11 hardware core implementing masked register RMW, `DIV_ROUND_CLOSEST` current/timer encoding, 2000 mA combined flash cap, LMH mitigation (`0x65` + 500 us delay >= 1000 mA), revision-aware OTST1/OTST2 thermal derating (`200 mA` / `500 mA`) with threshold cache/restore, `pm8350c_map` battery headroom budget, STATUS1/2/3 + `INT_LATCHED_CLR` (`0x14`) fault recovery, dual-channel warm/cold CCT split, 4-step Control Center torch curve (`15..150 mA/ch`), and camera-strobe priority over torch.
- `QcomPmicFlash.h` — Public pure-kernel C/C++ API (`qcom_pmic_flash_*` + legacy `fuxi_flash_*` aliases).
- `FuxiFlashProbe.cpp` — 16 KiB page-safe SPMI Arbiter v7 driver (zero `__mod_init_func`), `IOPMrootDomain` sleep/power-off quiesce, thermal/fault monitor watchdog, strobe completion reconciliation, and lock-free `qcom_pmic_flash_panic_shutdown()`.
- `QcomPmicFlashService.cpp` — Optional pure-kernel IOKit `QcomPmicFlash` (`IOService` + `setProperties` + `QcomPmicFlashUserClient`, late-registered via `strip_mod_init`).
- `QcomPmicFlashSysctl.c` — Optional pure-kernel BSD sysctl bridge (`hw.fuxi_torch`, `hw.fuxi_torch_step`, `hw.fuxi_torch_warm`, `hw.fuxi_flash_strobe`, `hw.fuxi_flash_state`).

## Verification
```sh
clang -std=c11 -Oz -Wall -Wextra -Werror -fsanitize=address,undefined tests/fuxi_flash_host.c -o /tmp/qpf_c11 && /tmp/qpf_c11
clang++ -x c++ -std=c++17 -Oz -Wall -Wextra -Werror -fsanitize=address,undefined tests/fuxi_flash_host.c -o /tmp/qpf_cpp17 && /tmp/qpf_cpp17
```
