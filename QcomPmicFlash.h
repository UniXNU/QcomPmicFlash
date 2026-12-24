// SPDX-License-Identifier: BSD-2-Clause-Patent
// Public pure-kernel C/C++ interface for QcomPmicFlash (SM8550 PM8550 4-ch MVFLASH & iOS Torch).
#ifndef QCOM_PMIC_FLASH_H
#define QCOM_PMIC_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Stable kernel/userclient state snapshot exported by qcom_pmic_flash_get_state().
typedef struct qcom_pmic_flash_state {
    uint8_t  ready;
    uint8_t  mode;                  // 0=off, 1=torch, 2=strobe
    uint8_t  revision;              // REVISION1 (0x00)
    uint8_t  periph_type;           // PERPH_TYPE (0x04 == 0x18)
    uint8_t  periph_subtype;        // PERPH_SUBTYPE (0x05 == 0x07 on PM8550)
    uint8_t  max_channels;          // 4 on PM8550, 3 on PMI8998/PM8150
    uint8_t  chan_mask;             // Configured active channel bitmask (0x03 on Xiaomi 13)
    uint8_t  active_mask;           // Currently conducting channel bitmask
    uint8_t  torch_step;            // Control Center step 0..4
    uint8_t  lmh_active;            // 1 when MITIGATION_SW (0x65) is enabled
    uint8_t  sw_thermal_level;      // OSThermalPressureLevel 0..4
    uint8_t  fault_flags;           // FUXI_FLASH_FAULT_* bitmask
    uint8_t  status1;               // STATUS1 (short/open)
    uint8_t  status2;               // STATUS2 (VPH_LOW, BCL, BOB_ILIM, OTST1/2, BOB_THM)
    uint8_t  status3;               // STATUS3 (safety timer timeout)
    uint8_t  int_rt_sts;            // INT_RT_STS (0x10)
    uint32_t ppid;                  // SPMI PPID (0x1ee on Xiaomi 13)
    int32_t  apid;                  // SPMI Arbiter v7 APID (591 on Xiaomi 13)
    uint32_t torch_level_milli;     // 0..1000
    uint32_t warm_permille;         // 0..1000 (500 = symmetric dual-LED)
    uint32_t strobe_duration_ms;    // Active hardware safety timer (10..1280 ms)
    uint32_t chan_ma[4];            // Actual programmed current per channel (mA)
    uint32_t total_ma;              // Combined active current across channels (mA)
    uint32_t hw_thermal_cap_ma;     // Last probed OTST1/2 total cap (mA)
    uint32_t sw_thermal_cap_ma;     // Active SW thermal total cap (mA)
    uint32_t updates_ok;
    uint32_t errors;
} qcom_pmic_flash_state_t;

// Diagnostic telemetry array (preserved ABI):
//   [0] stage (0 off, 1 mapped, 2 apid found, 3 hw ready, negative error step)
//   [1] ppid, [2] apid, [3] owner, [4] type<<8 | subtype,
//   [5] current level_milli, [6] current uA/ch, [7] updates_ok, [8] errors,
//   [9] status1 | status2<<8 | status3<<16 | fault_flags<<24
extern volatile int32_t native_flash_stats[10];

// Board probe entry point (called from HidInputProbe.cpp; enabled by flash=1 boot-arg).
void fuxi_flash_probe(void);

// Availability checks.
bool qcom_pmic_flash_available(void);
bool fuxi_flash_available(void);

// Standalone Torch / Flashlight (iOS Control Center / Lock Screen / AVFlashlight) APIs.
// level_milli: 0=off, 1..1000 perceptual curve (15..150 mA/ch).
int qcom_pmic_flash_set_torch(uint32_t level_milli);
// step: iOS Control Center steps 0=off, 1..4 (25%/50%/75%/100% -> 30/55/95/150 mA/ch).
int qcom_pmic_flash_set_torch_step(uint32_t step);
// Dual-channel CCT torch: warm_permille in 0..1000 (500 = symmetric dual-white on Xiaomi 13).
int qcom_pmic_flash_set_torch_cct(uint32_t level_milli, uint32_t warm_permille);
// Explicit per-channel torch currents (mA) for camera AF-assist / pre-flash / video light (e.g. 90, 90 mA).
int qcom_pmic_flash_set_torch_ma(uint32_t ch0_ma, uint32_t ch1_ma);

// Camera Main Flash Strobe APIs (hardware safety timer 10..1280 ms, 2000 mA total cap, LMH >= 1000 mA).
// Symmetric per-channel strobe across configured channels (combined total automatically capped <= 2000 mA).
int qcom_pmic_flash_strobe(uint32_t per_chan_ma, uint32_t duration_ms);
// Dual-channel CCT strobe: total_ma (<= 2000 mA) split by warm_permille [0..1000] (500 = symmetric).
int qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms);
// Explicit 4-channel strobe currents (mA).
int qcom_pmic_flash_strobe_channels(const uint32_t chan_ma[4], uint32_t duration_ms);
// Explicitly conclude an active camera strobe, clearing LMH 0x65 and optionally restoring preempted torch.
int qcom_pmic_flash_strobe_end(bool restore_torch);

// Immediate safe shutoff (both torch and camera strobe).
int qcom_pmic_flash_off(void);

// State, fault recovery, and dynamic thermal/battery query.
int qcom_pmic_flash_get_state(qcom_pmic_flash_state_t *out);
int qcom_pmic_flash_clear_faults(void);
int qcom_pmic_flash_query_max_avail_ma(uint32_t *out_ma);

// System power, display-sleep, thermal pressure, and panic safety hooks.
int  qcom_pmic_flash_set_thermal_level(uint32_t thermal_level);
void qcom_pmic_flash_set_display_power(bool on);
void qcom_pmic_flash_sleep_quiesce(void);
void qcom_pmic_flash_panic_shutdown(void);

// Backwards-compatible legacy aliases.
int fuxi_flash_set_torch(uint32_t level_milli);
int fuxi_flash_strobe(uint32_t current_ma, uint32_t duration_ms);

// Optional IOKit service registration hook (defined in QcomPmicFlashService.cpp when linked).
void qcom_pmic_flash_service_probe(void);

#ifdef __cplusplus
}
#endif

#endif  // QCOM_PMIC_FLASH_H
