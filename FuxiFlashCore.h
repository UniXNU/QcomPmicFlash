// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-C11 Qualcomm PM8550 4-channel MVFLASH LED controller core (SPMI SID 1, base 0xee00, PPID 0x1ee).
//
// Strictly grounded in:
//   - MiCode Xiaomi_Kernel_OpenSource (fuxi-t-oss): drivers/leds/leds-qti-flash.c,
//     drivers/spmi/spmi-pmic-arb.c
//   - Xiaomi 13 OS3.0.310.0.WMCCNXM official firmware:
//       * dtbo_003.dts (pm8550_flash@ee00, "qcom,pm8350c-flash-led", pm8550_switch2 mask=0x03 symmetry-en,
//         flash0..3 max 1500 mA / 1280 ms / 12.5 mA step, torch0..3 max 500 mA / 5 mA step,
//         thermal-derate-current = <200 500>, pm8550_cam_flash_therm ADC5 0x145)
//       * vendor_dlkm/lib/modules/leds-qti-flash.ko (2000 mA total cap, LMH 0x65 >= 1000 mA + 500 us delay,
//         OTST1 rev-dependent 0x7a & OTST2 0x78 thresholds)
//       * odm/etc/camera/camxoverridesettings.txt (torch/video/preview 90 mA, snapshot 400 mA)
//       * odm/lib64/camera/com.qti.tuned.fuxi_semco_imx800_wide.bin (aecxflash 90/90 mA & 450/450 mA)
//       * odm/etc/cit_param_config.json (torch_0/torch_1 min 20 mA, max 200 mA, auto test 110 mA)
//   - Mainline Linux drivers/leds/flash/leds-qcom-flash.c (STATUS1/2/3 bitfields, OTST cache+restore,
//     3-ch PMI8998/PM8150 fallback map, TORCH_CLAMP 0xed)
#ifndef FUXI_FLASH_CORE_H
#define FUXI_FLASH_CORE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// SPMI peripheral address & IDs on SM8550 PM8550 (SID 1, base 0xee00).
#define FUXI_FLASH_SPMI_SID_PM8550          1u
#define FUXI_FLASH_SPMI_BASE_PM8550         0xee00u
#define FUXI_FLASH_PPID_PM8550              0x1eeu
#define FUXI_FLASH_MAX_CHANS                4u

// Common PMIC peripheral identification & interrupt registers (spmi-pmic-arb.c & leds-qti-flash.c).
#define FUXI_FLASH_REG_REVISION1            0x00u
#define FUXI_FLASH_REG_TYPE                 0x04u
#define FUXI_FLASH_REG_SUBTYPE              0x05u
#define FUXI_FLASH_REG_INT_RT_STS           0x10u
#define FUXI_FLASH_REG_INT_LATCHED_CLR      0x14u  // QPNPINT_REG_LATCHED_CLR (spmi-pmic-arb.c:486)
#define FUXI_FLASH_REG_INT_LATCHED_STS      0x18u

#define FUXI_FLASH_TYPE_VAL                 0x18u
#define FUXI_FLASH_SUBTYPE_3CH_PMI8998      0x03u
#define FUXI_FLASH_SUBTYPE_3CH_PM8150       0x04u
#define FUXI_FLASH_SUBTYPE_4CH              0x07u
#define FUXI_FLASH_REV_4CH_2P0              0x01u  // FLASH_LED_REVISION_2P0 / V0P1

// INT_RT_STS / INT_LATCHED_CLR / INT_LATCHED_STS bits (leds-qti-flash.c:37-40, dtbo_003.dts:240-241).
#define FUXI_FLASH_IRQ_FAULT_BIT            0x01u  // BIT(0): led-fault-irq
#define FUXI_FLASH_IRQ_RAMP_DN_DONE_BIT     0x08u  // BIT(3): all-ramp-down-done-irq
#define FUXI_FLASH_IRQ_RAMP_UP_DONE_BIT     0x10u  // BIT(4): all-ramp-up-done-irq
#define FUXI_FLASH_IRQ_ALL_MASK             (FUXI_FLASH_IRQ_FAULT_BIT | \
                                             FUXI_FLASH_IRQ_RAMP_DN_DONE_BIT | \
                                             FUXI_FLASH_IRQ_RAMP_UP_DONE_BIT)

// 4-channel MVFLASH (PM8550, subtype 0x07) register map (leds-qti-flash.c & leds-qcom-flash.c).
#define FUXI_FLASH4_REG_STATUS1             0x06u
#define FUXI_FLASH4_REG_STATUS2             0x07u
#define FUXI_FLASH4_REG_STATUS3             0x09u
#define FUXI_FLASH4_REG_CHAN_TIMER(ch)      ((uint8_t)(0x3eu + (ch)))
#define FUXI_FLASH4_REG_ITARGET(ch)         ((uint8_t)(0x42u + (ch)))
#define FUXI_FLASH4_REG_MODULE_EN           0x46u
#define FUXI_FLASH4_REG_IRESOLUTION         0x49u
#define FUXI_FLASH4_REG_CHAN_STROBE(ch)     ((uint8_t)(0x4au + (ch)))
#define FUXI_FLASH4_REG_CHAN_EN             0x4eu
#define FUXI_FLASH4_REG_MITIGATION_SW       0x65u  // FLASH_LED_MITIGATION_SW (leds-qti-flash.c:70)
#define FUXI_FLASH4_REG_THERMAL_OTST2_CFG1  0x78u  // FLASH_LED_THERMAL_OTST2_CFG1 (leds-qti-flash.c:73)
#define FUXI_FLASH4_REG_THERMAL_OTST1_CFG1  0x7au  // FLASH_LED_THERMAL_OTST1_CFG1 (leds-qti-flash.c:74)
#define FUXI_FLASH4_REG_TORCH_CLAMP         0xedu  // REG_TORCH_CLAMP (leds-qcom-flash.c:165)

// 4-channel STATUS2 bits (leds-qti-flash.c:32-35 & leds-qcom-flash.c:37-43).
#define FUXI_FLASH4_STS2_VPH_LOW            0x01u  // BIT(0)
#define FUXI_FLASH4_STS2_BCL_IBAT           0x02u  // BIT(1)
#define FUXI_FLASH4_STS2_BOB_ILIM_S1        0x04u  // BIT(2)
#define FUXI_FLASH4_STS2_BOB_ILIM_S2        0x08u  // BIT(3)
#define FUXI_FLASH4_STS2_OTST2              0x10u  // BIT(4)
#define FUXI_FLASH4_STS2_OTST1              0x20u  // BIT(5)
#define FUXI_FLASH4_STS2_BOB_THM_OVERLOAD   0x40u  // BIT(6)

// 3-channel MVFLASH fallback register map (PMI8998 subtype 0x03, PM8150 subtype 0x04; leds-qcom-flash.c:121-151).
#define FUXI_FLASH3_REG_STATUS1             0x08u
#define FUXI_FLASH3_REG_STATUS2             0x09u
#define FUXI_FLASH3_REG_STATUS3             0x0au
#define FUXI_FLASH3_REG_CHAN_TIMER(ch)      ((uint8_t)(0x40u + (ch)))
#define FUXI_FLASH3_REG_ITARGET(ch)         ((uint8_t)(0x43u + (ch)))
#define FUXI_FLASH3_REG_MODULE_EN           0x46u
#define FUXI_FLASH3_REG_IRESOLUTION         0x47u
#define FUXI_FLASH3_REG_CHAN_STROBE(ch)     ((uint8_t)(0x49u + (ch)))
#define FUXI_FLASH3_REG_CHAN_EN             0x4cu
#define FUXI_FLASH3_REG_THERM_THRSH1        0x56u
#define FUXI_FLASH3_REG_THERM_THRSH2        0x57u
#define FUXI_FLASH3_REG_THERM_THRSH3        0x58u
#define FUXI_FLASH3_REG_TORCH_CLAMP_PMI8998 0xeau
#define FUXI_FLASH3_REG_TORCH_CLAMP_PM8150  0xecu

// 3-channel STATUS2 bits (leds-qcom-flash.c:28-35).
#define FUXI_FLASH3_STS2_OTST1              0x01u  // BIT(0)
#define FUXI_FLASH3_STS2_OTST2              0x02u  // BIT(1)
#define FUXI_FLASH3_STS2_OTST3              0x04u  // BIT(2)
#define FUXI_FLASH3_STS2_BOB_THM_OVERLOAD   0x08u  // BIT(3)
#define FUXI_FLASH3_STS2_VPH_DROOP          0x10u  // BIT(4)
#define FUXI_FLASH3_STS2_BOB_ILIM_S1        0x20u  // BIT(5)
#define FUXI_FLASH3_STS2_BOB_ILIM_S2        0x40u  // BIT(6)
#define FUXI_FLASH3_STS2_BCL_IBAT           0x80u  // BIT(7)

// Field masks and values (leds-qti-flash.c:42-78, leds-qcom-flash.c:45-62).
#define FUXI_FLASH_MODULE_EN_BIT            0x80u
#define FUXI_FLASH_TIMER_EN_BIT             0x80u
#define FUXI_FLASH_TIMER_VAL_MASK           0x7fu
#define FUXI_FLASH_ITARGET_MASK             0x7fu
#define FUXI_FLASH_ITARGET_MAX              0x7fu
#define FUXI_FLASH4_STROBE_CFG_MASK         0x70u  // GENMASK(6, 4)
#define FUXI_FLASH_STROBE_HW_SW_BIT         0x04u  // BIT(2): 0=SW, 1=HW
#define FUXI_FLASH4_STROBE_MASK             (FUXI_FLASH4_STROBE_CFG_MASK | FUXI_FLASH_STROBE_HW_SW_BIT) // 0x74
#define FUXI_FLASH3_STROBE_MASK             FUXI_FLASH_STROBE_HW_SW_BIT                                // 0x04
#define FUXI_FLASH_STROBE_SW                0x00u
#define FUXI_FLASH_STROBE_HW                0x04u
#define FUXI_FLASH_LMH_MITIGATION_EN_BIT    0x01u  // BIT(0) in 0x65
#define FUXI_FLASH_THERMAL_THRSH_MASK       0x07u  // GENMASK(2, 0)
#define FUXI_FLASH4_V1_OTST1_THRSH_MIN      0x13u  // bits[2:0]=3 (rev != 1)
#define FUXI_FLASH4_V2_OTST1_THRSH_MIN      0x10u  // bits[2:0]=0 (rev == 1)
#define FUXI_FLASH4_OTST2_THRSH_MIN         0x30u  // bits[2:0]=0
#define FUXI_FLASH3_OTST_THRSH_MIN          0x03u

// Current step resolutions (leds-qti-flash.c:81-87, dtbo_003.dts).
#define FUXI_FLASH_TORCH_IRES_UA            5000u  // 5.0 mA fine resolution (max 640 mA/ch)
#define FUXI_FLASH_FLASH_IRES_UA            12500u // 12.5 mA (0x30d4) coarse resolution (max 1500 mA/ch)
#define FUXI_FLASH_IRES_5P0_MAX_MA          640u
#define FUXI_FLASH_IRES_12P5_MAX_MA         1500u

// Official dtbo_003.dts & leds-qti-flash.ko hardware ratings.
#define FUXI_FLASH_DT_MAX_FLASH_MA          1500u  // qcom,max-current-ma = <0x5dc>
#define FUXI_FLASH_DT_MAX_TORCH_MA          500u   // qcom,max-current-ma = <0x1f4>
#define FUXI_FLASH_MAX_TOTAL_MA             2000u  // MAX_FLASH_CURRENT_MA (switch_2/max_current = 2000)
#define FUXI_FLASH_DT_MAX_DURATION_MS       1280u  // qcom,duration-ms = <0x500>
#define FUXI_FLASH_DT_MIN_DURATION_MS       10u    // SAFETY_TIMER_MIN_TIMEOUT_MS
#define FUXI_FLASH_DT_DEFAULT_DURATION_MS   200u   // SAFETY_TIMER_DEFAULT_TIMEOUT_MS
#define FUXI_FLASH_DT_DURATION_STEP_MS      10u    // SAFETY_TIMER_STEP_SIZE
#define FUXI_FLASH_THERMAL_DERATE0_MA       200u   // qcom,thermal-derate-current[0] = <0xc8> (OTST1)
#define FUXI_FLASH_THERMAL_DERATE1_MA       500u   // qcom,thermal-derate-current[1] = <0x1f4> (OTST2)
#define FUXI_FLASH3_OTST1_MA                1000u  // mainline 3-ch OTST1
#define FUXI_FLASH_LMH_TRIGGER_MA           1000u  // FLASH_LMH_TRIGGER_LIMIT_MA (leds-qti-flash.c:690)
#define FUXI_FLASH_LMH_SETTLE_US            500u   // udelay(500) after enabling 0x65 (leds-qti-flash.c:738)

// Official Xiaomi 13 (fuxi) camera & factory CIT current calibration
// (odm/etc/camera/camxoverridesettings.txt, com.qti.tuned.fuxi_semco_imx800_wide.bin, cit_param_config.json).
#define FUXI_FLASH_CAM_TORCH_DEFAULT_MA     90u    // overrideFlashTorchCurrent=90 (90/90 mA symmetric)
#define FUXI_FLASH_CAM_SNAPSHOT_DEFAULT_MA  400u   // overrideFlashSnapshotLightCurrent=400 (tuned 450/450)
#define FUXI_FLASH_CIT_TORCH_MIN_MA         20u    // cit_param_config.json min_brightness
#define FUXI_FLASH_CIT_TORCH_MAX_MA         200u   // cit_param_config.json max_brightness
#define FUXI_FLASH_CIT_AUTO_MA              110u   // cit_param_config.json auto_test_rear_flash

// Battery headroom & VPH-droop current budget constants (leds-qti-flash.c:89-92, 213-215, 904-910).
#define FUXI_FLASH_VLED_MAX_UV              3500000LL
#define FUXI_FLASH_VIN_MIN_UV               3300000LL
#define FUXI_FLASH_VDIP_THRESH_UV           2800000LL
#define FUXI_FLASH_VDIP_MARGIN_UV           50000LL
#define FUXI_FLASH_BOB_EFFICIENCY           900LL  // 90.0%
#define FUXI_FLASH_IBATT_OCP_UA             4500000LL
#define FUXI_FLASH_HDRM_DEFAULT_MV          400u

// Safe continuous standalone torch operating range on Xiaomi 13 (fuxi).
// 15 mA..150 mA per channel (30..300 mA total across dual symmetric channels 0+1).
#define FUXI_FLASH_TORCH_MIN_UA             15000u
#define FUXI_FLASH_TORCH_MAX_UA             150000u
#define FUXI_FLASH_LEVEL_MAX                1000u
#define FUXI_FLASH_TORCH_STEPS              4u     // iOS Control Center 4-step flashlight control
#define FUXI_FLASH_CCT_SYMMETRIC            500u   // 50/50 split (matches dtbo_003 qcom,symmetry-en)
#define FUXI_FLASH_CCT_MAX                  1000u
#define FUXI_FLASH_DEFAULT_CHAN_MASK        0x03u  // Dual rear LEDs (pm8550_switch2 mask=0x03)

// Decoded hardware fault flags (bitmask).
#define FUXI_FLASH_FAULT_NONE               0x00u
#define FUXI_FLASH_FAULT_SHORT_CIRCUIT      0x01u  // STATUS1 channel short/open fault
#define FUXI_FLASH_FAULT_OVER_TEMP          0x02u  // STATUS2 OTST1 / OTST2 / BOB_THM_OVERLOAD
#define FUXI_FLASH_FAULT_OVER_CURRENT       0x04u  // STATUS2 BCL_IBAT / BOB_ILIM_S1 / BOB_ILIM_S2
#define FUXI_FLASH_FAULT_VPH_LOW            0x08u  // STATUS2 VPH_PWR_LOW / VPH_DROOP
#define FUXI_FLASH_FAULT_TIMEOUT            0x10u  // STATUS3 safety timer expired
#define FUXI_FLASH_FAULT_IRQ_LATCHED        0x20u  // INT_RT_STS fault bit asserted
#define FUXI_FLASH_FAULT_BOB_OVERLOAD       0x40u  // STATUS2 BOB_THM_OVERLOAD (hard shutoff)

typedef enum {
    FUXI_FLASH_MODE_OFF    = 0,
    FUXI_FLASH_MODE_TORCH  = 1,
    FUXI_FLASH_MODE_STROBE = 2,
} fuxi_flash_mode_t;

typedef struct {
    void *ctx;
    int (*read8)(void *ctx, uint8_t reg, uint8_t *val);
    int (*write8)(void *ctx, uint8_t reg, uint8_t val);
    void (*delay_us)(void *ctx, uint32_t us);  // Optional: used for 500 us LMH settle delay
} fuxi_flash_bus_t;

typedef struct {
    fuxi_flash_bus_t bus;
    uint8_t revision;
    uint8_t periph_type;
    uint8_t periph_subtype;
    uint8_t max_channels;
    uint8_t chan_mask;
    uint8_t active_mask;
    uint8_t mode;                  // fuxi_flash_mode_t
    uint8_t ready;
    uint8_t module_en;
    uint8_t lmh_active;
    uint8_t last_status1;
    uint8_t last_status2;
    uint8_t last_status3;
    uint8_t last_int_rt_sts;
    uint8_t fault_flags;
    uint8_t sw_thermal_level;      // iOS OSThermalPressureLevel (0..4)
    uint8_t torch_step;            // Control Center step (0..4)
    uint8_t saved_torch_active;    // Set when camera strobe preempts active torch
    uint32_t thermal_derate_otst1_ma;
    uint32_t thermal_derate_otst2_ma;
    uint32_t hw_thermal_cap_ma;
    uint32_t sw_thermal_flash_cap_ma;
    uint32_t sw_thermal_torch_ch_cap_ma;
    uint32_t current_level_milli;
    uint32_t current_ua_per_chan;
    uint32_t warm_permille;        // 0..1000 (500 = symmetric dual-LED)
    uint32_t strobe_duration_ms;
    uint32_t chan_ma[FUXI_FLASH_MAX_CHANS];
    uint32_t total_ma;
    uint32_t saved_torch_level_milli;
    uint32_t saved_torch_warm_permille;
    uint32_t saved_torch_chan_ma[FUXI_FLASH_MAX_CHANS];
    uint32_t updates_ok;
    uint32_t errors;
} fuxi_flash_dev_t;

// ---------------------------------------------------------------------------
// Register offset dispatch (4-ch PM8550 vs 3-ch PMI8998/PM8150)
// ---------------------------------------------------------------------------
static inline uint8_t fuxi_flash_reg_status1(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_STATUS1 : FUXI_FLASH3_REG_STATUS1;
}
static inline uint8_t fuxi_flash_reg_status2(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_STATUS2 : FUXI_FLASH3_REG_STATUS2;
}
static inline uint8_t fuxi_flash_reg_status3(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_STATUS3 : FUXI_FLASH3_REG_STATUS3;
}
static inline uint8_t fuxi_flash_reg_timer(const fuxi_flash_dev_t *d, uint8_t ch) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_CHAN_TIMER(ch) : FUXI_FLASH3_REG_CHAN_TIMER(ch);
}
static inline uint8_t fuxi_flash_reg_itarget(const fuxi_flash_dev_t *d, uint8_t ch) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_ITARGET(ch) : FUXI_FLASH3_REG_ITARGET(ch);
}
static inline uint8_t fuxi_flash_reg_module_en(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_MODULE_EN : FUXI_FLASH3_REG_MODULE_EN;
}
static inline uint8_t fuxi_flash_reg_ires(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_IRESOLUTION : FUXI_FLASH3_REG_IRESOLUTION;
}
static inline uint8_t fuxi_flash_reg_strobe(const fuxi_flash_dev_t *d, uint8_t ch) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_CHAN_STROBE(ch) : FUXI_FLASH3_REG_CHAN_STROBE(ch);
}
static inline uint8_t fuxi_flash_reg_chan_en(const fuxi_flash_dev_t *d) {
    return (d->max_channels == 4u) ? FUXI_FLASH4_REG_CHAN_EN : FUXI_FLASH3_REG_CHAN_EN;
}

// ---------------------------------------------------------------------------
// Low-level SPMI register helpers
// ---------------------------------------------------------------------------
static inline int fuxi_flash_masked_write(fuxi_flash_dev_t *d, uint8_t reg, uint8_t mask, uint8_t val) {
    if (!d || !d->bus.read8 || !d->bus.write8) return -22;
    uint8_t cur = 0u;
    int rc = d->bus.read8(d->bus.ctx, reg, &cur);
    if (rc) { d->errors++; return rc; }
    const uint8_t next = (uint8_t)((cur & (uint8_t)~mask) | (val & mask));
    rc = d->bus.write8(d->bus.ctx, reg, next);
    if (rc) { d->errors++; return rc; }
    return 0;
}

static inline uint8_t fuxi_flash_valid_mask(const fuxi_flash_dev_t *d) {
    if (!d || !d->max_channels || d->max_channels > FUXI_FLASH_MAX_CHANS) return 0u;
    return (uint8_t)((1u << d->max_channels) - 1u);
}

// ---------------------------------------------------------------------------
// Math & encoding helpers (100% integer, -mgeneral-regs-only safe)
// ---------------------------------------------------------------------------

// iOS Control Center 4-step flashlight mapping: 0->0, 1->250, 2->500, 3->750, 4->1000.
static inline uint32_t fuxi_flash_torch_level_for_step(uint32_t step) {
    if (step == 0u) return 0u;
    if (step >= FUXI_FLASH_TORCH_STEPS) return FUXI_FLASH_LEVEL_MAX;
    return step * (FUXI_FLASH_LEVEL_MAX / FUXI_FLASH_TORCH_STEPS);
}

static inline uint32_t fuxi_flash_torch_step_for_level(uint32_t level_milli) {
    if (level_milli == 0u) return 0u;
    if (level_milli <= 250u) return 1u;
    if (level_milli <= 500u) return 2u;
    if (level_milli <= 750u) return 3u;
    return 4u;
}

// Perceptual torch brightness curve (integer quadratic blend 0.25*L + 0.75*L^2) across
// [15 mA, 150 mA] per channel quantized to 5 mA steps:
//   level=0    ->   0 mA/ch (OFF)
//   level=1    ->  15 mA/ch ( 30 mA total)
//   level=250  ->  30 mA/ch ( 60 mA total, Control Center step 1)
//   level=500  ->  55 mA/ch (110 mA total, Control Center step 2)
//   level=750  ->  95 mA/ch (190 mA total, Control Center step 3; matches Xiaomi 90 mA/ch torch)
//   level=1000 -> 150 mA/ch (300 mA total, Control Center step 4; safe below CIT 200 mA/ch & DT 500 mA/ch)
static inline uint32_t fuxi_flash_torch_ua_for_level(uint32_t level_milli) {
    if (level_milli == 0u) return 0u;
    if (level_milli > FUXI_FLASH_LEVEL_MAX) level_milli = FUXI_FLASH_LEVEL_MAX;
    const uint64_t l = level_milli;
    const uint64_t m = FUXI_FLASH_LEVEL_MAX;
    // norm_scaled in [0 .. 4*m*m]: l*m + 3*l*l (exact integer form of 0.25*L + 0.75*L^2)
    const uint64_t num = l * m + 3ull * l * l;
    const uint64_t den = 4ull * m * m;
    const uint64_t span = FUXI_FLASH_TORCH_MAX_UA - FUXI_FLASH_TORCH_MIN_UA;
    uint32_t ua = FUXI_FLASH_TORCH_MIN_UA + (uint32_t)((span * num + den / 2ull) / den);
    ua = ((ua + FUXI_FLASH_TORCH_IRES_UA / 2u) / FUXI_FLASH_TORCH_IRES_UA) * FUXI_FLASH_TORCH_IRES_UA;
    if (ua < FUXI_FLASH_TORCH_MIN_UA) ua = FUXI_FLASH_TORCH_MIN_UA;
    if (ua > FUXI_FLASH_TORCH_MAX_UA) ua = FUXI_FLASH_TORCH_MAX_UA;
    return ua;
}

// Exact MiCode DIV_ROUND_CLOSEST current-to-code conversion (leds-qti-flash.c:239-246).
static inline uint8_t fuxi_flash_itarget_code_for_ires(uint32_t ua, uint32_t ires_ua) {
    if (!ires_ua || !ua || ua < ires_ua) return 0u;
    uint32_t steps = (ua + ires_ua / 2u) / ires_ua;
    uint32_t code = (steps > 0u) ? (steps - 1u) : 0u;
    if (code > FUXI_FLASH_ITARGET_MAX) code = FUXI_FLASH_ITARGET_MAX;
    return (uint8_t)code;
}

static inline uint8_t fuxi_flash_itarget_code(uint32_t ua) {
    return fuxi_flash_itarget_code_for_ires(ua, FUXI_FLASH_TORCH_IRES_UA);
}

static inline uint32_t fuxi_flash_code_to_ua(uint8_t code, uint32_t ires_ua) {
    return ((uint32_t)(code & FUXI_FLASH_ITARGET_MASK) + 1u) * ires_ua;
}

// Exact MiCode DIV_ROUND_CLOSEST safety timer encoding (leds-qti-flash.c:221-227).
static inline uint8_t fuxi_flash_encode_timer_ms(uint32_t duration_ms) {
    if (duration_ms == 0u) duration_ms = FUXI_FLASH_DT_DEFAULT_DURATION_MS;
    if (duration_ms < FUXI_FLASH_DT_MIN_DURATION_MS) duration_ms = FUXI_FLASH_DT_MIN_DURATION_MS;
    if (duration_ms > FUXI_FLASH_DT_MAX_DURATION_MS) duration_ms = FUXI_FLASH_DT_MAX_DURATION_MS;
    uint32_t steps = (duration_ms + FUXI_FLASH_DT_DURATION_STEP_MS / 2u) / FUXI_FLASH_DT_DURATION_STEP_MS;
    uint32_t code = (steps > 0u) ? (steps - 1u) : 0u;
    if (code > FUXI_FLASH_TIMER_VAL_MASK) code = FUXI_FLASH_TIMER_VAL_MASK;
    return (uint8_t)(FUXI_FLASH_TIMER_EN_BIT | code);
}

// Split total current (mA) into primary/cold (ch0) and secondary/warm (ch1) by warm_permille [0..1000].
// warm_permille = 500 yields an exact 50/50 symmetric split (matching Xiaomi 13 qcom,symmetry-en).
static inline void fuxi_flash_split_cct(uint32_t total_ma, uint32_t warm_permille,
                                        uint32_t *ch0_ma_out, uint32_t *ch1_ma_out) {
    if (warm_permille > FUXI_FLASH_CCT_MAX) warm_permille = FUXI_FLASH_CCT_MAX;
    uint32_t ch1 = (uint32_t)(((uint64_t)total_ma * warm_permille + 500ull) / FUXI_FLASH_CCT_MAX);
    uint32_t ch0 = (total_ma >= ch1) ? (total_ma - ch1) : 0u;
    if (ch0_ma_out) *ch0_ma_out = ch0;
    if (ch1_ma_out) *ch1_ma_out = ch1;
}

// PM8350C / PM8550 4-channel voltage headroom map (leds-qti-flash.c:213-215).
static inline uint32_t fuxi_flash_headroom_mv_for_ma(uint32_t max_ch_ma) {
    if (max_ch_ma <= 750u)  return 200u;
    if (max_ch_ma <= 1000u) return 250u;
    if (max_ch_ma <= 1250u) return 300u;
    return FUXI_FLASH_HDRM_DEFAULT_MV; // <= 1500 mA -> 400 mV
}

// Exact MiCode battery-headroom / VPH-droop max available flash current calculation
// (leds-qti-flash.c:944-1022). ibatt_now_ua > 0 represents discharge current.
static inline uint32_t fuxi_flash_calc_battery_max_ma(int32_t ocv_uv, int32_t rbatt_uohm,
                                                      int32_t ibatt_now_ua, uint32_t max_ch_ma) {
    if (rbatt_uohm <= 0) return FUXI_FLASH_MAX_TOTAL_MA;
    const int64_t vdip_floor = FUXI_FLASH_VDIP_THRESH_UV + FUXI_FLASH_VDIP_MARGIN_UV;
    if ((int64_t)ocv_uv <= vdip_floor) return 0u;

    const int64_t num_safe = ((int64_t)ocv_uv - vdip_floor) * 1000000LL;
    const int64_t ibatt_safe_ua = (num_safe + rbatt_uohm / 2) / rbatt_uohm;

    int64_t i_flash_ua = 0;
    int64_t vph_flash_uv = 0;
    if (ibatt_safe_ua < FUXI_FLASH_IBATT_OCP_UA) {
        i_flash_ua = ibatt_safe_ua - (int64_t)ibatt_now_ua;
        vph_flash_uv = vdip_floor;
    } else {
        i_flash_ua = FUXI_FLASH_IBATT_OCP_UA - (int64_t)ibatt_now_ua;
        const int64_t vdrop = ((int64_t)rbatt_uohm * FUXI_FLASH_IBATT_OCP_UA + 500000LL) / 1000000LL;
        vph_flash_uv = (int64_t)ocv_uv - vdrop;
    }
    if (i_flash_ua <= 0 || vph_flash_uv <= 0) return 0u;

    const int64_t hdrm_uv = (int64_t)fuxi_flash_headroom_mv_for_ma(max_ch_ma) * 1000LL;
    int64_t vin_flash_uv = FUXI_FLASH_VLED_MAX_UV + hdrm_uv;
    if (vin_flash_uv < FUXI_FLASH_VIN_MIN_UV) vin_flash_uv = FUXI_FLASH_VIN_MIN_UV;

    int64_t i_avail_ma = 0;
#if defined(__SIZEOF_INT128__)
    __int128 p = (__int128)FUXI_FLASH_BOB_EFFICIENCY * (__int128)vph_flash_uv * (__int128)i_flash_ua;
    __int128 d128 = (__int128)vin_flash_uv * (__int128)1000000LL;
    i_avail_ma = (int64_t)((p + d128 / 2) / d128);
#else
    const int64_t denom_ma = vin_flash_uv * 1000LL; // ~3.9e9
    const int64_t q = (FUXI_FLASH_BOB_EFFICIENCY * vph_flash_uv) / 1000LL; // ~3.0e6
    i_avail_ma = (q * i_flash_ua + denom_ma / 2) / denom_ma;
#endif
    if (i_avail_ma <= 0) return 0u;
    if (i_avail_ma > (int64_t)FUXI_FLASH_MAX_TOTAL_MA) return FUXI_FLASH_MAX_TOTAL_MA;
    return (uint32_t)i_avail_ma;
}

// ---------------------------------------------------------------------------
// Status, fault decoding, thermal OTST probe, and LMH mitigation
// ---------------------------------------------------------------------------
static inline uint8_t fuxi_flash_decode_faults(const fuxi_flash_dev_t *d, uint8_t s1, uint8_t s2,
                                               uint8_t s3, uint8_t int_rt, uint8_t check_mask) {
    uint8_t faults = FUXI_FLASH_FAULT_NONE;
    if (!d) return faults;
    const uint8_t mask = check_mask ? check_mask : d->chan_mask;

    if (d->max_channels == 4u) {
        if (s1) {
            for (uint8_t ch = 0u; ch < 4u; ++ch) {
                if ((mask & (1u << ch)) && (s1 & (uint8_t)(0x03u << (ch * 2u)))) {
                    faults |= FUXI_FLASH_FAULT_SHORT_CIRCUIT;
                }
            }
        }
        if (s2 & (FUXI_FLASH4_STS2_OTST1 | FUXI_FLASH4_STS2_OTST2 | FUXI_FLASH4_STS2_BOB_THM_OVERLOAD)) {
            faults |= FUXI_FLASH_FAULT_OVER_TEMP;
        }
        if (s2 & FUXI_FLASH4_STS2_BOB_THM_OVERLOAD) {
            faults |= FUXI_FLASH_FAULT_BOB_OVERLOAD;
        }
        if (s2 & (FUXI_FLASH4_STS2_BCL_IBAT | FUXI_FLASH4_STS2_BOB_ILIM_S1 | FUXI_FLASH4_STS2_BOB_ILIM_S2)) {
            faults |= FUXI_FLASH_FAULT_OVER_CURRENT;
        }
        if (s2 & FUXI_FLASH4_STS2_VPH_LOW) {
            faults |= FUXI_FLASH_FAULT_VPH_LOW;
        }
        for (uint8_t ch = 0u; ch < 4u; ++ch) {
            if ((mask & (1u << ch)) && (s3 & (uint8_t)(1u << (ch * 2u)))) {
                faults |= FUXI_FLASH_FAULT_TIMEOUT;
            }
        }
    } else {
        if (s1) {
            for (uint8_t ch = 0u; ch < 3u; ++ch) {
                if ((mask & (1u << ch)) && (s1 & (uint8_t)(0x03u << (ch * 2u)))) {
                    faults |= FUXI_FLASH_FAULT_SHORT_CIRCUIT;
                }
            }
        }
        if (s2 & (FUXI_FLASH3_STS2_OTST1 | FUXI_FLASH3_STS2_OTST2 |
                  FUXI_FLASH3_STS2_OTST3 | FUXI_FLASH3_STS2_BOB_THM_OVERLOAD)) {
            faults |= FUXI_FLASH_FAULT_OVER_TEMP;
        }
        if (s2 & FUXI_FLASH3_STS2_BOB_THM_OVERLOAD) {
            faults |= FUXI_FLASH_FAULT_BOB_OVERLOAD;
        }
        if (s2 & (FUXI_FLASH3_STS2_BCL_IBAT | FUXI_FLASH3_STS2_BOB_ILIM_S1 | FUXI_FLASH3_STS2_BOB_ILIM_S2)) {
            faults |= FUXI_FLASH_FAULT_OVER_CURRENT;
        }
        if (s2 & FUXI_FLASH3_STS2_VPH_DROOP) {
            faults |= FUXI_FLASH_FAULT_VPH_LOW;
        }
        if (s3 & mask) {
            faults |= FUXI_FLASH_FAULT_TIMEOUT;
        }
    }
    if (int_rt & FUXI_FLASH_IRQ_FAULT_BIT) {
        faults |= FUXI_FLASH_FAULT_IRQ_LATCHED;
    }
    return faults;
}

static inline int fuxi_flash_read_status(fuxi_flash_dev_t *d) {
    if (!d || !d->bus.read8 || !d->max_channels) return -22;
    uint8_t s1 = 0u, s2 = 0u, s3 = 0u, rt = 0u;
    int rc = d->bus.read8(d->bus.ctx, fuxi_flash_reg_status1(d), &s1);
    if (!rc) rc = d->bus.read8(d->bus.ctx, fuxi_flash_reg_status2(d), &s2);
    if (!rc) rc = d->bus.read8(d->bus.ctx, fuxi_flash_reg_status3(d), &s3);
    if (!rc) (void)d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_INT_RT_STS, &rt);
    if (!rc) {
        d->last_status1 = s1;
        d->last_status2 = s2;
        d->last_status3 = s3;
        d->last_int_rt_sts = rt;
        d->fault_flags = fuxi_flash_decode_faults(d, s1, s2, s3, rt, d->active_mask ? d->active_mask : d->chan_mask);
    } else {
        d->errors++;
    }
    return rc;
}

static inline int fuxi_flash_lmh_set(fuxi_flash_dev_t *d, uint8_t enable) {
    if (!d || !d->bus.write8) return -22;
    if (d->max_channels != 4u) return 0; // LMH 0x65 exists on 4-ch MVFLASH (PM8550/PM8350C)
    const uint8_t want = enable ? 1u : 0u;
    if (want == d->lmh_active) return 0;
    const uint8_t val = want ? FUXI_FLASH_LMH_MITIGATION_EN_BIT : 0x00u;
    int rc = d->bus.write8(d->bus.ctx, FUXI_FLASH4_REG_MITIGATION_SW, val);
    if (rc) { d->errors++; return rc; }
    d->lmh_active = want;
    if (want && d->bus.delay_us) {
        // MiCode leds-qti-flash.c:738: wait 500 us for LMH mitigation to take effect before strobing
        d->bus.delay_us(d->bus.ctx, FUXI_FLASH_LMH_SETTLE_US);
    }
    return 0;
}

// Probe PMIC over-temperature derate limit (OTST1/OTST2) by caching default thresholds,
// temporarily programming lowest thresholds, reading STATUS2, and ALWAYS restoring defaults
// (combining MiCode leds-qti-flash.c:1024-1065 + mainline leds-qcom-flash.c:242-334).
static inline int fuxi_flash_probe_thermal_cap_ma(fuxi_flash_dev_t *d, uint32_t *cap_ma_out) {
    if (!d || !d->bus.read8 || !d->bus.write8 || !d->max_channels) return -22;
    uint32_t cap = FUXI_FLASH_MAX_TOTAL_MA;

    if (d->max_channels == 4u) {
        uint8_t orig1 = 0u, orig2 = 0u, sts2 = 0u;
        int rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_THERMAL_OTST1_CFG1, &orig1);
        if (rc) { d->errors++; return rc; }
        rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_THERMAL_OTST2_CFG1, &orig2);
        if (rc) { d->errors++; return rc; }

        // Live leds-qti-flash.ko @0x8f4-0x920: rev==1 -> 0x10 (low3=0), rev!=1 -> 0x13 (low3=3).
        const uint8_t min1 = (d->revision == FUXI_FLASH_REV_4CH_2P0)
            ? FUXI_FLASH4_V2_OTST1_THRSH_MIN
            : FUXI_FLASH4_V1_OTST1_THRSH_MIN;
        rc = fuxi_flash_masked_write(d, FUXI_FLASH4_REG_THERMAL_OTST1_CFG1,
                                     FUXI_FLASH_THERMAL_THRSH_MASK, min1);
        if (rc) return rc;

        rc = fuxi_flash_masked_write(d, FUXI_FLASH4_REG_THERMAL_OTST2_CFG1,
                                     FUXI_FLASH_THERMAL_THRSH_MASK, FUXI_FLASH4_OTST2_THRSH_MIN);
        if (!rc) {
            rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_STATUS2, &sts2);
            if (rc) d->errors++;
        }

        // Always restore original thresholds.
        int rc_r1 = fuxi_flash_masked_write(d, FUXI_FLASH4_REG_THERMAL_OTST1_CFG1,
                                            FUXI_FLASH_THERMAL_THRSH_MASK, orig1);
        int rc_r2 = fuxi_flash_masked_write(d, FUXI_FLASH4_REG_THERMAL_OTST2_CFG1,
                                            FUXI_FLASH_THERMAL_THRSH_MASK, orig2);
        if (rc) return rc;
        if (rc_r1) return rc_r1;
        if (rc_r2) return rc_r2;

        d->last_status2 = sts2;
        if (sts2 & FUXI_FLASH4_STS2_BOB_THM_OVERLOAD) {
            cap = 0u;
        } else if (sts2 & FUXI_FLASH4_STS2_OTST1) {
            cap = d->thermal_derate_otst1_ma ? d->thermal_derate_otst1_ma : FUXI_FLASH_THERMAL_DERATE0_MA;
        } else if (sts2 & FUXI_FLASH4_STS2_OTST2) {
            cap = d->thermal_derate_otst2_ma ? d->thermal_derate_otst2_ma : FUXI_FLASH_THERMAL_DERATE1_MA;
        }
    } else {
        uint8_t orig1 = 0u, orig2 = 0u, orig3 = 0u, sts2 = 0u;
        int rc = d->bus.read8(d->bus.ctx, FUXI_FLASH3_REG_THERM_THRSH1, &orig1);
        if (!rc) rc = d->bus.read8(d->bus.ctx, FUXI_FLASH3_REG_THERM_THRSH2, &orig2);
        if (!rc) rc = d->bus.read8(d->bus.ctx, FUXI_FLASH3_REG_THERM_THRSH3, &orig3);
        if (rc) { d->errors++; return rc; }

        rc = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH1,
                                     FUXI_FLASH_THERMAL_THRSH_MASK, FUXI_FLASH3_OTST_THRSH_MIN);
        if (!rc) rc = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH2,
                                              FUXI_FLASH_THERMAL_THRSH_MASK, FUXI_FLASH3_OTST_THRSH_MIN);
        if (!rc) rc = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH3,
                                              FUXI_FLASH_THERMAL_THRSH_MASK, FUXI_FLASH3_OTST_THRSH_MIN);
        if (!rc) {
            rc = d->bus.read8(d->bus.ctx, FUXI_FLASH3_REG_STATUS2, &sts2);
            if (rc) d->errors++;
        }
        int rc_r1 = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH1, FUXI_FLASH_THERMAL_THRSH_MASK, orig1);
        int rc_r2 = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH2, FUXI_FLASH_THERMAL_THRSH_MASK, orig2);
        int rc_r3 = fuxi_flash_masked_write(d, FUXI_FLASH3_REG_THERM_THRSH3, FUXI_FLASH_THERMAL_THRSH_MASK, orig3);
        if (rc) return rc;
        if (rc_r1) return rc_r1;
        if (rc_r2) return rc_r2;
        if (rc_r3) return rc_r3;

        d->last_status2 = sts2;
        if (sts2 & FUXI_FLASH3_STS2_BOB_THM_OVERLOAD) cap = 0u;
        else if (sts2 & FUXI_FLASH3_STS2_OTST3) cap = FUXI_FLASH_THERMAL_DERATE0_MA;
        else if (sts2 & FUXI_FLASH3_STS2_OTST2) cap = FUXI_FLASH_THERMAL_DERATE1_MA;
        else if (sts2 & FUXI_FLASH3_STS2_OTST1) cap = FUXI_FLASH3_OTST1_MA;
    }

    d->hw_thermal_cap_ma = cap;
    if (cap_ma_out) *cap_ma_out = cap;
    return 0;
}

// ---------------------------------------------------------------------------
// Safe shutdown & fault recovery
// ---------------------------------------------------------------------------
// Safe shutoff order (MiCode qti_flash_switch_disable + qti_flash_led_strobe(0)):
//   1. Destrobe CHAN_EN (all valid channels -> 0)
//   2. Clear LMH mitigation 0x65 (if active or forced)
//   3. Zero ITARGET(ch) & disable SAFETY_TIMER(ch) on all channels
//   4. Disable MODULE_EN (0x46 -> 0x00)
static inline int fuxi_flash_shutdown(fuxi_flash_dev_t *d) {
    if (!d || !d->bus.write8 || !d->max_channels) return -22;
    const uint8_t vmask = fuxi_flash_valid_mask(d);
    int rc = 0;

    if (d->bus.read8) {
        rc = fuxi_flash_masked_write(d, fuxi_flash_reg_chan_en(d), vmask, 0x00u);
    } else {
        rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_chan_en(d), 0x00u);
        if (rc) d->errors++;
    }
    if (rc) return rc;

    if (d->max_channels == 4u) {
        rc = d->bus.write8(d->bus.ctx, FUXI_FLASH4_REG_MITIGATION_SW, 0x00u);
        if (rc) { d->errors++; return rc; }
        d->lmh_active = 0u;
    }

    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (d->bus.read8) {
            rc = fuxi_flash_masked_write(d, fuxi_flash_reg_itarget(d, ch), FUXI_FLASH_ITARGET_MASK, 0x00u);
        } else {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), 0x00u);
            if (rc) d->errors++;
        }
        if (rc) return rc;

        rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_timer(d, ch), 0x00u);
        if (rc) { d->errors++; return rc; }
        d->chan_ma[ch] = 0u;
    }

    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_module_en(d), 0x00u);
    if (rc) { d->errors++; return rc; }

    d->module_en = 0u;
    d->active_mask = 0u;
    d->mode = (uint8_t)FUXI_FLASH_MODE_OFF;
    d->total_ma = 0u;
    d->current_level_milli = 0u;
    d->current_ua_per_chan = 0u;
    d->torch_step = 0u;
    d->strobe_duration_ms = 0u;
    d->saved_torch_active = 0u;
    for (uint8_t ch = 0u; ch < FUXI_FLASH_MAX_CHANS; ++ch) d->saved_torch_chan_ma[ch] = 0u;
    return 0;
}

static inline int fuxi_flash_clear_faults(fuxi_flash_dev_t *d) {
    if (!d || !d->bus.write8 || !d->bus.read8 || !d->max_channels) return -22;
    int rc = fuxi_flash_shutdown(d);
    if (rc) return rc;
    rc = d->bus.write8(d->bus.ctx, FUXI_FLASH_REG_INT_LATCHED_CLR, FUXI_FLASH_IRQ_ALL_MASK);
    if (rc) { d->errors++; return rc; }
    return fuxi_flash_read_status(d);
}

// ---------------------------------------------------------------------------
// Probe & hardware initialization
// ---------------------------------------------------------------------------
static inline int fuxi_flash_probe_and_init(fuxi_flash_dev_t *d, uint8_t desired_chan_mask) {
    if (!d || !d->bus.read8 || !d->bus.write8) return -22;
    uint8_t rev = 0u, type = 0u, subtype = 0u;
    int rc = d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_TYPE, &type);
    if (rc) { d->errors++; return rc; }
    rc = d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_SUBTYPE, &subtype);
    if (rc) { d->errors++; return rc; }
    (void)d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_REVISION1, &rev);

    d->revision = rev;
    d->periph_type = type;
    d->periph_subtype = subtype;
    if (type != FUXI_FLASH_TYPE_VAL) {
        d->errors++;
        return -19;
    }
    if (subtype == FUXI_FLASH_SUBTYPE_4CH) {
        d->max_channels = 4u;
    } else if (subtype == FUXI_FLASH_SUBTYPE_3CH_PMI8998 || subtype == FUXI_FLASH_SUBTYPE_3CH_PM8150) {
        d->max_channels = 3u;
    } else {
        d->errors++;
        return -95;
    }

    const uint8_t valid_mask = fuxi_flash_valid_mask(d);
    d->chan_mask = desired_chan_mask & valid_mask;
    if (!d->chan_mask) d->chan_mask = FUXI_FLASH_DEFAULT_CHAN_MASK & valid_mask;

    d->thermal_derate_otst1_ma = FUXI_FLASH_THERMAL_DERATE0_MA;
    d->thermal_derate_otst2_ma = FUXI_FLASH_THERMAL_DERATE1_MA;
    d->hw_thermal_cap_ma = FUXI_FLASH_MAX_TOTAL_MA;
    d->sw_thermal_level = 0u;
    d->sw_thermal_flash_cap_ma = FUXI_FLASH_MAX_TOTAL_MA;
    d->sw_thermal_torch_ch_cap_ma = FUXI_FLASH_DT_MAX_TORCH_MA;
    d->warm_permille = FUXI_FLASH_CCT_SYMMETRIC;

    // Initialize SW strobe config safely via masked write (preserving polarity/trigger bits[1:0])
    // matching MiCode qti_flash_led_setup (leds-qti-flash.c:1358-1375).
    const uint8_t strobe_mask = (d->max_channels == 4u) ? FUXI_FLASH4_STROBE_MASK : FUXI_FLASH3_STROBE_MASK;
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        rc = fuxi_flash_masked_write(d, fuxi_flash_reg_strobe(d, ch), strobe_mask, FUXI_FLASH_STROBE_SW);
        if (rc) return rc;
    }

    rc = fuxi_flash_shutdown(d);
    if (rc) return rc;
    (void)d->bus.write8(d->bus.ctx, FUXI_FLASH_REG_INT_LATCHED_CLR, FUXI_FLASH_IRQ_ALL_MASK);
    (void)fuxi_flash_read_status(d);
    d->ready = 1u;
    return 0;
}

// ---------------------------------------------------------------------------
// Internal channel programming engine (torch & flash strobe)
// ---------------------------------------------------------------------------
static inline int fuxi_flash_program_channels(fuxi_flash_dev_t *d,
                                              const uint32_t req_ch_ma[FUXI_FLASH_MAX_CHANS],
                                              uint8_t is_flash,
                                              uint32_t duration_ms) {
    if (!d || !d->ready || !d->bus.write8 || !d->bus.read8) return -19;

    const uint8_t vmask = fuxi_flash_valid_mask(d);
    const uint32_t per_ch_hw_max = is_flash ? FUXI_FLASH_DT_MAX_FLASH_MA : FUXI_FLASH_DT_MAX_TORCH_MA;
    const uint32_t per_ch_sw_max = is_flash ? d->sw_thermal_flash_cap_ma : d->sw_thermal_torch_ch_cap_ma;
    const uint32_t per_ch_cap = (per_ch_hw_max < per_ch_sw_max) ? per_ch_hw_max : per_ch_sw_max;

    uint32_t ch_ma[FUXI_FLASH_MAX_CHANS] = {0u, 0u, 0u, 0u};
    uint8_t active_mask = 0u;
    uint32_t raw_req_sum = 0u;
    uint32_t total_req = 0u;
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (!(vmask & (1u << ch)) || req_ch_ma[ch] == 0u) continue;
        raw_req_sum += req_ch_ma[ch];
        uint32_t v = req_ch_ma[ch];
        if (v > per_ch_cap) v = per_ch_cap;
        if (v == 0u) continue;
        ch_ma[ch] = v;
        active_mask |= (uint8_t)(1u << ch);
        total_req += v;
    }

    if (raw_req_sum == 0u) {
        int rc = fuxi_flash_shutdown(d);
        if (!rc) {
            d->updates_ok++;
            (void)fuxi_flash_read_status(d);
        }
        return rc;
    }

    if (active_mask == 0u || total_req == 0u) {
        (void)fuxi_flash_shutdown(d);
        return -11; // -EAGAIN: caller requested light, but thermal ceiling clamped to 0 mA
    }

    // Check pre-existing critical faults (short-circuit on active ch, VPH_LOW, BOB thermal overload).
    int rc = fuxi_flash_read_status(d);
    if (rc) return rc;
    const uint8_t pre_faults = fuxi_flash_decode_faults(d, d->last_status1, d->last_status2,
                                                        d->last_status3, d->last_int_rt_sts, active_mask);
    d->fault_flags = pre_faults;
    if (pre_faults & (FUXI_FLASH_FAULT_SHORT_CIRCUIT | FUXI_FLASH_FAULT_BOB_OVERLOAD)) {
        (void)fuxi_flash_shutdown(d);
        d->errors++;
        return -5; // -EIO: hardware short or BOB thermal overload
    }
    if (pre_faults & FUXI_FLASH_FAULT_VPH_LOW) {
        (void)fuxi_flash_shutdown(d);
        d->errors++;
        return -11; // -EAGAIN: VPH under-voltage droop
    }

    // Probe HW OTST1/OTST2 thermal cap (restoring default thresholds) & intersect with SW/total caps.
    uint32_t hw_cap = FUXI_FLASH_MAX_TOTAL_MA;
    rc = fuxi_flash_probe_thermal_cap_ma(d, &hw_cap);
    if (rc) return rc;

    uint32_t eff_total_cap = FUXI_FLASH_MAX_TOTAL_MA;
    if (hw_cap < eff_total_cap) eff_total_cap = hw_cap;
    if (d->sw_thermal_flash_cap_ma < eff_total_cap) eff_total_cap = d->sw_thermal_flash_cap_ma;
    if (!is_flash && d->sw_thermal_torch_ch_cap_ma == 0u) eff_total_cap = 0u;

    if (eff_total_cap == 0u) {
        (void)fuxi_flash_shutdown(d);
        return -11; // -EAGAIN: thermally throttled to 0 mA
    }

    // Proportionally scale active channels if combined total exceeds eff_total_cap (preserves CCT ratio & symmetry).
    if (total_req > eff_total_cap) {
        uint32_t scaled_sum = 0u;
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            if (!ch_ma[ch]) continue;
            uint32_t s = (uint32_t)(((uint64_t)ch_ma[ch] * eff_total_cap) / total_req);
            ch_ma[ch] = s;
            scaled_sum += s;
        }
        // Distribute any integer truncation remainder symmetrically/fairly without exceeding cap.
        uint32_t rem = (eff_total_cap > scaled_sum) ? (eff_total_cap - scaled_sum) : 0u;
        for (uint8_t ch = 0u; ch < d->max_channels && rem > 0u; ++ch) {
            if (active_mask & (1u << ch)) {
                ch_ma[ch]++;
                rem--;
            }
        }
        // Prune any channel that scaled down to 0 mA.
        active_mask = 0u;
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            if (ch_ma[ch] > 0u) active_mask |= (uint8_t)(1u << ch);
        }
        if (!active_mask) {
            (void)fuxi_flash_shutdown(d);
            return -11;
        }
    }

    // If changing mode (e.g. torch <-> flash where IRESOLUTION changes), destrobe first to prevent
    // transient 2.5x current spikes while IRESOLUTION/ITARGET are being updated.
    const uint8_t target_mode = is_flash ? (uint8_t)FUXI_FLASH_MODE_STROBE : (uint8_t)FUXI_FLASH_MODE_TORCH;
    if (d->active_mask && (d->mode != target_mode || is_flash)) {
        rc = fuxi_flash_masked_write(d, fuxi_flash_reg_chan_en(d), vmask, 0x00u);
        if (rc) return rc;
        d->active_mask = 0u;
    }

    const uint32_t ires_ua = is_flash ? FUXI_FLASH_FLASH_IRES_UA : FUXI_FLASH_TORCH_IRES_UA;
    const uint8_t timer_reg = is_flash ? fuxi_flash_encode_timer_ms(duration_ms) : 0x00u;
    const uint8_t strobe_mask = (d->max_channels == 4u) ? FUXI_FLASH4_STROBE_MASK : FUXI_FLASH3_STROBE_MASK;

    // Configure IRESOLUTION via masked write (4-ch: 1=5mA, 0=12.5mA; 3-ch: 3=5mA, 0=12.5mA).
    uint8_t ires_mask = 0u, ires_val = 0u;
    if (d->max_channels == 4u) {
        for (uint8_t ch = 0u; ch < 4u; ++ch) {
            if (active_mask & (1u << ch)) {
                ires_mask |= (uint8_t)(1u << ch);
                if (!is_flash) ires_val |= (uint8_t)(1u << ch);
            }
        }
    } else {
        for (uint8_t ch = 0u; ch < 3u; ++ch) {
            if (active_mask & (1u << ch)) {
                ires_mask |= (uint8_t)(0x03u << (ch * 2u));
                if (!is_flash) ires_val |= (uint8_t)(0x03u << (ch * 2u));
            }
        }
    }
    rc = fuxi_flash_masked_write(d, fuxi_flash_reg_ires(d), ires_mask, ires_val);
    if (rc) return rc;

    // Program per-channel SAFETY_TIMER, STROBE_CTRL (masked 0x74/0x04), and ITARGET (masked 0x7F).
    uint32_t actual_total_ma = 0u;
    uint32_t first_active_ua = 0u;
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (active_mask & (1u << ch)) {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_timer(d, ch), timer_reg);
            if (rc) { d->errors++; return rc; }

            rc = fuxi_flash_masked_write(d, fuxi_flash_reg_strobe(d, ch), strobe_mask, FUXI_FLASH_STROBE_SW);
            if (rc) return rc;

            uint8_t code = fuxi_flash_itarget_code_for_ires(ch_ma[ch] * 1000u, ires_ua);
            uint32_t actual_ua = fuxi_flash_code_to_ua(code, ires_ua);
            uint32_t actual_ma = (actual_ua + 500u) / 1000u;
            // Ensure rounding up to the nearest step never exceeds the effective total/thermal ceiling.
            while (code > 0u && (actual_total_ma + actual_ma) > eff_total_cap) {
                code--;
                actual_ua = fuxi_flash_code_to_ua(code, ires_ua);
                actual_ma = (actual_ua + 500u) / 1000u;
            }
            rc = fuxi_flash_masked_write(d, fuxi_flash_reg_itarget(d, ch), FUXI_FLASH_ITARGET_MASK, code);
            if (rc) return rc;

            d->chan_ma[ch] = actual_ma;
            actual_total_ma += actual_ma;
            if (!first_active_ua) first_active_ua = actual_ua;
        } else {
            rc = fuxi_flash_masked_write(d, fuxi_flash_reg_itarget(d, ch), FUXI_FLASH_ITARGET_MASK, 0x00u);
            if (rc) return rc;
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_timer(d, ch), 0x00u);
            if (rc) { d->errors++; return rc; }
            d->chan_ma[ch] = 0u;
        }
    }

    // LMH mitigation: MUST enable 0x65 + 500 us settle delay BEFORE strobing when flash total >= 1000 mA
    // (MiCode leds-qti-flash.c:732-743).
    if (is_flash && actual_total_ma >= FUXI_FLASH_LMH_TRIGGER_MA) {
        rc = fuxi_flash_lmh_set(d, 1u);
        if (rc) return rc;
    } else if (d->lmh_active) {
        rc = fuxi_flash_lmh_set(d, 0u);
        if (rc) return rc;
    }

    // Enable module then strobe active channels (MiCode qti_flash_led_strobe).
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_module_en(d), FUXI_FLASH_MODULE_EN_BIT);
    if (rc) { d->errors++; return rc; }
    d->module_en = 1u;

    rc = fuxi_flash_masked_write(d, fuxi_flash_reg_chan_en(d), vmask, active_mask);
    if (rc) return rc;

    d->active_mask = active_mask;
    d->mode = target_mode;
    d->total_ma = actual_total_ma;
    d->current_ua_per_chan = first_active_ua;
    if (is_flash) {
        uint32_t eff_dur = duration_ms ? duration_ms : FUXI_FLASH_DT_DEFAULT_DURATION_MS;
        if (eff_dur < FUXI_FLASH_DT_MIN_DURATION_MS) eff_dur = FUXI_FLASH_DT_MIN_DURATION_MS;
        if (eff_dur > FUXI_FLASH_DT_MAX_DURATION_MS) eff_dur = FUXI_FLASH_DT_MAX_DURATION_MS;
        d->strobe_duration_ms = eff_dur;
    } else {
        d->strobe_duration_ms = 0u;
    }
    d->updates_ok++;
    (void)fuxi_flash_read_status(d);
    return 0;
}

// ---------------------------------------------------------------------------
// Public Torch & Camera Flash Strobe operations
// ---------------------------------------------------------------------------

// Apply explicit per-channel torch currents (mA). Rejected with -16 (-EBUSY) while camera strobe is active.
static inline int fuxi_flash_set_torch_channels(fuxi_flash_dev_t *d,
                                                const uint32_t ch_ma[FUXI_FLASH_MAX_CHANS]) {
    if (!d || !d->ready) return -19;
    if (d->mode == FUXI_FLASH_MODE_STROBE) return -16; // Camera strobe has priority over torch
    int rc = fuxi_flash_program_channels(d, ch_ma, 0u, 0u);
    if (!rc) {
        if (d->total_ma == 0u) {
            d->current_level_milli = 0u;
            d->torch_step = 0u;
        }
    }
    return rc;
}

// Set standalone torch with level_milli [0..1000] and warm/cold split warm_permille [0..1000] (500=symmetric).
static inline int fuxi_flash_set_torch_cct(fuxi_flash_dev_t *d, uint32_t level_milli, uint32_t warm_permille) {
    if (!d || !d->ready) return -19;
    if (d->mode == FUXI_FLASH_MODE_STROBE) return -16; // Camera strobe priority
    if (level_milli == 0u) {
        int rc = fuxi_flash_shutdown(d);
        if (!rc) {
            d->updates_ok++;
            (void)fuxi_flash_read_status(d);
        }
        return rc;
    }
    if (level_milli > FUXI_FLASH_LEVEL_MAX) level_milli = FUXI_FLASH_LEVEL_MAX;
    if (warm_permille > FUXI_FLASH_CCT_MAX) warm_permille = FUXI_FLASH_CCT_MAX;

    const uint32_t per_ch_ua = fuxi_flash_torch_ua_for_level(level_milli);
    const uint32_t per_ch_ma = per_ch_ua / 1000u;

    uint32_t ch_ma[FUXI_FLASH_MAX_CHANS] = {0u, 0u, 0u, 0u};
    const uint8_t mask = d->chan_mask;
    if ((mask & 0x03u) == 0x03u) {
        // Dual-channel CCT split across ch0 (primary/cold) and ch1 (secondary/warm).
        // Total target equals 2 * per_ch_ma; warm_permille=500 -> exact symmetric (per_ch_ma, per_ch_ma).
        uint32_t c0 = 0u, c1 = 0u;
        fuxi_flash_split_cct(per_ch_ma * 2u, warm_permille, &c0, &c1);
        // Quantize to 5 mA step when non-zero; cap each channel to continuous safe max (2*max? no, DT/CIT safe cap).
        if (c0 > FUXI_FLASH_CIT_TORCH_MAX_MA) c0 = FUXI_FLASH_CIT_TORCH_MAX_MA;
        if (c1 > FUXI_FLASH_CIT_TORCH_MAX_MA) c1 = FUXI_FLASH_CIT_TORCH_MAX_MA;
        ch_ma[0] = c0;
        ch_ma[1] = c1;
        for (uint8_t ch = 2u; ch < d->max_channels; ++ch) {
            if (mask & (1u << ch)) ch_ma[ch] = per_ch_ma;
        }
    } else {
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            if (mask & (1u << ch)) ch_ma[ch] = per_ch_ma;
        }
    }

    int rc = fuxi_flash_program_channels(d, ch_ma, 0u, 0u);
    if (!rc) {
        d->current_level_milli = level_milli;
        d->torch_step = (uint8_t)fuxi_flash_torch_step_for_level(level_milli);
        d->warm_permille = warm_permille;
    }
    return rc;
}

// Symmetric dual-channel torch level [0..1000] (backwards compatible with original FuxiFlashCore.h).
static inline int fuxi_flash_set_torch_level(fuxi_flash_dev_t *d, uint32_t level_milli) {
    return fuxi_flash_set_torch_cct(d, level_milli, FUXI_FLASH_CCT_SYMMETRIC);
}

// iOS Control Center 4-step standalone torch helper (0=off, 1..4=brightness steps).
static inline int fuxi_flash_set_torch_step(fuxi_flash_dev_t *d, uint32_t step) {
    return fuxi_flash_set_torch_level(d, fuxi_flash_torch_level_for_step(step));
}

// Save active torch state if a camera flash strobe preempts an active standalone torch.
static inline void fuxi_flash_save_preempted_torch(fuxi_flash_dev_t *d) {
    if (!d || d->mode != FUXI_FLASH_MODE_TORCH || d->active_mask == 0u) return;
    d->saved_torch_active = 1u;
    d->saved_torch_level_milli = d->current_level_milli;
    d->saved_torch_warm_permille = d->warm_permille;
    for (uint8_t ch = 0u; ch < FUXI_FLASH_MAX_CHANS; ++ch) {
        d->saved_torch_chan_ma[ch] = d->chan_ma[ch];
    }
}

// Hardware-timed camera flash strobe with independent per-channel currents (mA).
// Preempts any active torch, enforces per-ch 1500 mA AND combined 2000 mA cap, OTST1/2 thermal derate,
// and enables LMH mitigation 0x65 + 500 us delay when total >= 1000 mA.
static inline int fuxi_flash_trigger_strobe_channels(fuxi_flash_dev_t *d,
                                                     const uint32_t ch_ma[FUXI_FLASH_MAX_CHANS],
                                                     uint32_t duration_ms) {
    if (!d || !d->ready) return -19;
    uint32_t sum = 0u;
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) sum += ch_ma[ch];
    if (sum == 0u) return fuxi_flash_shutdown(d);

    fuxi_flash_save_preempted_torch(d);
    return fuxi_flash_program_channels(d, ch_ma, 1u, duration_ms);
}

// Camera flash strobe with total current (mA) split by warm_permille [0..1000] (500 = symmetric).
static inline int fuxi_flash_trigger_strobe_cct(fuxi_flash_dev_t *d, uint32_t total_ma,
                                                uint32_t warm_permille, uint32_t duration_ms) {
    if (!d || !d->ready) return -19;
    if (total_ma == 0u) return fuxi_flash_shutdown(d);
    if (total_ma > FUXI_FLASH_MAX_TOTAL_MA) total_ma = FUXI_FLASH_MAX_TOTAL_MA;

    uint32_t ch_ma[FUXI_FLASH_MAX_CHANS] = {0u, 0u, 0u, 0u};
    const uint8_t mask = d->chan_mask;
    if ((mask & 0x03u) == 0x03u) {
        fuxi_flash_split_cct(total_ma, warm_permille, &ch_ma[0], &ch_ma[1]);
    } else {
        uint8_t n = 0u;
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            if (mask & (1u << ch)) n++;
        }
        if (n == 0u) return -22;
        const uint32_t each = total_ma / n;
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            if (mask & (1u << ch)) ch_ma[ch] = each;
        }
    }
    int rc = fuxi_flash_trigger_strobe_channels(d, ch_ma, duration_ms);
    if (!rc) d->warm_permille = (warm_permille > FUXI_FLASH_CCT_MAX) ? FUXI_FLASH_CCT_MAX : warm_permille;
    return rc;
}

// Symmetric camera flash strobe (per-channel mA across d->chan_mask, combined total capped at 2000 mA).
static inline int fuxi_flash_trigger_strobe(fuxi_flash_dev_t *d, uint32_t current_ma, uint32_t duration_ms) {
    if (!d || !d->ready) return -19;
    if (current_ma == 0u) return fuxi_flash_shutdown(d);
    if (current_ma > FUXI_FLASH_DT_MAX_FLASH_MA) current_ma = FUXI_FLASH_DT_MAX_FLASH_MA;

    uint32_t ch_ma[FUXI_FLASH_MAX_CHANS] = {0u, 0u, 0u, 0u};
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (d->chan_mask & (1u << ch)) ch_ma[ch] = current_ma;
    }
    return fuxi_flash_trigger_strobe_channels(d, ch_ma, duration_ms);
}

// Complete an active camera strobe: destrobe, clear LMH 0x65, disable timers, and optionally
// restore a standalone torch that was preempted by the strobe.
static inline int fuxi_flash_strobe_complete(fuxi_flash_dev_t *d, uint8_t restore_torch) {
    if (!d || !d->ready) return -19;
    const uint8_t had_torch = d->saved_torch_active;
    const uint32_t saved_lvl = d->saved_torch_level_milli;
    const uint32_t saved_warm = d->saved_torch_warm_permille;
    uint32_t saved_ch[FUXI_FLASH_MAX_CHANS];
    for (uint8_t ch = 0u; ch < FUXI_FLASH_MAX_CHANS; ++ch) saved_ch[ch] = d->saved_torch_chan_ma[ch];

    int rc = fuxi_flash_shutdown(d);
    if (rc) return rc;

    if (restore_torch && had_torch) {
        if (saved_lvl > 0u) {
            return fuxi_flash_set_torch_cct(d, saved_lvl, saved_warm);
        }
        return fuxi_flash_set_torch_channels(d, saved_ch);
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Software thermal pressure integration (iOS OSThermalPressureLevel 0..4)
// ---------------------------------------------------------------------------
static inline int fuxi_flash_apply_sw_thermal_level(fuxi_flash_dev_t *d, uint32_t thermal_level) {
    if (!d) return -22;
    if (thermal_level > 4u) thermal_level = 4u;
    d->sw_thermal_level = (uint8_t)thermal_level;

    switch (thermal_level) {
    case 0u: // Nominal
        d->sw_thermal_flash_cap_ma = FUXI_FLASH_MAX_TOTAL_MA;
        d->sw_thermal_torch_ch_cap_ma = FUXI_FLASH_DT_MAX_TORCH_MA;
        break;
    case 1u: // Moderate
        d->sw_thermal_flash_cap_ma = FUXI_FLASH_DT_MAX_FLASH_MA;
        d->sw_thermal_torch_ch_cap_ma = 120u;
        break;
    case 2u: // Heavy (aligns with OTST2 500 mA flash & Xiaomi 90 mA/ch torch)
        d->sw_thermal_flash_cap_ma = d->thermal_derate_otst2_ma ? d->thermal_derate_otst2_ma : FUXI_FLASH_THERMAL_DERATE1_MA;
        d->sw_thermal_torch_ch_cap_ma = FUXI_FLASH_CAM_TORCH_DEFAULT_MA;
        break;
    case 3u: // Trapping: shut down continuous torch, cap flash to OTST1 200 mA
        d->sw_thermal_flash_cap_ma = d->thermal_derate_otst1_ma ? d->thermal_derate_otst1_ma : FUXI_FLASH_THERMAL_DERATE0_MA;
        d->sw_thermal_torch_ch_cap_ma = 0u;
        break;
    default: // Sleeping / Critical: shut down all flash & torch
        d->sw_thermal_flash_cap_ma = 0u;
        d->sw_thermal_torch_ch_cap_ma = 0u;
        break;
    }

    if (!d->ready || d->mode == FUXI_FLASH_MODE_OFF) return 0;

    if (d->mode == FUXI_FLASH_MODE_TORCH) {
        if (d->sw_thermal_torch_ch_cap_ma == 0u) {
            return fuxi_flash_shutdown(d);
        }
        // Re-clamp active torch if current exceeds reduced thermal ceiling.
        uint8_t needs_derate = 0u;
        uint32_t next_ch[FUXI_FLASH_MAX_CHANS] = {0u, 0u, 0u, 0u};
        for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
            next_ch[ch] = d->chan_ma[ch];
            if (next_ch[ch] > d->sw_thermal_torch_ch_cap_ma) {
                next_ch[ch] = d->sw_thermal_torch_ch_cap_ma;
                needs_derate = 1u;
            }
        }
        if (needs_derate || d->total_ma > d->sw_thermal_flash_cap_ma) {
            return fuxi_flash_program_channels(d, next_ch, 0u, 0u);
        }
    } else if (d->mode == FUXI_FLASH_MODE_STROBE && d->sw_thermal_flash_cap_ma == 0u) {
        return fuxi_flash_shutdown(d);
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif  // FUXI_FLASH_CORE_H
