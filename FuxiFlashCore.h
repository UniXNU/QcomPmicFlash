// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-C11 Qualcomm PM8550 4-channel MVFLASH LED controller core (SPMI PPID 0x1ee).
// Hardware ratings aligned to Xiaomi 13 dtbo_003.dts (qcom,flash_led@ee00):
//   flash0..3 max 1500 mA (0x5dc), safety timer up to 1280 ms (0x500), 12.5 mA (12500 uA) coarse step;
//   torch0..3 max 500 mA (0x1f4), 5 mA fine resolution, thermal derate [200, 500] mA.
#ifndef FUXI_FLASH_CORE_H
#define FUXI_FLASH_CORE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// SPMI peripheral address & IDs on SM8550 PM8550 (SID 1, base 0xee00).
#define FUXI_FLASH_PPID_PM8550          0x1eeu
#define FUXI_FLASH_REG_TYPE             0x04u
#define FUXI_FLASH_REG_SUBTYPE          0x05u
#define FUXI_FLASH_TYPE_VAL             0x18u
#define FUXI_FLASH_SUBTYPE_3CH_PMI8998  0x03u
#define FUXI_FLASH_SUBTYPE_3CH_PM8150   0x04u
#define FUXI_FLASH_SUBTYPE_4CH          0x07u

// 4-channel MVFLASH (PM8550, subtype 0x07) register map.
#define FUXI_FLASH4_REG_STATUS1         0x06u
#define FUXI_FLASH4_REG_STATUS2         0x07u
#define FUXI_FLASH4_REG_STATUS3         0x09u
#define FUXI_FLASH4_REG_CHAN_TIMER(ch)  ((uint8_t)(0x3eu + (ch)))
#define FUXI_FLASH4_REG_ITARGET(ch)     ((uint8_t)(0x42u + (ch)))
#define FUXI_FLASH4_REG_MODULE_EN       0x46u
#define FUXI_FLASH4_REG_IRESOLUTION     0x49u
#define FUXI_FLASH4_REG_CHAN_STROBE(ch) ((uint8_t)(0x4au + (ch)))
#define FUXI_FLASH4_REG_CHAN_EN         0x4eu

// 3-channel MVFLASH fallback offsets.
#define FUXI_FLASH3_REG_CHAN_TIMER(ch)  ((uint8_t)(0x40u + (ch)))
#define FUXI_FLASH3_REG_ITARGET(ch)     ((uint8_t)(0x43u + (ch)))
#define FUXI_FLASH3_REG_MODULE_EN       0x46u
#define FUXI_FLASH3_REG_IRESOLUTION     0x47u
#define FUXI_FLASH3_REG_CHAN_STROBE(ch) ((uint8_t)(0x49u + (ch)))
#define FUXI_FLASH3_REG_CHAN_EN         0x4cu

#define FUXI_FLASH_MODULE_EN_BIT        0x80u
#define FUXI_FLASH_TIMER_EN_BIT         0x80u
#define FUXI_FLASH_STROBE_SW            0x00u  // BIT(2)=0 -> SW strobe controlled by CHAN_EN
#define FUXI_FLASH_TORCH_IRES_UA        5000u  // 5 mA per step in torch fine resolution
#define FUXI_FLASH_FLASH_IRES_UA        12500u // 12.5 mA (0x30d4) per step in flash coarse resolution
#define FUXI_FLASH_ITARGET_MAX          0x7fu

// Official dtbo_003.dts hardware ratings.
#define FUXI_FLASH_DT_MAX_FLASH_MA      1500u  // qcom,max-current-ma = <0x5dc>
#define FUXI_FLASH_DT_MAX_TORCH_MA      500u   // qcom,max-current-ma = <0x1f4>
#define FUXI_FLASH_DT_MAX_DURATION_MS   1280u  // qcom,duration-ms = <0x500>
#define FUXI_FLASH_DT_MIN_DURATION_MS   10u
#define FUXI_FLASH_THERMAL_DERATE0_MA   200u   // qcom,thermal-derate-current[0] = <0xc8>
#define FUXI_FLASH_THERMAL_DERATE1_MA   500u   // qcom,thermal-derate-current[1] = <0x1f4>

// Safe thermal & electrical limits for continuous torch mode on Xiaomi 13 (fuxi).
// 15 mA..150 mA per channel (up to 300 mA total across dual channels 0+1).
#define FUXI_FLASH_TORCH_MIN_UA         15000u
#define FUXI_FLASH_TORCH_MAX_UA         150000u
#define FUXI_FLASH_LEVEL_MAX            1000u
#define FUXI_FLASH_DEFAULT_CHAN_MASK    0x03u  // Dual rear LEDs (flash0+flash1 / torch0+torch1)

typedef struct {
    void *ctx;
    int (*read8)(void *ctx, uint8_t reg, uint8_t *val);
    int (*write8)(void *ctx, uint8_t reg, uint8_t val);
} fuxi_flash_bus_t;

typedef struct {
    fuxi_flash_bus_t bus;
    uint8_t periph_type;
    uint8_t periph_subtype;
    uint8_t max_channels;
    uint8_t chan_mask;
    uint8_t ready;
    uint8_t last_status1;
    uint8_t last_status2;
    uint8_t last_status3;
    uint32_t current_level_milli;
    uint32_t current_ua_per_chan;
    uint32_t updates_ok;
    uint32_t errors;
} fuxi_flash_dev_t;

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

static inline uint32_t fuxi_flash_torch_ua_for_level(uint32_t level_milli) {
    if (level_milli == 0u) return 0u;
    if (level_milli > FUXI_FLASH_LEVEL_MAX) level_milli = FUXI_FLASH_LEVEL_MAX;
    const uint32_t span = FUXI_FLASH_TORCH_MAX_UA - FUXI_FLASH_TORCH_MIN_UA;
    uint32_t ua = FUXI_FLASH_TORCH_MIN_UA + (uint32_t)(((uint64_t)span * level_milli + 500u) / FUXI_FLASH_LEVEL_MAX);
    ua = ((ua + FUXI_FLASH_TORCH_IRES_UA / 2u) / FUXI_FLASH_TORCH_IRES_UA) * FUXI_FLASH_TORCH_IRES_UA;
    if (ua < FUXI_FLASH_TORCH_MIN_UA) ua = FUXI_FLASH_TORCH_MIN_UA;
    if (ua > FUXI_FLASH_TORCH_MAX_UA) ua = FUXI_FLASH_TORCH_MAX_UA;
    return ua;
}

static inline uint8_t fuxi_flash_itarget_code_for_ires(uint32_t ua, uint32_t ires_ua) {
    if (!ires_ua || ua < ires_ua) return 0u;
    uint32_t code = (ua / ires_ua) - 1u;
    if (code > FUXI_FLASH_ITARGET_MAX) code = FUXI_FLASH_ITARGET_MAX;
    return (uint8_t)code;
}

static inline uint8_t fuxi_flash_itarget_code(uint32_t ua) {
    return fuxi_flash_itarget_code_for_ires(ua, FUXI_FLASH_TORCH_IRES_UA);
}

static inline uint8_t fuxi_flash_encode_timer_ms(uint32_t duration_ms) {
    if (duration_ms < FUXI_FLASH_DT_MIN_DURATION_MS) duration_ms = FUXI_FLASH_DT_MIN_DURATION_MS;
    if (duration_ms > FUXI_FLASH_DT_MAX_DURATION_MS) duration_ms = FUXI_FLASH_DT_MAX_DURATION_MS;
    uint32_t code = (duration_ms / 10u) - 1u;
    if (code > 0x7fu) code = 0x7fu;
    return (uint8_t)(FUXI_FLASH_TIMER_EN_BIT | code);
}

static inline int fuxi_flash_read_status(fuxi_flash_dev_t *d) {
    if (!d || !d->bus.read8) return -22;
    uint8_t s1 = 0, s2 = 0, s3 = 0;
    int rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_STATUS1, &s1);
    if (!rc) rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_STATUS2, &s2);
    if (!rc) rc = d->bus.read8(d->bus.ctx, FUXI_FLASH4_REG_STATUS3, &s3);
    if (!rc) {
        d->last_status1 = s1;
        d->last_status2 = s2;
        d->last_status3 = s3;
    }
    return rc;
}

static inline int fuxi_flash_shutdown(fuxi_flash_dev_t *d) {
    if (!d || !d->bus.write8 || !d->max_channels) return -22;
    int rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_chan_en(d), 0x00u);
    if (rc) { d->errors++; return rc; }
    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), 0x00u);
        if (rc) { d->errors++; return rc; }
    }
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_module_en(d), 0x00u);
    if (rc) { d->errors++; return rc; }
    d->current_level_milli = 0u;
    d->current_ua_per_chan = 0u;
    return 0;
}

static inline int fuxi_flash_probe_and_init(fuxi_flash_dev_t *d, uint8_t desired_chan_mask) {
    if (!d || !d->bus.read8 || !d->bus.write8) return -22;
    uint8_t type = 0, subtype = 0;
    int rc = d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_TYPE, &type);
    if (rc) { d->errors++; return rc; }
    rc = d->bus.read8(d->bus.ctx, FUXI_FLASH_REG_SUBTYPE, &subtype);
    if (rc) { d->errors++; return rc; }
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
    const uint8_t valid_mask = (uint8_t)((1u << d->max_channels) - 1u);
    d->chan_mask = desired_chan_mask & valid_mask;
    if (!d->chan_mask) d->chan_mask = FUXI_FLASH_DEFAULT_CHAN_MASK & valid_mask;

    rc = fuxi_flash_shutdown(d);
    if (rc) return rc;
    (void)fuxi_flash_read_status(d);
    d->ready = 1u;
    return 0;
}

static inline int fuxi_flash_set_torch_level(fuxi_flash_dev_t *d, uint32_t level_milli) {
    if (!d || !d->ready || !d->bus.write8 || !d->bus.read8) return -19;
    if (level_milli == 0u) {
        int rc = fuxi_flash_shutdown(d);
        if (!rc) {
            d->updates_ok++;
            (void)fuxi_flash_read_status(d);
        }
        return rc;
    }
    if (level_milli > FUXI_FLASH_LEVEL_MAX) level_milli = FUXI_FLASH_LEVEL_MAX;
    const uint32_t ua = fuxi_flash_torch_ua_for_level(level_milli);
    const uint8_t code = fuxi_flash_itarget_code(ua);

    uint8_t ires = 0;
    int rc = d->bus.read8(d->bus.ctx, fuxi_flash_reg_ires(d), &ires);
    if (rc) { d->errors++; return rc; }
    if (d->max_channels == 4u) {
        ires = (uint8_t)((ires & 0xf0u) | d->chan_mask);
    } else {
        for (uint8_t ch = 0u; ch < 3u; ++ch) {
            if (d->chan_mask & (1u << ch)) {
                ires |= (uint8_t)(0x03u << (ch * 2u));
            }
        }
    }
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_ires(d), ires);
    if (rc) { d->errors++; return rc; }

    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (d->chan_mask & (1u << ch)) {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_timer(d, ch), 0x00u);
            if (rc) { d->errors++; return rc; }
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_strobe(d, ch), FUXI_FLASH_STROBE_SW);
            if (rc) { d->errors++; return rc; }
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), code);
            if (rc) { d->errors++; return rc; }
        } else {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), 0x00u);
            if (rc) { d->errors++; return rc; }
        }
    }

    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_module_en(d), FUXI_FLASH_MODULE_EN_BIT);
    if (rc) { d->errors++; return rc; }
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_chan_en(d), d->chan_mask);
    if (rc) { d->errors++; return rc; }

    d->current_level_milli = level_milli;
    d->current_ua_per_chan = ua;
    d->updates_ok++;
    (void)fuxi_flash_read_status(d);
    return 0;
}

/* Hardware-timed high-current flash strobe (up to 1500 mA/ch, 10..1280 ms per dtbo_003.dts, 12.5 mA step). */
static inline int fuxi_flash_trigger_strobe(fuxi_flash_dev_t *d, uint32_t current_ma, uint32_t duration_ms) {
    if (!d || !d->ready || !d->bus.write8 || !d->bus.read8) return -19;
    if (current_ma == 0u) return fuxi_flash_shutdown(d);
    if (current_ma > FUXI_FLASH_DT_MAX_FLASH_MA) current_ma = FUXI_FLASH_DT_MAX_FLASH_MA;
    const uint32_t ua = current_ma * 1000u;
    const uint8_t code = fuxi_flash_itarget_code_for_ires(ua, FUXI_FLASH_FLASH_IRES_UA);
    const uint8_t timer = fuxi_flash_encode_timer_ms(duration_ms);

    uint8_t ires = 0;
    int rc = d->bus.read8(d->bus.ctx, fuxi_flash_reg_ires(d), &ires);
    if (rc) { d->errors++; return rc; }
    if (d->max_channels == 4u) {
        /* 4ch MVFLASH: bit=0 selects 12.5 mA flash resolution. */
        ires = (uint8_t)(ires & (uint8_t)~d->chan_mask);
    } else {
        for (uint8_t ch = 0u; ch < 3u; ++ch) {
            if (d->chan_mask & (1u << ch)) {
                ires &= (uint8_t)~(0x03u << (ch * 2u));
                ires |= (uint8_t)(0x01u << (ch * 2u));
            }
        }
    }
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_ires(d), ires);
    if (rc) { d->errors++; return rc; }

    for (uint8_t ch = 0u; ch < d->max_channels; ++ch) {
        if (d->chan_mask & (1u << ch)) {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_timer(d, ch), timer);
            if (rc) { d->errors++; return rc; }
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_strobe(d, ch), FUXI_FLASH_STROBE_SW);
            if (rc) { d->errors++; return rc; }
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), code);
            if (rc) { d->errors++; return rc; }
        } else {
            rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_itarget(d, ch), 0x00u);
            if (rc) { d->errors++; return rc; }
        }
    }

    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_module_en(d), FUXI_FLASH_MODULE_EN_BIT);
    if (rc) { d->errors++; return rc; }
    rc = d->bus.write8(d->bus.ctx, fuxi_flash_reg_chan_en(d), d->chan_mask);
    if (rc) { d->errors++; return rc; }

    d->current_ua_per_chan = ((uint32_t)code + 1u) * FUXI_FLASH_FLASH_IRES_UA;
    d->updates_ok++;
    (void)fuxi_flash_read_status(d);
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif  // FUXI_FLASH_CORE_H
