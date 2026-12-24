// SPDX-License-Identifier: BSD-2-Clause-Patent
// Comprehensive host C11/C++17 ASan+UBSan unit tests for FuxiFlashCore.h
// (SM8550 PM8550 4-ch MVFLASH & 3-ch fallback LED controller + iOS Torch).
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../FuxiFlashCore.h"

#define MOCK_LOG_CAP 256u

typedef struct {
    uint8_t regs[256];
    uint8_t write_log_reg[MOCK_LOG_CAP];
    uint8_t write_log_val[MOCK_LOG_CAP];
    unsigned write_count;
    unsigned delay_calls;
    uint32_t total_delay_us;
    uint32_t last_delay_us;
    uint8_t status2_during_otst_probe;
    uint8_t use_otst_probe_status2;
    int fail_write_at;
    int fail_read_at;
    unsigned read_count;
} mock_spmi_t;

static int mock_read8(void *ctx, uint8_t reg, uint8_t *val) {
    mock_spmi_t *m = (mock_spmi_t *)ctx;
    if (m->fail_read_at >= 0 && (int)m->read_count == m->fail_read_at) {
        m->read_count++;
        return -5;
    }
    m->read_count++;
    if (m->use_otst_probe_status2 && reg == FUXI_FLASH4_REG_STATUS2) {
        // Simulate hardware reporting OTST status when lowest thresholds are active.
        const uint8_t o1 = m->regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] & FUXI_FLASH_THERMAL_THRSH_MASK;
        const uint8_t o2 = m->regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] & FUXI_FLASH_THERMAL_THRSH_MASK;
        if (o1 == 0u || o1 == 3u || o2 == 0u) {
            *val = m->status2_during_otst_probe;
            return 0;
        }
    }
    *val = m->regs[reg];
    return 0;
}

static int mock_write8(void *ctx, uint8_t reg, uint8_t val) {
    mock_spmi_t *m = (mock_spmi_t *)ctx;
    if (m->fail_write_at >= 0 && (int)m->write_count == m->fail_write_at) {
        return -5;
    }
    m->regs[reg] = val;
    if (reg == FUXI_FLASH_REG_INT_LATCHED_CLR) {
        m->regs[FUXI_FLASH_REG_INT_RT_STS] &= (uint8_t)~val;
    }
    if (m->write_count < MOCK_LOG_CAP) {
        m->write_log_reg[m->write_count] = reg;
        m->write_log_val[m->write_count] = val;
    }
    m->write_count++;
    return 0;
}

static void mock_delay_us(void *ctx, uint32_t us) {
    mock_spmi_t *m = (mock_spmi_t *)ctx;
    m->delay_calls++;
    m->total_delay_us += us;
    m->last_delay_us = us;
}

static void init_pm8550_mock(mock_spmi_t *m, fuxi_flash_dev_t *d) {
    memset(m, 0, sizeof(*m));
    memset(d, 0, sizeof(*d));
    m->fail_write_at = -1;
    m->fail_read_at = -1;
    m->regs[FUXI_FLASH_REG_REVISION1] = FUXI_FLASH_REV_4CH_2P0;
    m->regs[FUXI_FLASH_REG_TYPE] = FUXI_FLASH_TYPE_VAL;
    m->regs[FUXI_FLASH_REG_SUBTYPE] = FUXI_FLASH_SUBTYPE_4CH;
    // Simulate boot-time dirty registers & non-zero reserved/polarity bits.
    m->regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] = 0x80u | 0x20u;
    m->regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] = 0x80u | 0x20u;
    // BIT(7)=1 reserved, BIT(6:4)=3, BIT(2)=1 HW strobe, BIT(1)=0 level, BIT(0)=1 active-high polarity
    m->regs[FUXI_FLASH4_REG_CHAN_STROBE(0)] = 0xb5u;
    m->regs[FUXI_FLASH4_REG_CHAN_STROBE(1)] = 0xb5u;
    m->regs[FUXI_FLASH4_REG_ITARGET(0)] = 0x80u | 0x22u; // BIT(7) preserved across masked write
    m->regs[FUXI_FLASH4_REG_ITARGET(1)] = 0x80u | 0x22u;
    m->regs[FUXI_FLASH4_REG_MODULE_EN] = 0x80u;
    m->regs[FUXI_FLASH4_REG_CHAN_EN] = 0x5fu;           // Upper nibble 0x50 preserved across masked write
    m->regs[FUXI_FLASH4_REG_MITIGATION_SW] = 0x01u;
    m->regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] = 0x15u; // default bits[2:0] = 5, upper = 0x10
    m->regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] = 0x36u; // default bits[2:0] = 6, upper = 0x30
    d->bus.ctx = m;
    d->bus.read8 = mock_read8;
    d->bus.write8 = mock_write8;
    d->bus.delay_us = mock_delay_us;
}

static void test_probe_validation_and_safe_boot_init(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;

    // Reject wrong peripheral type.
    init_pm8550_mock(&m, &d);
    m.regs[FUXI_FLASH_REG_TYPE] = 0x1cu;
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == -19);
    assert(d.ready == 0u);
    assert(m.write_count == 0u);

    // Reject unknown subtype.
    init_pm8550_mock(&m, &d);
    m.regs[FUXI_FLASH_REG_SUBTYPE] = 0x09u;
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == -95);
    assert(d.ready == 0u);

    // Valid PM8550 4-ch probe: reads revision, configures SW strobe via masked 0x74 preserving
    // BIT(7) and BIT(1:0) (0xb5 & ~0x74 = 0x81), clears CHAN_EN, LMH 0x65, ITARGET, timers, MODULE_EN.
    init_pm8550_mock(&m, &d);
    assert(FUXI_FLASH_PPID_PM8550 == 0x1eeu);
    assert(FUXI_FLASH_DT_MAX_FLASH_MA == 1500u && FUXI_FLASH_DT_MAX_TORCH_MA == 500u);
    assert(FUXI_FLASH_MAX_TOTAL_MA == 2000u);
    assert(FUXI_FLASH_CAM_TORCH_DEFAULT_MA == 90u && FUXI_FLASH_CAM_SNAPSHOT_DEFAULT_MA == 400u);

    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    assert(d.ready == 1u);
    assert(d.revision == FUXI_FLASH_REV_4CH_2P0);
    assert(d.max_channels == 4u);
    assert(d.chan_mask == 0x03u);
    assert(d.mode == FUXI_FLASH_MODE_OFF);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_STROBE(0)] == 0x81u); // Masked write preserved BIT(7) & polarity BIT(0)
    assert(m.regs[FUXI_FLASH4_REG_CHAN_STROBE(1)] == 0x81u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_EN] == 0x50u);        // Lower 4 bits cleared, upper nibble preserved
    assert(m.regs[FUXI_FLASH4_REG_MITIGATION_SW] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(0)] == 0x80u);     // Mask 0x7F preserved BIT(7)
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(1)] == 0x80u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] == 0x15u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] == 0x36u);
}

static void test_rounding_and_encoding(void) {
    // DIV_ROUND_CLOSEST current encoding (5 mA fine & 12.5 mA coarse).
    assert(fuxi_flash_itarget_code_for_ires(0u, 5000u) == 0u);
    assert(fuxi_flash_itarget_code_for_ires(5000u, 5000u) == 0u);
    assert(fuxi_flash_itarget_code_for_ires(15000u, 5000u) == 2u);
    assert(fuxi_flash_itarget_code_for_ires(90000u, 5000u) == 17u);
    assert(fuxi_flash_itarget_code_for_ires(150000u, 5000u) == 29u);
    assert(fuxi_flash_itarget_code_for_ires(500000u, 5000u) == 99u);
    assert(fuxi_flash_itarget_code_for_ires(640000u, 5000u) == 127u);

    assert(fuxi_flash_itarget_code_for_ires(12000u, 12500u) == 0u);
    assert(fuxi_flash_itarget_code_for_ires(13000u, 12500u) == 0u);
    assert(fuxi_flash_itarget_code_for_ires(19000u, 12500u) == 1u); // rounds to 25 mA
    assert(fuxi_flash_itarget_code_for_ires(400000u, 12500u) == 31u);
    assert(fuxi_flash_itarget_code_for_ires(450000u, 12500u) == 35u);
    assert(fuxi_flash_itarget_code_for_ires(1000000u, 12500u) == 79u);
    assert(fuxi_flash_itarget_code_for_ires(1500000u, 12500u) == 119u);

    // DIV_ROUND_CLOSEST timer encoding (10..1280 ms, default 200 ms).
    assert(fuxi_flash_encode_timer_ms(0u) == (0x80u | 19u));    // default 200 ms
    assert(fuxi_flash_encode_timer_ms(1u) == (0x80u | 0u));     // clamp 10 ms
    assert(fuxi_flash_encode_timer_ms(10u) == (0x80u | 0u));
    assert(fuxi_flash_encode_timer_ms(15u) == (0x80u | 1u));    // rounds to 20 ms
    assert(fuxi_flash_encode_timer_ms(200u) == (0x80u | 19u));
    assert(fuxi_flash_encode_timer_ms(1280u) == 0xffu);
    assert(fuxi_flash_encode_timer_ms(5000u) == 0xffu);         // clamp 1280 ms
}

static void test_torch_perceptual_curve_and_4step_control_center(void) {
    // Monotonicity across entire [0..1000] range.
    uint32_t prev = 0u;
    for (uint32_t lv = 0u; lv <= 1000u; ++lv) {
        const uint32_t ua = fuxi_flash_torch_ua_for_level(lv);
        assert(ua >= prev);
        if (lv > 0u) {
            assert(ua >= FUXI_FLASH_TORCH_MIN_UA && ua <= FUXI_FLASH_TORCH_MAX_UA);
            assert((ua % FUXI_FLASH_TORCH_IRES_UA) == 0u);
        }
        prev = ua;
    }
    assert(fuxi_flash_torch_ua_for_level(0u) == 0u);
    assert(fuxi_flash_torch_ua_for_level(1u) == 15000u);
    assert(fuxi_flash_torch_ua_for_level(250u) == 30000u);   // Step 1: 30 mA/ch (60 mA total)
    assert(fuxi_flash_torch_ua_for_level(500u) == 55000u);   // Step 2: 55 mA/ch (110 mA total)
    assert(fuxi_flash_torch_ua_for_level(750u) == 95000u);   // Step 3: 95 mA/ch (190 mA total)
    assert(fuxi_flash_torch_ua_for_level(1000u) == 150000u); // Step 4: 150 mA/ch (300 mA total)

    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    m.regs[FUXI_FLASH4_REG_IRESOLUTION] = 0xa0u; // upper nibble must be preserved
    m.write_count = 0u;

    // Step 1..4 transitions
    const uint32_t expected_ma[5] = { 0u, 30u, 55u, 95u, 150u };
    for (uint32_t step = 1u; step <= 4u; ++step) {
        assert(fuxi_flash_set_torch_step(&d, step) == 0);
        assert(d.mode == FUXI_FLASH_MODE_TORCH);
        assert(d.torch_step == step);
        assert(d.chan_ma[0] == expected_ma[step] && d.chan_ma[1] == expected_ma[step]);
        assert(d.total_ma == expected_ma[step] * 2u);
        assert(d.lmh_active == 0u);
        assert(m.regs[FUXI_FLASH4_REG_IRESOLUTION] == 0xa3u); // preserved upper 0xa0 + bits 0,1 = 1 (5 mA)
        assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == 0x00u);
        assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == 0x00u);
        assert(m.regs[FUXI_FLASH4_REG_CHAN_STROBE(0)] == 0x81u); // polarity preserved
        assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x80u);
        assert((m.regs[FUXI_FLASH4_REG_CHAN_EN] & 0x0fu) == 0x03u);
    }

    // Clamp > 1000 level & verify step 0 shuts down cleanly in safe order.
    assert(fuxi_flash_set_torch_level(&d, 5000u) == 0);
    assert(d.current_level_milli == FUXI_FLASH_LEVEL_MAX);
    assert(d.chan_ma[0] == 150u && d.chan_ma[1] == 150u);
    assert((m.regs[FUXI_FLASH4_REG_ITARGET(0)] & 0x7fu) == 29u);
    assert((m.regs[FUXI_FLASH4_REG_ITARGET(1)] & 0x7fu) == 29u);

    m.write_count = 0u;
    assert(fuxi_flash_set_torch_step(&d, 0u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_OFF);
    assert(d.total_ma == 0u && d.torch_step == 0u);
    assert(m.write_log_reg[0] == FUXI_FLASH4_REG_CHAN_EN);
    assert((m.write_log_val[0] & 0x0fu) == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x00u);
    assert(d.errors == 0u);
}

static void test_dual_channel_warm_cold_cct_split(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);

    // Torch CCT: level=750 (95 mA/ch -> 190 mA total), warm=250 (75% cold / 25% warm -> 142 / 48 -> 140/50 mA).
    assert(fuxi_flash_set_torch_cct(&d, 750u, 250u) == 0);
    assert(d.warm_permille == 250u);
    assert(d.chan_ma[0] == 140u && d.chan_ma[1] == 50u);
    assert(d.active_mask == 0x03u);

    // Pure cold (warm=0): ch1 off, ch0 conducts alone (capped to safe CIT 200 mA max).
    assert(fuxi_flash_set_torch_cct(&d, 1000u, 0u) == 0);
    assert(d.chan_ma[0] == 200u && d.chan_ma[1] == 0u);
    assert(d.active_mask == 0x01u);
    assert((m.regs[FUXI_FLASH4_REG_CHAN_EN] & 0x0fu) == 0x01u);

    // Pure warm (warm=1000): ch0 off, ch1 conducts alone.
    assert(fuxi_flash_set_torch_cct(&d, 1000u, 1000u) == 0);
    assert(d.chan_ma[0] == 0u && d.chan_ma[1] == 200u);
    assert(d.active_mask == 0x02u);
    assert((m.regs[FUXI_FLASH4_REG_CHAN_EN] & 0x0fu) == 0x02u);

    // Camera CCT strobe: 800 mA total (Xiaomi 13 snapshot rating), 75% warm -> 200 mA ch0 + 600 mA ch1.
    assert(fuxi_flash_trigger_strobe_cct(&d, 800u, 750u, 250u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_STROBE);
    assert(d.chan_ma[0] == 200u && d.chan_ma[1] == 600u);
    assert(d.total_ma == 800u);
    assert(d.lmh_active == 0u); // 800 mA < 1000 mA LMH threshold
    assert(m.delay_calls == 0u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == (0x80u | 24u)); // 250 ms
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == (0x80u | 24u));
}

static void test_strobe_2000ma_cap_and_lmh_mitigation_order(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;

    // 1) Dual-channel (0x03): requesting 1500 mA/ch (3000 mA combined) MUST cap to 2000 mA total (1000 mA/ch)
    //    and MUST enable LMH 0x65 + 500 us delay BEFORE MODULE_EN and CHAN_EN!
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    m.regs[FUXI_FLASH4_REG_IRESOLUTION] = 0x0fu;
    m.write_count = 0u;
    m.delay_calls = 0u;

    assert(fuxi_flash_trigger_strobe(&d, 2000u, 2000u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_STROBE);
    assert(d.chan_ma[0] == 1000u && d.chan_ma[1] == 1000u);
    assert(d.total_ma == 2000u);
    assert(d.lmh_active == 1u);
    assert(m.regs[FUXI_FLASH4_REG_MITIGATION_SW] == 0x01u);
    assert(m.delay_calls == 1u && m.last_delay_us == 500u);
    assert((m.regs[FUXI_FLASH4_REG_IRESOLUTION] & 0x03u) == 0x00u); // 12.5 mA coarse
    assert((m.regs[FUXI_FLASH4_REG_ITARGET(0)] & 0x7fu) == 79u);    // 1000 mA = (79+1)*12.5
    assert((m.regs[FUXI_FLASH4_REG_ITARGET(1)] & 0x7fu) == 79u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == 0xffu);         // clamped 1280 ms
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == 0xffu);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x80u);
    assert((m.regs[FUXI_FLASH4_REG_CHAN_EN] & 0x0fu) == 0x03u);

    // Verify exact write ordering: LMH (0x65) BEFORE MODULE_EN (0x46) BEFORE CHAN_EN (0x4e).
    int idx_lmh = -1, idx_mod = -1, idx_en = -1;
    for (unsigned i = 0; i < m.write_count; ++i) {
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_MITIGATION_SW && m.write_log_val[i] == 0x01u) idx_lmh = (int)i;
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_MODULE_EN && m.write_log_val[i] == 0x80u) idx_mod = (int)i;
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_CHAN_EN && (m.write_log_val[i] & 0x03u) == 0x03u) idx_en = (int)i;
    }
    assert(idx_lmh >= 0 && idx_mod > idx_lmh && idx_en > idx_mod);

    // Verify shutdown order: CHAN_EN=0 BEFORE LMH=0 BEFORE MODULE_EN=0.
    m.write_count = 0u;
    assert(fuxi_flash_shutdown(&d) == 0);
    assert(d.lmh_active == 0u);
    assert(m.regs[FUXI_FLASH4_REG_MITIGATION_SW] == 0x00u);
    int off_en = -1, off_lmh = -1, off_mod = -1;
    for (unsigned i = 0; i < m.write_count; ++i) {
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_CHAN_EN) off_en = (int)i;
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_MITIGATION_SW) off_lmh = (int)i;
        if (m.write_log_reg[i] == FUXI_FLASH4_REG_MODULE_EN) off_mod = (int)i;
    }
    assert(off_en >= 0 && off_lmh > off_en && off_mod > off_lmh);

    // 2) Single-channel (0x01): 1500 mA fits within 2000 mA total cap -> full 1500 mA (code 119) + LMH enabled!
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x01u) == 0);
    m.delay_calls = 0u;
    assert(fuxi_flash_trigger_strobe(&d, 1500u, 300u) == 0);
    assert(d.chan_ma[0] == 1500u && d.chan_ma[1] == 0u && d.total_ma == 1500u);
    assert((m.regs[FUXI_FLASH4_REG_ITARGET(0)] & 0x7fu) == 119u);
    assert(d.lmh_active == 1u && m.delay_calls == 1u);
}

static void test_camera_strobe_priority_over_torch_and_restore(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);

    // 1) Start standalone torch at step 3 (level=750, 95 mA/ch).
    assert(fuxi_flash_set_torch_step(&d, 3u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_TORCH && d.chan_ma[0] == 95u);

    // 2) Camera fires main strobe (400 mA/ch = 800 mA total): MUST preempt torch, destrobe first
    //    before switching IRESOLUTION from 5 mA to 12.5 mA, and save torch state!
    m.write_count = 0u;
    assert(fuxi_flash_trigger_strobe(&d, 400u, 200u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_STROBE);
    assert(d.saved_torch_active == 1u);
    assert(d.chan_ma[0] == 400u && d.chan_ma[1] == 400u);
    // Verify destrobe happened BEFORE IRESOLUTION change!
    int idx_destrobe = -1, idx_ires = -1;
    for (unsigned i = 0; i < m.write_count; ++i) {
        if (idx_destrobe < 0 && m.write_log_reg[i] == FUXI_FLASH4_REG_CHAN_EN && (m.write_log_val[i] & 0x0fu) == 0u) {
            idx_destrobe = (int)i;
        }
        if (idx_ires < 0 && m.write_log_reg[i] == FUXI_FLASH4_REG_IRESOLUTION) {
            idx_ires = (int)i;
        }
    }
    assert(idx_destrobe >= 0 && idx_ires > idx_destrobe);

    // 3) While strobe is active, standalone torch requests MUST be rejected with -16 (-EBUSY).
    assert(fuxi_flash_set_torch_level(&d, 500u) == -16);
    assert(fuxi_flash_set_torch_step(&d, 1u) == -16);
    assert(d.mode == FUXI_FLASH_MODE_STROBE);

    // 4) Strobe completes with restore_torch=1 -> restores step 3 (95 mA/ch) cleanly!
    assert(fuxi_flash_strobe_complete(&d, 1u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_TORCH);
    assert(d.torch_step == 3u && d.chan_ma[0] == 95u && d.chan_ma[1] == 95u);
    assert((m.regs[FUXI_FLASH4_REG_IRESOLUTION] & 0x03u) == 0x03u);

    // 5) Another strobe completed with restore_torch=0 -> stays OFF.
    assert(fuxi_flash_trigger_strobe(&d, 400u, 200u) == 0);
    assert(fuxi_flash_strobe_complete(&d, 0u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_OFF && d.total_ma == 0u);
}

static void test_otst_thermal_derating_and_threshold_restore(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);

    // OTST2 asserted during probe -> derate combined total to 500 mA (250 mA/ch), AND restore 0x7a/0x78!
    m.use_otst_probe_status2 = 1u;
    m.status2_during_otst_probe = FUXI_FLASH4_STS2_OTST2;
    assert(fuxi_flash_trigger_strobe(&d, 600u, 200u) == 0);
    assert(d.hw_thermal_cap_ma == 500u);
    assert(d.total_ma == 500u && d.chan_ma[0] == 250u && d.chan_ma[1] == 250u);
    assert(d.lmh_active == 0u); // 500 mA < 1000 mA
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] == 0x15u); // Restored!
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] == 0x36u); // Restored!

    // OTST1 asserted -> derate combined total to 200 mA (100 mA/ch).
    m.status2_during_otst_probe = FUXI_FLASH4_STS2_OTST1;
    assert(fuxi_flash_trigger_strobe(&d, 600u, 200u) == 0);
    assert(d.hw_thermal_cap_ma == 200u);
    assert(d.total_ma == 200u && d.chan_ma[0] == 100u && d.chan_ma[1] == 100u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] == 0x15u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] == 0x36u);

    // BOB thermal overload -> hard shutoff (-11).
    m.status2_during_otst_probe = FUXI_FLASH4_STS2_BOB_THM_OVERLOAD;
    assert(fuxi_flash_trigger_strobe(&d, 400u, 200u) == -11);
    assert(d.mode == FUXI_FLASH_MODE_OFF);
    assert((m.regs[FUXI_FLASH4_REG_CHAN_EN] & 0x0fu) == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST1_CFG1] == 0x15u);
    assert(m.regs[FUXI_FLASH4_REG_THERMAL_OTST2_CFG1] == 0x36u);

    // Software OSThermalPressureLevel (0..4): level 2 clamps torch to 90 mA/ch; level 3 shuts off torch!
    m.use_otst_probe_status2 = 0u;
    assert(fuxi_flash_set_torch_step(&d, 4u) == 0);
    assert(d.chan_ma[0] == 150u && d.chan_ma[1] == 150u);
    assert(fuxi_flash_apply_sw_thermal_level(&d, 2u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_TORCH);
    assert(d.chan_ma[0] == 90u && d.chan_ma[1] == 90u);
    assert(fuxi_flash_apply_sw_thermal_level(&d, 3u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_OFF && d.total_ma == 0u);
    // New torch requests at thermal level 3 are rejected cleanly.
    assert(fuxi_flash_set_torch_step(&d, 1u) == -11);
    // Recover back to nominal (level 0).
    assert(fuxi_flash_apply_sw_thermal_level(&d, 0u) == 0);
    assert(fuxi_flash_set_torch_step(&d, 2u) == 0);
    assert(d.chan_ma[0] == 55u && d.chan_ma[1] == 55u);
}

static void test_fault_detection_and_recovery(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);

    // Short circuit on ch0 -> refuse strobe (-5), keep outputs off, decode SHORT_CIRCUIT.
    m.regs[FUXI_FLASH4_REG_STATUS1] = 0x01u;
    m.regs[FUXI_FLASH_REG_INT_RT_STS] = FUXI_FLASH_IRQ_FAULT_BIT;
    assert(fuxi_flash_trigger_strobe(&d, 400u, 200u) == -5);
    assert((d.fault_flags & FUXI_FLASH_FAULT_SHORT_CIRCUIT) != 0u);
    assert((d.fault_flags & FUXI_FLASH_FAULT_IRQ_LATCHED) != 0u);
    assert(d.mode == FUXI_FLASH_MODE_OFF);

    // VPH under-voltage droop -> refuse torch (-11), decode VPH_LOW.
    m.regs[FUXI_FLASH4_REG_STATUS1] = 0x00u;
    m.regs[FUXI_FLASH4_REG_STATUS2] = FUXI_FLASH4_STS2_VPH_LOW;
    assert(fuxi_flash_set_torch_step(&d, 2u) == -11);
    assert((d.fault_flags & FUXI_FLASH_FAULT_VPH_LOW) != 0u);

    // Timeout bit in STATUS3 decoded properly; clear_faults writes INT_LATCHED_CLR (0x14).
    m.regs[FUXI_FLASH4_REG_STATUS2] = 0x00u;
    m.regs[FUXI_FLASH4_REG_STATUS3] = 0x04u; // ch1 safety timer expired (BIT(1*2))
    assert(fuxi_flash_read_status(&d) == 0);
    assert((d.fault_flags & FUXI_FLASH_FAULT_TIMEOUT) != 0u);

    m.regs[FUXI_FLASH4_REG_STATUS3] = 0x00u;
    assert(fuxi_flash_clear_faults(&d) == 0);
    assert(m.regs[FUXI_FLASH_REG_INT_LATCHED_CLR] == FUXI_FLASH_IRQ_ALL_MASK);
    assert(d.fault_flags == FUXI_FLASH_FAULT_NONE);

    // Recovery succeeds.
    assert(fuxi_flash_set_torch_step(&d, 2u) == 0);
    assert(d.mode == FUXI_FLASH_MODE_TORCH);
}

static void test_battery_headroom_budget(void) {
    // Headroom table matches pm8350c_map (leds-qti-flash.c:213-215).
    assert(fuxi_flash_headroom_mv_for_ma(500u) == 200u);
    assert(fuxi_flash_headroom_mv_for_ma(750u) == 200u);
    assert(fuxi_flash_headroom_mv_for_ma(1000u) == 250u);
    assert(fuxi_flash_headroom_mv_for_ma(1250u) == 300u);
    assert(fuxi_flash_headroom_mv_for_ma(1500u) == 400u);

    // Healthy full battery (4.2 V, 80 mOhm, 500 mA discharge) -> full 2000 mA cap.
    assert(fuxi_flash_calc_battery_max_ma(4200000, 80000, 500000, 1000u) == 2000u);
    // Low/aged battery (3.3 V, 250 mOhm, 800 mA discharge) -> cleanly derated < 1000 mA.
    const uint32_t low_ma = fuxi_flash_calc_battery_max_ma(3300000, 250000, 800000, 1000u);
    assert(low_ma > 0u && low_ma < 1000u);
    // Below Vdip+margin (2.85 V) -> 0 mA.
    assert(fuxi_flash_calc_battery_max_ma(2800000, 100000, 0, 1000u) == 0u);
}

static void test_3ch_fallback_and_error_handling(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    m.regs[FUXI_FLASH_REG_SUBTYPE] = FUXI_FLASH_SUBTYPE_3CH_PM8150;
    m.regs[FUXI_FLASH3_REG_THERM_THRSH1] = 0x05u;
    m.regs[FUXI_FLASH3_REG_THERM_THRSH2] = 0x06u;
    m.regs[FUXI_FLASH3_REG_THERM_THRSH3] = 0x07u;
    assert(fuxi_flash_probe_and_init(&d, 0x01u) == 0);
    assert(d.max_channels == 3u);

    assert(fuxi_flash_set_torch_level(&d, 500u) == 0);
    assert((m.regs[FUXI_FLASH3_REG_IRESOLUTION] & 0x03u) == 0x03u); // 5 mA on 3-ch = 0x03
    assert((m.regs[FUXI_FLASH3_REG_CHAN_EN] & 0x07u) == 0x01u);
    assert(m.regs[FUXI_FLASH3_REG_THERM_THRSH1] == 0x05u);         // Restored!

    // 3-ch flash strobe uses 0x00 for 12.5 mA resolution (mainline leds-qcom-flash.c:60).
    assert(fuxi_flash_trigger_strobe(&d, 500u, 100u) == 0);
    assert((m.regs[FUXI_FLASH3_REG_IRESOLUTION] & 0x03u) == 0x00u);
    assert((m.regs[FUXI_FLASH3_REG_CHAN_EN] & 0x07u) == 0x01u);

    // Bus write error increments d.errors and returns error code.
    m.fail_write_at = (int)m.write_count;
    assert(fuxi_flash_shutdown(&d) == -5);
    assert(d.errors > 0u);
}

int main(void) {
    test_probe_validation_and_safe_boot_init();
    test_rounding_and_encoding();
    test_torch_perceptual_curve_and_4step_control_center();
    test_dual_channel_warm_cold_cct_split();
    test_strobe_2000ma_cap_and_lmh_mitigation_order();
    test_camera_strobe_priority_over_torch_and_restore();
    test_otst_thermal_derating_and_threshold_restore();
    test_fault_detection_and_recovery();
    test_battery_headroom_budget();
    test_3ch_fallback_and_error_handling();
    printf("fuxi_flash_host: PASS (10 suites)\n");
    return 0;
}
