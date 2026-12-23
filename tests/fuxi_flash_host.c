// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit tests for FuxiFlashCore.h (PM8550 4-ch MVFLASH LED controller).
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../FuxiFlashCore.h"

typedef struct {
    uint8_t regs[256];
    uint8_t write_log_reg[64];
    uint8_t write_log_val[64];
    unsigned write_count;
    int fail_write_at;
} mock_spmi_t;

static int mock_read8(void *ctx, uint8_t reg, uint8_t *val) {
    mock_spmi_t *m = (mock_spmi_t *)ctx;
    *val = m->regs[reg];
    return 0;
}

static int mock_write8(void *ctx, uint8_t reg, uint8_t val) {
    mock_spmi_t *m = (mock_spmi_t *)ctx;
    if (m->fail_write_at >= 0 && (int)m->write_count == m->fail_write_at) {
        return -5;
    }
    m->regs[reg] = val;
    if (m->write_count < 64u) {
        m->write_log_reg[m->write_count] = reg;
        m->write_log_val[m->write_count] = val;
    }
    m->write_count++;
    return 0;
}

static void init_pm8550_mock(mock_spmi_t *m, fuxi_flash_dev_t *d) {
    memset(m, 0, sizeof(*m));
    memset(d, 0, sizeof(*d));
    m->fail_write_at = -1;
    m->regs[FUXI_FLASH_REG_TYPE] = FUXI_FLASH_TYPE_VAL;
    m->regs[FUXI_FLASH_REG_SUBTYPE] = FUXI_FLASH_SUBTYPE_4CH;
    m->regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] = 0x80u | 0x20u;
    m->regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] = 0x80u | 0x20u;
    m->regs[FUXI_FLASH4_REG_CHAN_STROBE(0)] = 0x05u;
    m->regs[FUXI_FLASH4_REG_CHAN_STROBE(1)] = 0x05u;
    m->regs[FUXI_FLASH4_REG_MODULE_EN] = 0x80u;
    m->regs[FUXI_FLASH4_REG_CHAN_EN] = 0x0fu;
    d->bus.ctx = m;
    d->bus.read8 = mock_read8;
    d->bus.write8 = mock_write8;
}

static void test_probe_rejects_wrong_type(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    m.regs[FUXI_FLASH_REG_TYPE] = 0x1cu;
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == -19);
    assert(d.ready == 0u);
    assert(m.write_count == 0u);
}

static void test_probe_turns_off_at_boot(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(FUXI_FLASH_PPID_PM8550 == 0x1eeu);
    assert(FUXI_FLASH_DT_MAX_FLASH_MA == 1500u && FUXI_FLASH_DT_MAX_TORCH_MA == 500u);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    assert(d.ready == 1u);
    assert(d.max_channels == 4u);
    assert(d.chan_mask == 0x03u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_EN] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(0)] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(1)] == 0x00u);
}

static void test_torch_levels_and_clamping(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    m.write_count = 0u;

    assert(fuxi_flash_set_torch_level(&d, 1u) == 0);
    assert(d.current_ua_per_chan == 15000u);
    assert(m.regs[FUXI_FLASH4_REG_IRESOLUTION] == 0x03u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_STROBE(0)] == FUXI_FLASH_STROBE_SW);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_STROBE(1)] == FUXI_FLASH_STROBE_SW);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(0)] == 2u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(1)] == 2u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(2)] == 0u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(3)] == 0u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == FUXI_FLASH_MODULE_EN_BIT);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_EN] == 0x03u);
    assert(m.write_count >= 2u);
    assert(m.write_log_reg[m.write_count - 2u] == FUXI_FLASH4_REG_MODULE_EN);
    assert(m.write_log_reg[m.write_count - 1u] == FUXI_FLASH4_REG_CHAN_EN);

    assert(fuxi_flash_set_torch_level(&d, 5000u) == 0);
    assert(d.current_level_milli == FUXI_FLASH_LEVEL_MAX);
    assert(d.current_ua_per_chan == FUXI_FLASH_TORCH_MAX_UA);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(0)] == 29u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(1)] == 29u);

    m.write_count = 0u;
    assert(fuxi_flash_set_torch_level(&d, 0u) == 0);
    assert(d.current_level_milli == 0u);
    assert(d.current_ua_per_chan == 0u);
    assert(m.write_log_reg[0] == FUXI_FLASH4_REG_CHAN_EN);
    assert(m.write_log_val[0] == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == 0x00u);
    assert(d.updates_ok == 3u);
    assert(d.errors == 0u);
}

static void test_flash_strobe_1500ma_and_timer(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    assert(fuxi_flash_probe_and_init(&d, 0x03u) == 0);
    m.regs[FUXI_FLASH4_REG_IRESOLUTION] = 0x0fu;
    m.write_count = 0u;

    // 2000 mA request clamps to dtbo_003 max 1500 mA (1500000 / 12500 - 1 = 119 = 0x77); 2000 ms clamps to 1280 ms (0x80 | 0x7f = 0xff).
    assert(fuxi_flash_trigger_strobe(&d, 2000u, 2000u) == 0);
    assert(d.current_ua_per_chan == 1500000u);
    assert((m.regs[FUXI_FLASH4_REG_IRESOLUTION] & 0x03u) == 0x00u);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(0)] == 0xffu);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_TIMER(1)] == 0xffu);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(0)] == 119u);
    assert(m.regs[FUXI_FLASH4_REG_ITARGET(1)] == 119u);
    assert(m.regs[FUXI_FLASH4_REG_MODULE_EN] == FUXI_FLASH_MODULE_EN_BIT);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_EN] == 0x03u);

    assert(fuxi_flash_trigger_strobe(&d, 0u, 0u) == 0);
    assert(m.regs[FUXI_FLASH4_REG_CHAN_EN] == 0x00u);
}

static void test_3ch_fallback(void) {
    mock_spmi_t m;
    fuxi_flash_dev_t d;
    init_pm8550_mock(&m, &d);
    m.regs[FUXI_FLASH_REG_SUBTYPE] = FUXI_FLASH_SUBTYPE_3CH_PM8150;
    assert(fuxi_flash_probe_and_init(&d, 0x01u) == 0);
    assert(d.max_channels == 3u);
    assert(fuxi_flash_set_torch_level(&d, 500u) == 0);
    assert(m.regs[FUXI_FLASH3_REG_IRESOLUTION] == 0x03u);
    assert(m.regs[FUXI_FLASH3_REG_CHAN_EN] == 0x01u);
}

int main(void) {
    test_probe_rejects_wrong_type();
    test_probe_turns_off_at_boot();
    test_torch_levels_and_clamping();
    test_flash_strobe_1500ma_and_timer();
    test_3ch_fallback();
    printf("fuxi_flash_host: PASS\n");
    return 0;
}
