// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel SM8550 PM8550 4-channel MVFLASH & iOS Torch driver over SPMI Arbiter v7
// (spmi@c400000, EE 0, SID 1 base 0xee00, PPID 0x1ee, dtbo_003.dts pm8550_flash).
//
// 16 KiB CPU page safe: all MMIO windows are aligned to PAGE_SIZE (>= 16 KiB).
// Intentionally free of OSMetaClass/__mod_init_func static constructors so it links directly
// into core_objects without strip_mod_init; optional IOKit IOService/IOUserClient publishing
// lives in QcomPmicFlashService.cpp (invoked via weak import when linked).
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
#include "Sm8550SpmiArbiter.h"
#include "FuxiFlashCore.h"
#include "QcomPmicFlash.h"
}

extern "C" {
// [0] stage (0 off, 1 mapped, 2 apid found, 3 hw ready, negative error step),
// [1] ppid, [2] apid, [3] owner, [4] type << 8 | subtype,
// [5] current level_milli, [6] current uA/ch, [7] updates_ok, [8] errors,
// [9] status1 | status2<<8 | status3<<16 | fault_flags<<24
volatile int32_t native_flash_stats[10];

// Optional fused OSThermalPressureLevel (0..4) published by ThermalLevel.cpp when linked.
extern volatile uint32_t sheng_thermal_pressure_level __attribute__((weak_import));

// Optional IOKit service/userclient publisher (QcomPmicFlashService.cpp) when linked.
extern void qcom_pmic_flash_service_probe(void) __attribute__((weak_import));
extern void qcom_pmic_flash_service_notify(void) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kCore   = 0xc400000ULL;
constexpr uint64_t kCnfg   = 0xc42d000ULL;
constexpr uint64_t kObsrvr = 0xc440000ULL;
constexpr uint64_t kChnls  = 0xc500000ULL;
constexpr uint32_t kTorchMonitorIntervalMs = 2000u;
constexpr uint32_t kStrobeMarginMs = 25u;

inline uint64_t mmioPageSize() {
    const uint64_t ps = static_cast<uint64_t>(PAGE_SIZE);
    return (ps > 0x4000ULL) ? ps : 0x4000ULL;
}

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

Window gCore, gCnfg, gObs, gChn;
br_arbiter gArb;
uint32_t gApids = 0u;
int gApid = -1;
int gOwner = -1;
uint32_t gPpid = 0u;
uint8_t gChanMask = FUXI_FLASH_DEFAULT_CHAN_MASK;
uint8_t gKeepTorchOnDisplaySleep = 0u;
uint8_t gStrobeAutoRestore = 0u;
volatile uint8_t gPanicReady = 0u;
volatile uint8_t gPanicMaxChannels = 0u;
fuxi_flash_dev_t gDev;
IOLock *gLock = nullptr;
uint64_t gStrobeDeadline = 0ULL;
uint32_t gWatchdogWake = 0u;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    const uint64_t pageMask = mmioPageSize() - 1ULL;
    const uint64_t alignedBase = base & ~pageMask;
    const uint64_t pageOff = base & pageMask;
    const uint64_t alignedSize = (pageOff + size + pageMask) & ~pageMask;
    IODeviceMemory *mem = IODeviceMemory::withRange(alignedBase, alignedSize);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress() + pageOff) : nullptr;
    return w.va != nullptr;
}

int findPpid(uint32_t ppid, int *owner_out) {
    int best = -1, best_owner = -1;
    for (uint32_t i = 0; i < gApids; ++i) {
        const uint32_t map = gCore.va[(BR_APID_MAP + 4u * i) / 4u];
        if (!map || ((map >> 8) & 0xfffu) != ppid) continue;
        const int owner = static_cast<int>(gCnfg.va[(BR_CNFG_OWNER + 4u * i) / 4u] & 7u);
        if (best < 0 || owner == gArb.ee) {
            best = static_cast<int>(i);
            best_owner = owner;
        }
    }
    if (owner_out) *owner_out = best_owner;
    return best;
}

int spmiRead8(void *, uint8_t reg, uint8_t *val) {
    if (gApid < 0) return -19;
    return br_read8(gObs.va, &gArb, gApid, reg, val);
}

int spmiWrite8(void *, uint8_t reg, uint8_t val) {
    if (gApid < 0 || gOwner != gArb.ee) return -13;
    return br_write8(gChn.va, gApid, reg, val);
}

void spmiDelayUs(void *, uint32_t us) {
    if (us >= 2000u) {
        IOSleep((us + 999u) / 1000u);
    } else if (us > 0u) {
        IODelay(us);
    }
}

void syncStatsLocked() {
    native_flash_stats[4] = (static_cast<int32_t>(gDev.periph_type) << 8) | gDev.periph_subtype;
    native_flash_stats[5] = static_cast<int32_t>(gDev.current_level_milli);
    native_flash_stats[6] = static_cast<int32_t>(gDev.current_ua_per_chan);
    native_flash_stats[7] = static_cast<int32_t>(gDev.updates_ok);
    native_flash_stats[8] = static_cast<int32_t>(gDev.errors);
    native_flash_stats[9] = static_cast<int32_t>(
        static_cast<uint32_t>(gDev.last_status1) |
        (static_cast<uint32_t>(gDev.last_status2) << 8) |
        (static_cast<uint32_t>(gDev.last_status3) << 16) |
        (static_cast<uint32_t>(gDev.fault_flags) << 24));
}

void notifyService() {
    if (&qcom_pmic_flash_service_notify) {
        qcom_pmic_flash_service_notify();
    }
}

void syncSwThermalLocked() {
    if (&sheng_thermal_pressure_level) {
        const uint32_t lvl = __atomic_load_n(&sheng_thermal_pressure_level, __ATOMIC_ACQUIRE);
        if (lvl != gDev.sw_thermal_level) {
            (void)fuxi_flash_apply_sw_thermal_level(&gDev, lvl);
        }
    }
}

void armStrobeDeadlineLocked() {
    const uint32_t dur = gDev.strobe_duration_ms ? gDev.strobe_duration_ms : FUXI_FLASH_DT_DEFAULT_DURATION_MS;
    clock_interval_to_deadline(dur + kStrobeMarginMs, kMillisecondScale, &gStrobeDeadline);
    IOLockWakeup(gLock, &gWatchdogWake, false);
}

void wakeWatchdogLocked() {
    IOLockWakeup(gLock, &gWatchdogWake, false);
}

void fail(int step, int rc) {
    native_flash_stats[0] = -step;
    printf("[fuxi-flash] init failed step=%d rc=%d ppid=%#x apid=%d owner=%d rev=%#x type=%#x sub=%#x\n",
           step, rc, gPpid, gApid, gOwner, gDev.revision, gDev.periph_type, gDev.periph_subtype);
}

IOReturn flashSleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    switch (message) {
    case kIOMessageSystemWillSleep:
    case kIOMessageSystemWillPowerOff:
        qcom_pmic_flash_sleep_quiesce();
        break;
    default:
        break;
    }
    return kIOReturnSuccess;
}

void watchdogThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-flash-wd");

    // Register IOPMrootDomain sleep/power-off interest once RootDomain is ready.
    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries < 240u && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) {
            notifier = registerSleepWakeInterest(flashSleepWake, nullptr, nullptr);
        }
        if (!notifier) IOSleep(250);
    }

    IOLockLock(gLock);
    for (;;) {
        if (!gDev.ready) {
            IOLockSleep(gLock, &gWatchdogWake, THREAD_UNINT);
            continue;
        }

        if (gDev.mode == FUXI_FLASH_MODE_STROBE && gStrobeDeadline != 0ULL) {
            const uint64_t now = mach_absolute_time();
            if (now >= gStrobeDeadline) {
                gStrobeDeadline = 0ULL;
                const uint8_t restore = gStrobeAutoRestore;
                gStrobeAutoRestore = 0u;
                (void)fuxi_flash_strobe_complete(&gDev, restore);
                syncStatsLocked();
                IOLockUnlock(gLock);
                notifyService();
                IOLockLock(gLock);
                continue;
            }
            IOLockSleepDeadline(gLock, &gWatchdogWake, gStrobeDeadline, THREAD_UNINT);
            continue;
        }

        if (gDev.mode == FUXI_FLASH_MODE_TORCH) {
            uint64_t nextPoll = 0ULL;
            clock_interval_to_deadline(kTorchMonitorIntervalMs, kMillisecondScale, &nextPoll);
            IOLockSleepDeadline(gLock, &gWatchdogWake, nextPoll, THREAD_UNINT);
            if (gDev.mode != FUXI_FLASH_MODE_TORCH) continue;

            // Check system thermal pressure & hardware faults during continuous torch.
            const uint8_t prevMode = gDev.mode;
            const uint32_t prevTotal = gDev.total_ma;
            syncSwThermalLocked();
            if (gDev.mode == FUXI_FLASH_MODE_TORCH) {
                if (fuxi_flash_read_status(&gDev) == 0) {
                    if (gDev.fault_flags & (FUXI_FLASH_FAULT_SHORT_CIRCUIT |
                                            FUXI_FLASH_FAULT_BOB_OVERLOAD |
                                            FUXI_FLASH_FAULT_VPH_LOW)) {
                        printf("[fuxi-flash] torch fault shutoff flags=%#x st=(%#x,%#x,%#x)\n",
                               gDev.fault_flags, gDev.last_status1, gDev.last_status2, gDev.last_status3);
                        (void)fuxi_flash_shutdown(&gDev);
                    } else if (gDev.fault_flags & FUXI_FLASH_FAULT_OVER_TEMP) {
                        uint32_t hwCap = FUXI_FLASH_MAX_TOTAL_MA;
                        if (fuxi_flash_probe_thermal_cap_ma(&gDev, &hwCap) == 0 && gDev.total_ma > hwCap) {
                            uint32_t curCh[FUXI_FLASH_MAX_CHANS];
                            for (uint8_t c = 0u; c < FUXI_FLASH_MAX_CHANS; ++c) curCh[c] = gDev.chan_ma[c];
                            (void)fuxi_flash_program_channels(&gDev, curCh, 0u, 0u);
                        }
                    }
                }
            }
            syncStatsLocked();
            if (gDev.mode != prevMode || gDev.total_ma != prevTotal) {
                IOLockUnlock(gLock);
                notifyService();
                IOLockLock(gLock);
            }
            continue;
        }

        // Completely idle when OFF (0% CPU, zero SPMI traffic).
        IOLockSleep(gLock, &gWatchdogWake, THREAD_UNINT);
    }
}

void probeThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-flash");
    IOSleep(4000);

    IOLockLock(gLock);
    gArb.ee = 0;
    if (!mapWindow(gCore, kCore, 0x3000) || !mapWindow(gCnfg, kCnfg, 0x4000)) {
        fail(1, -12);
        IOLockUnlock(gLock);
        return;
    }
    gArb.core = gCore.va;
    gArb.cnfg = gCnfg.va;
    const uint32_t version = gCore.va[0];
    gApids = gCore.va[BR_FEATURES / 4u] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V7_MIN || version >= BR_VERSION_V8_MIN || !gApids || gApids > 1024u) {
        fail(2, static_cast<int>(version));
        IOLockUnlock(gLock);
        return;
    }
    if (!mapWindow(gObs, kObsrvr, static_cast<uint64_t>(BR_OBS_APID_STRIDE) * gApids) ||
        !mapWindow(gChn, kChnls, static_cast<uint64_t>(BR_CHNL_APID_STRIDE) * gApids)) {
        fail(3, -12);
        IOLockUnlock(gLock);
        return;
    }
    native_flash_stats[0] = 1;

    static const uint32_t kCandidatePpids[] = { FUXI_FLASH_PPID_PM8550, 0x7eeu, 0x2eeu, 0x0eeu };
    int foundApid = -1, foundOwner = -1;
    uint32_t foundPpid = 0u;
    for (unsigned i = 0; i < sizeof(kCandidatePpids) / sizeof(kCandidatePpids[0]); ++i) {
        int owner = -1;
        int apid = findPpid(kCandidatePpids[i], &owner);
        if (apid < 0) continue;
        uint8_t ptype = 0u;
        if (br_read8(gObs.va, &gArb, apid, FUXI_FLASH_REG_TYPE, &ptype) == 0 &&
            ptype == FUXI_FLASH_TYPE_VAL) {
            foundApid = apid;
            foundOwner = owner;
            foundPpid = kCandidatePpids[i];
            break;
        }
    }
    gApid = foundApid;
    gOwner = foundOwner;
    gPpid = foundPpid;
    native_flash_stats[1] = static_cast<int32_t>(gPpid);
    native_flash_stats[2] = gApid;
    native_flash_stats[3] = gOwner;
    if (gApid < 0 || gOwner != 0) {
        fail(4, gApid < 0 ? -19 : -13);
        IOLockUnlock(gLock);
        return;
    }
    native_flash_stats[0] = 2;

    gDev = {};
    gDev.bus.read8 = spmiRead8;
    gDev.bus.write8 = spmiWrite8;
    gDev.bus.delay_us = spmiDelayUs;
    const int rc = fuxi_flash_probe_and_init(&gDev, gChanMask);
    syncStatsLocked();
    if (rc) {
        fail(5, rc);
        IOLockUnlock(gLock);
        return;
    }

    __atomic_store_n(&gPanicMaxChannels, gDev.max_channels, __ATOMIC_RELEASE);
    __atomic_store_n(&gPanicReady, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&native_flash_stats[0], 3, __ATOMIC_RELEASE);
    printf("[fuxi-flash] PM8550 MVFLASH ready: ppid=%#x apid=%d rev=%#x ch=%u mask=%#x type=%#x sub=%#x st=(%#x,%#x,%#x)\n",
           gPpid, gApid, gDev.revision, gDev.max_channels, gDev.chan_mask,
           gDev.periph_type, gDev.periph_subtype,
           gDev.last_status1, gDev.last_status2, gDev.last_status3);
    IOLockUnlock(gLock);

    thread_t wd = nullptr;
    if (kernel_thread_start(watchdogThread, nullptr, &wd) == KERN_SUCCESS && wd) {
        thread_deallocate(wd);
    }
    if (&qcom_pmic_flash_service_probe) {
        qcom_pmic_flash_service_probe();
    }
}
}  // namespace

extern "C" void fuxi_flash_probe(void) {
    uint32_t enabled = 1u;
    PE_parse_boot_argn("flash", &enabled, sizeof enabled);
    if (!enabled) return;
    if (gLock) return;
    uint32_t chans = FUXI_FLASH_DEFAULT_CHAN_MASK;
    if (PE_parse_boot_argn("flash-chans", &chans, sizeof chans) && (chans & 0xfu)) {
        gChanMask = static_cast<uint8_t>(chans & 0xfu);
    }
    uint32_t keepTorch = 0u;
    if (PE_parse_boot_argn("flash-keep-torch-on-display-sleep", &keepTorch, sizeof keepTorch)) {
        gKeepTorchOnDisplaySleep = keepTorch ? 1u : 0u;
    }
    gLock = IOLockAlloc();
    if (!gLock) {
        native_flash_stats[0] = -1;
        return;
    }
    thread_t t = nullptr;
    if (kernel_thread_start(probeThread, nullptr, &t) == KERN_SUCCESS && t) {
        thread_deallocate(t);
    } else {
        native_flash_stats[0] = -1;
    }
}

extern "C" bool qcom_pmic_flash_available(void) {
    return __atomic_load_n(&native_flash_stats[0], __ATOMIC_ACQUIRE) == 3;
}

extern "C" bool fuxi_flash_available(void) {
    return qcom_pmic_flash_available();
}

extern "C" int qcom_pmic_flash_set_torch_cct(uint32_t level_milli, uint32_t warm_permille) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    const int rc = fuxi_flash_set_torch_cct(&gDev, level_milli, warm_permille);
    syncStatsLocked();
    if (!rc && gDev.mode == FUXI_FLASH_MODE_TORCH) {
        wakeWatchdogLocked();
    }
    const uint32_t lv = gDev.current_level_milli;
    const uint32_t c0 = gDev.chan_ma[0], c1 = gDev.chan_ma[1];
    const uint8_t s1 = gDev.last_status1, s2 = gDev.last_status2, s3 = gDev.last_status3;
    IOLockUnlock(gLock);
    notifyService();
    printf("[fuxi-flash] torch level=%u warm=%u -> (%u,%u)mA rc=%d st=(%#x,%#x,%#x)\n",
           lv, warm_permille, c0, c1, rc, s1, s2, s3);
    return rc;
}

extern "C" int qcom_pmic_flash_set_torch(uint32_t level_milli) {
    return qcom_pmic_flash_set_torch_cct(level_milli, FUXI_FLASH_CCT_SYMMETRIC);
}

extern "C" int qcom_pmic_flash_set_torch_step(uint32_t step) {
    return qcom_pmic_flash_set_torch(fuxi_flash_torch_level_for_step(step));
}

extern "C" int qcom_pmic_flash_set_torch_ma(uint32_t ch0_ma, uint32_t ch1_ma) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    uint32_t ch[FUXI_FLASH_MAX_CHANS] = { ch0_ma, ch1_ma, 0u, 0u };
    const int rc = fuxi_flash_set_torch_channels(&gDev, ch);
    syncStatsLocked();
    if (!rc && gDev.mode == FUXI_FLASH_MODE_TORCH) {
        wakeWatchdogLocked();
    }
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_strobe_channels(const uint32_t chan_ma[4], uint32_t duration_ms) {
    if (!gLock || !chan_ma) return -22;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    const int rc = fuxi_flash_trigger_strobe_channels(&gDev, chan_ma, duration_ms);
    if (!rc && gDev.mode == FUXI_FLASH_MODE_STROBE) {
        gStrobeAutoRestore = 0u;
        armStrobeDeadlineLocked();
    } else if (!rc) {
        gStrobeDeadline = 0ULL;
    }
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    const int rc = fuxi_flash_trigger_strobe_cct(&gDev, total_ma, warm_permille, duration_ms);
    if (!rc && gDev.mode == FUXI_FLASH_MODE_STROBE) {
        gStrobeAutoRestore = 0u;
        armStrobeDeadlineLocked();
    } else if (!rc) {
        gStrobeDeadline = 0ULL;
    }
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_strobe(uint32_t per_chan_ma, uint32_t duration_ms) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    const int rc = fuxi_flash_trigger_strobe(&gDev, per_chan_ma, duration_ms);
    if (!rc && gDev.mode == FUXI_FLASH_MODE_STROBE) {
        gStrobeAutoRestore = 0u;
        armStrobeDeadlineLocked();
    } else if (!rc) {
        gStrobeDeadline = 0ULL;
    }
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_strobe_end(bool restore_torch) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    gStrobeDeadline = 0ULL;
    gStrobeAutoRestore = 0u;
    const int rc = fuxi_flash_strobe_complete(&gDev, restore_torch ? 1u : 0u);
    syncStatsLocked();
    if (!rc && gDev.mode == FUXI_FLASH_MODE_TORCH) {
        wakeWatchdogLocked();
    }
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_off(void) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    gStrobeDeadline = 0ULL;
    gStrobeAutoRestore = 0u;
    const int rc = fuxi_flash_shutdown(&gDev);
    if (!rc) {
        gDev.updates_ok++;
        (void)fuxi_flash_read_status(&gDev);
    }
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_get_state(qcom_pmic_flash_state_t *out) {
    if (!out) return -22;
    memset(out, 0, sizeof(*out));
    if (!gLock) return -19;
    IOLockLock(gLock);
    out->ready = gDev.ready;
    out->mode = gDev.mode;
    out->revision = gDev.revision;
    out->periph_type = gDev.periph_type;
    out->periph_subtype = gDev.periph_subtype;
    out->max_channels = gDev.max_channels;
    out->chan_mask = gDev.chan_mask;
    out->active_mask = gDev.active_mask;
    out->torch_step = gDev.torch_step;
    out->lmh_active = gDev.lmh_active;
    out->sw_thermal_level = gDev.sw_thermal_level;
    out->fault_flags = gDev.fault_flags;
    out->status1 = gDev.last_status1;
    out->status2 = gDev.last_status2;
    out->status3 = gDev.last_status3;
    out->int_rt_sts = gDev.last_int_rt_sts;
    out->ppid = gPpid;
    out->apid = gApid;
    out->torch_level_milli = gDev.current_level_milli;
    out->warm_permille = gDev.warm_permille;
    out->strobe_duration_ms = gDev.strobe_duration_ms;
    for (unsigned c = 0; c < FUXI_FLASH_MAX_CHANS; ++c) {
        out->chan_ma[c] = gDev.chan_ma[c];
    }
    out->total_ma = gDev.total_ma;
    out->hw_thermal_cap_ma = gDev.hw_thermal_cap_ma;
    out->sw_thermal_cap_ma = gDev.sw_thermal_flash_cap_ma;
    out->updates_ok = gDev.updates_ok;
    out->errors = gDev.errors;
    IOLockUnlock(gLock);
    return 0;
}

extern "C" int qcom_pmic_flash_clear_faults(void) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    gStrobeDeadline = 0ULL;
    const int rc = fuxi_flash_clear_faults(&gDev);
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" int qcom_pmic_flash_query_max_avail_ma(uint32_t *out_ma) {
    if (!out_ma) return -22;
    *out_ma = 0u;
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    syncSwThermalLocked();
    uint32_t hwCap = FUXI_FLASH_MAX_TOTAL_MA;
    const int rc = fuxi_flash_probe_thermal_cap_ma(&gDev, &hwCap);
    syncStatsLocked();
    uint32_t cap = FUXI_FLASH_MAX_TOTAL_MA;
    if (hwCap < cap) cap = hwCap;
    if (gDev.sw_thermal_flash_cap_ma < cap) cap = gDev.sw_thermal_flash_cap_ma;
    IOLockUnlock(gLock);
    if (!rc) *out_ma = cap;
    return rc;
}

extern "C" int qcom_pmic_flash_set_thermal_level(uint32_t thermal_level) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    const int rc = fuxi_flash_apply_sw_thermal_level(&gDev, thermal_level);
    if (gDev.mode == FUXI_FLASH_MODE_OFF) gStrobeDeadline = 0ULL;
    syncStatsLocked();
    IOLockUnlock(gLock);
    notifyService();
    return rc;
}

extern "C" void qcom_pmic_flash_set_display_power(bool on) {
    if (on || !gLock) return;
    IOLockLock(gLock);
    if (gDev.ready && gDev.mode != FUXI_FLASH_MODE_OFF) {
        if (gDev.mode == FUXI_FLASH_MODE_STROBE || !gKeepTorchOnDisplaySleep) {
            gStrobeDeadline = 0ULL;
            gStrobeAutoRestore = 0u;
            (void)fuxi_flash_shutdown(&gDev);
            syncStatsLocked();
        }
    }
    IOLockUnlock(gLock);
    notifyService();
}

extern "C" void qcom_pmic_flash_sleep_quiesce(void) {
    if (!gLock) return;
    IOLockLock(gLock);
    if (gDev.ready && (gDev.mode != FUXI_FLASH_MODE_OFF || gDev.module_en || gDev.lmh_active)) {
        gStrobeDeadline = 0ULL;
        gStrobeAutoRestore = 0u;
        (void)fuxi_flash_shutdown(&gDev);
        syncStatsLocked();
    }
    IOLockUnlock(gLock);
    notifyService();
}

// Lock-free, sleep-free emergency hardware shutoff safe from panic/halt context.
extern "C" void qcom_pmic_flash_panic_shutdown(void) {
    if (!__atomic_load_n(&gPanicReady, __ATOMIC_ACQUIRE)) return;
    if (!gChn.va || gApid < 0 || gOwner != 0) return;
    const uint8_t chs = __atomic_load_n(&gPanicMaxChannels, __ATOMIC_ACQUIRE);
    const bool is4 = (chs == 4u);
    (void)br_write8(gChn.va, gApid, is4 ? FUXI_FLASH4_REG_CHAN_EN : FUXI_FLASH3_REG_CHAN_EN, 0x00u);
    if (is4) {
        (void)br_write8(gChn.va, gApid, FUXI_FLASH4_REG_MITIGATION_SW, 0x00u);
    }
    for (uint8_t ch = 0u; ch < chs && ch < FUXI_FLASH_MAX_CHANS; ++ch) {
        (void)br_write8(gChn.va, gApid,
                        is4 ? FUXI_FLASH4_REG_ITARGET(ch) : FUXI_FLASH3_REG_ITARGET(ch), 0x00u);
        (void)br_write8(gChn.va, gApid,
                        is4 ? FUXI_FLASH4_REG_CHAN_TIMER(ch) : FUXI_FLASH3_REG_CHAN_TIMER(ch), 0x00u);
    }
    (void)br_write8(gChn.va, gApid, is4 ? FUXI_FLASH4_REG_MODULE_EN : FUXI_FLASH3_REG_MODULE_EN, 0x00u);
}

// Backwards-compatible legacy aliases.
extern "C" int fuxi_flash_set_torch(uint32_t level_milli) {
    return qcom_pmic_flash_set_torch(level_milli);
}

extern "C" int fuxi_flash_strobe(uint32_t current_ma, uint32_t duration_ms) {
    return qcom_pmic_flash_strobe(current_ma, duration_ms);
}
