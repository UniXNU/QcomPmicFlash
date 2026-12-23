// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel SM8550 PM8550 4-channel MVFLASH LED driver (spmi@c400000, EE 0, PPID 0x1ee).
// 16 KiB CPU page safe: all MMIO windows are aligned to PAGE_SIZE (>= 16 KiB).
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>

extern "C" {
#include "Sm8550SpmiArbiter.h"
#include "FuxiFlashCore.h"
}

// [0] stage (0 off, 1 mapped, 2 apid found, 3 hw ready, negative error step),
// [1] ppid, [2] apid, [3] owner, [4] type << 8 | subtype,
// [5] current level_milli, [6] current uA/ch, [7] updates_ok, [8] errors, [9] status1 | status2<<8 | status3<<16
extern "C" { volatile int32_t native_flash_stats[10]; }

namespace {
constexpr uint64_t kCore = 0xc400000, kObsrvr = 0xc440000, kChnls = 0xc500000, kCnfg = 0xc42d000;
constexpr uint64_t kMmioPageSize = (PAGE_SIZE > 0x4000ULL) ? static_cast<uint64_t>(PAGE_SIZE) : 0x4000ULL;
constexpr uint64_t kMmioPageMask = kMmioPageSize - 1ULL;

struct Window { IOMemoryMap *map; volatile uint32_t *va; };

Window gCore, gCnfg, gObs, gChn;
br_arbiter gArb;
uint32_t gApids;
int gApid = -1;
int gOwner = -1;
uint32_t gPpid = 0;
uint8_t gChanMask = FUXI_FLASH_DEFAULT_CHAN_MASK;
fuxi_flash_dev_t gDev;
IOLock *gLock;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    const uint64_t alignedBase = base & ~kMmioPageMask;
    const uint64_t pageOff = base & kMmioPageMask;
    const uint64_t alignedSize = (pageOff + size + kMmioPageMask) & ~kMmioPageMask;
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

void syncStats() {
    native_flash_stats[4] = (static_cast<int32_t>(gDev.periph_type) << 8) | gDev.periph_subtype;
    native_flash_stats[5] = static_cast<int32_t>(gDev.current_level_milli);
    native_flash_stats[6] = static_cast<int32_t>(gDev.current_ua_per_chan);
    native_flash_stats[7] = static_cast<int32_t>(gDev.updates_ok);
    native_flash_stats[8] = static_cast<int32_t>(gDev.errors);
    native_flash_stats[9] = static_cast<int32_t>(gDev.last_status1 |
                                                 (static_cast<uint32_t>(gDev.last_status2) << 8) |
                                                 (static_cast<uint32_t>(gDev.last_status3) << 16));
}

void fail(int step, int rc) {
    native_flash_stats[0] = -step;
    printf("[fuxi-flash] init failed step=%d rc=%d ppid=%#x apid=%d owner=%d type=%#x sub=%#x\n",
           step, rc, gPpid, gApid, gOwner, gDev.periph_type, gDev.periph_subtype);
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
    uint32_t foundPpid = 0;
    for (unsigned i = 0; i < sizeof(kCandidatePpids) / sizeof(kCandidatePpids[0]); ++i) {
        int owner = -1;
        int apid = findPpid(kCandidatePpids[i], &owner);
        if (apid < 0) continue;
        uint8_t ptype = 0, psub = 0;
        if (br_read8(gObs.va, &gArb, apid, FUXI_FLASH_REG_TYPE, &ptype) == 0 &&
            ptype == FUXI_FLASH_TYPE_VAL) {
            (void)br_read8(gObs.va, &gArb, apid, FUXI_FLASH_REG_SUBTYPE, &psub);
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
    const int rc = fuxi_flash_probe_and_init(&gDev, gChanMask);
    syncStats();
    if (rc) {
        fail(5, rc);
        IOLockUnlock(gLock);
        return;
    }
    __atomic_store_n(&native_flash_stats[0], 3, __ATOMIC_RELEASE);
    printf("[fuxi-flash] PM8550 MVFLASH ready: ppid=%#x apid=%d ch=%u mask=%#x type=%#x sub=%#x st=(%#x,%#x,%#x)\n",
           gPpid, gApid, gDev.max_channels, gDev.chan_mask, gDev.periph_type, gDev.periph_subtype,
           gDev.last_status1, gDev.last_status2, gDev.last_status3);
    IOLockUnlock(gLock);
}
}  // namespace

extern "C" void fuxi_flash_probe(void) {
    uint32_t enabled = 1;
    PE_parse_boot_argn("flash", &enabled, sizeof enabled);
    if (!enabled) return;
    if (gLock) return;
    uint32_t chans = FUXI_FLASH_DEFAULT_CHAN_MASK;
    if (PE_parse_boot_argn("flash-chans", &chans, sizeof chans) && (chans & 0xfu)) {
        gChanMask = static_cast<uint8_t>(chans & 0xfu);
    }
    gLock = IOLockAlloc();
    if (!gLock) { native_flash_stats[0] = -1; return; }
    thread_t t = nullptr;
    if (kernel_thread_start(probeThread, nullptr, &t) == KERN_SUCCESS) {
        thread_deallocate(t);
    } else {
        native_flash_stats[0] = -1;
    }
}

extern "C" bool fuxi_flash_available(void) {
    return __atomic_load_n(&native_flash_stats[0], __ATOMIC_ACQUIRE) == 3;
}

extern "C" int fuxi_flash_set_torch(uint32_t level_milli) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    const int rc = fuxi_flash_set_torch_level(&gDev, level_milli);
    syncStats();
    const uint32_t ua = gDev.current_ua_per_chan;
    const uint32_t lv = gDev.current_level_milli;
    const uint8_t s1 = gDev.last_status1, s2 = gDev.last_status2, s3 = gDev.last_status3;
    IOLockUnlock(gLock);
    printf("[fuxi-flash] torch level=%u -> %umA/ch rc=%d st=(%#x,%#x,%#x)\n",
           lv, ua / 1000u, rc, s1, s2, s3);
    return rc;
}

extern "C" int fuxi_flash_strobe(uint32_t current_ma, uint32_t duration_ms) {
    if (!gLock) return -19;
    IOLockLock(gLock);
    if (!gDev.ready) {
        IOLockUnlock(gLock);
        return -19;
    }
    const int rc = fuxi_flash_trigger_strobe(&gDev, current_ma, duration_ms);
    syncStats();
    IOLockUnlock(gLock);
    return rc;
}
