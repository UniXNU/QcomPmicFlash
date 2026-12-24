// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel IOKit IOService + IOUserClient publisher for QcomPmicFlash (iOS 27 Torch & Flash).
//
// Follows the UniXNU late-registration pattern (QcomDsiBacklight.cpp / ThermalLevel.cpp):
// build scripts strip __DATA,__mod_init_func with strip_mod_init() and globalize
// __GLOBAL__sub_I_QcomPmicFlashService.cpp; FuxiFlashProbe.cpp invokes
// qcom_pmic_flash_service_probe() after PM8550 MVFLASH hardware init succeeds.
#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)

#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <string.h>

extern "C" {
#include "FuxiFlashCore.h"
#include "QcomPmicFlash.h"
extern kmod_info_t g_kernel_kmod_info;
void qcom_pmic_flash_service_static_init(void) __asm__("__GLOBAL__sub_I_QcomPmicFlashService.cpp");
}

enum {
    kQcomFlashSelectorGetState     = 0,  // structOut: qcom_pmic_flash_state_t
    kQcomFlashSelectorSetTorch     = 1,  // scalarIn[0]: level_milli (0..1000)
    kQcomFlashSelectorSetTorchStep = 2,  // scalarIn[0]: step (0..4)
    kQcomFlashSelectorSetTorchCct  = 3,  // scalarIn[0]: level_milli, scalarIn[1]: warm_permille (0..1000)
    kQcomFlashSelectorStrobe       = 4,  // scalarIn[0]: per_chan_ma, scalarIn[1]: duration_ms
    kQcomFlashSelectorStrobeCct    = 5,  // scalarIn[0]: total_ma, scalarIn[1]: warm_permille, scalarIn[2]: duration_ms
    kQcomFlashSelectorOff          = 6,  // no args
    kQcomFlashSelectorClearFaults  = 7,  // no args
    kQcomFlashSelectorCount        = 8,
};

class QcomPmicFlash;

namespace {
QcomPmicFlash *volatile gFlashService = nullptr;

IOReturn errnoToIOReturn(int rc) {
    if (rc == 0) return kIOReturnSuccess;
    if (rc == -16) return kIOReturnBusy;
    if (rc == -22) return kIOReturnBadArgument;
    if (rc == -19) return kIOReturnNotReady;
    if (rc == -13) return kIOReturnNotPrivileged;
    if (rc == -11) return kIOReturnNotPermitted;
    return kIOReturnIOError;
}

uint32_t normalizeTorchLevel(uint32_t raw) {
    if (raw == 0u) return 0u;
    if (raw <= FUXI_FLASH_LEVEL_MAX) return raw;
    if (raw <= 65536u) {
        // Accept Q16 [0..65536] fractional torch brightness (e.g. CoreMedia / AVFlashlight fixed-point).
        uint32_t lvl = static_cast<uint32_t>((static_cast<uint64_t>(raw) * FUXI_FLASH_LEVEL_MAX + 32768ULL) >> 16);
        return lvl > FUXI_FLASH_LEVEL_MAX ? FUXI_FLASH_LEVEL_MAX : (lvl ? lvl : 1u);
    }
    return FUXI_FLASH_LEVEL_MAX;
}

bool clientHasFlashAccess(task_t task) {
    if (!task) return false;
    if (IOUserClient::clientHasPrivilege(task, kIOClientPrivilegeAdministrator) == kIOReturnSuccess) {
        return true;
    }
    static const char *const kEntitlements[] = {
        "com.apple.camera.iokit-user-access",
        "com.apple.private.flashlight",
        "com.apple.coremedia.flashlight",
    };
    for (unsigned i = 0; i < sizeof(kEntitlements) / sizeof(kEntitlements[0]); ++i) {
        OSObject *ent = IOUserClient::copyClientEntitlement(task, kEntitlements[i]);
        const bool ok = (ent == kOSBooleanTrue);
        OSSafeReleaseNULL(ent);
        if (ok) return true;
    }
    return false;
}
}  // namespace

class QcomPmicFlash : public IOService {
    OSDeclareDefaultStructors(QcomPmicFlash)

public:
    void publishState() {
        qcom_pmic_flash_state_t st{};
        if (qcom_pmic_flash_get_state(&st) != 0) return;

        OSDictionary *dict = OSDictionary::withCapacity(20);
        if (!dict) return;

        auto setU32 = [&](const char *key, uint32_t val) {
            if (OSNumber *n = OSNumber::withNumber(val, 32)) {
                dict->setObject(key, n);
                n->release();
            }
        };
        setU32("Ready", st.ready);
        setU32("Mode", st.mode);
        setU32("Revision", st.revision);
        setU32("PeriphType", st.periph_type);
        setU32("PeriphSubtype", st.periph_subtype);
        setU32("MaxChannels", st.max_channels);
        setU32("ChanMask", st.chan_mask);
        setU32("ActiveMask", st.active_mask);
        setU32("TorchLevelMilli", st.torch_level_milli);
        setU32("TorchStep", st.torch_step);
        setU32("TorchStepsMax", FUXI_FLASH_TORCH_STEPS);
        setU32("WarmPermille", st.warm_permille);
        setU32("Chan0Ma", st.chan_ma[0]);
        setU32("Chan1Ma", st.chan_ma[1]);
        setU32("TotalMa", st.total_ma);
        setU32("MaxTotalMa", FUXI_FLASH_MAX_TOTAL_MA);
        setU32("HwThermalCapMa", st.hw_thermal_cap_ma);
        setU32("SwThermalCapMa", st.sw_thermal_cap_ma);
        setU32("LmhActive", st.lmh_active);
        setU32("FaultFlags", st.fault_flags);
        setProperty("QcomPmicFlashState", dict);
        dict->release();
    }

    bool startFlashService() {
        setName("QcomPmicFlash");
        setProperty(kIOUserClientClassKey, "QcomPmicFlashUserClient");
        setProperty("NativeSandboxGrantProcess", "cameracaptured,mediaserverd,SpringBoard,backboardd");
        setProperty("torch-available", kOSBooleanTrue);
        setProperty("flash-available", kOSBooleanTrue);
        setProperty("torch-steps", FUXI_FLASH_TORCH_STEPS, 32);
        publishState();
        __atomic_store_n(&gFlashService, this, __ATOMIC_RELEASE);
        registerService();
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        if (OSNumber *off = OSDynamicCast(OSNumber, dict->getObject("flash-off"))) {
            if (off->unsigned32BitValue() != 0u) {
                return errnoToIOReturn(qcom_pmic_flash_off());
            }
        }
        if (OSNumber *clr = OSDynamicCast(OSNumber, dict->getObject("clear-faults"))) {
            if (clr->unsigned32BitValue() != 0u) {
                return errnoToIOReturn(qcom_pmic_flash_clear_faults());
            }
        }
        if (OSNumber *thm = OSDynamicCast(OSNumber, dict->getObject("thermal-level"))) {
            return errnoToIOReturn(qcom_pmic_flash_set_thermal_level(thm->unsigned32BitValue()));
        }
        if (OSNumber *strobeMa = OSDynamicCast(OSNumber, dict->getObject("flash-strobe-ma"))) {
            OSNumber *strobeMs = OSDynamicCast(OSNumber, dict->getObject("flash-strobe-ms"));
            const uint32_t ms = strobeMs ? strobeMs->unsigned32BitValue() : FUXI_FLASH_DT_DEFAULT_DURATION_MS;
            return errnoToIOReturn(qcom_pmic_flash_strobe(strobeMa->unsigned32BitValue(), ms));
        }
        if (OSNumber *step = OSDynamicCast(OSNumber, dict->getObject("torch-step"))) {
            return errnoToIOReturn(qcom_pmic_flash_set_torch_step(step->unsigned32BitValue()));
        }
        if (OSNumber *torchMa = OSDynamicCast(OSNumber, dict->getObject("torch-ma"))) {
            const uint32_t ma = torchMa->unsigned32BitValue();
            return errnoToIOReturn(qcom_pmic_flash_set_torch_ma(ma, ma));
        }
        if (OSNumber *lvl = OSDynamicCast(OSNumber, dict->getObject("torch-level"))) {
            const uint32_t norm = normalizeTorchLevel(lvl->unsigned32BitValue());
            OSNumber *warm = OSDynamicCast(OSNumber, dict->getObject("torch-warm"));
            const uint32_t warmPermille = warm ? warm->unsigned32BitValue() : FUXI_FLASH_CCT_SYMMETRIC;
            return errnoToIOReturn(qcom_pmic_flash_set_torch_cct(norm, warmPermille));
        }
        return kIOReturnUnsupported;
    }
};

class QcomPmicFlashUserClient : public IOUserClient {
    OSDeclareDefaultStructors(QcomPmicFlashUserClient)
    task_t fTask = nullptr;

public:
    bool initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) return false;
        if (!clientHasFlashAccess(owningTask)) return false;
        fTask = owningTask;
        return true;
    }

    bool start(IOService *provider) override {
        if (!OSDynamicCast(QcomPmicFlash, provider)) return false;
        return IOUserClient::start(provider);
    }

    IOReturn clientClose() override {
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        if (!args || selector >= kQcomFlashSelectorCount) return kIOReturnBadArgument;

        switch (selector) {
        case kQcomFlashSelectorGetState: {
            if (!args->structureOutput || args->structureOutputSize < sizeof(qcom_pmic_flash_state_t)) {
                return kIOReturnBadArgument;
            }
            qcom_pmic_flash_state_t st{};
            const int rc = qcom_pmic_flash_get_state(&st);
            if (rc) return errnoToIOReturn(rc);
            memcpy(args->structureOutput, &st, sizeof(st));
            args->structureOutputSize = sizeof(st);
            return kIOReturnSuccess;
        }
        case kQcomFlashSelectorSetTorch: {
            if (!args->scalarInput || args->scalarInputCount < 1u) return kIOReturnBadArgument;
            const uint32_t lvl = normalizeTorchLevel(static_cast<uint32_t>(args->scalarInput[0]));
            return errnoToIOReturn(qcom_pmic_flash_set_torch(lvl));
        }
        case kQcomFlashSelectorSetTorchStep: {
            if (!args->scalarInput || args->scalarInputCount < 1u) return kIOReturnBadArgument;
            return errnoToIOReturn(qcom_pmic_flash_set_torch_step(static_cast<uint32_t>(args->scalarInput[0])));
        }
        case kQcomFlashSelectorSetTorchCct: {
            if (!args->scalarInput || args->scalarInputCount < 2u) return kIOReturnBadArgument;
            const uint32_t lvl = normalizeTorchLevel(static_cast<uint32_t>(args->scalarInput[0]));
            const uint32_t warm = static_cast<uint32_t>(args->scalarInput[1]);
            return errnoToIOReturn(qcom_pmic_flash_set_torch_cct(lvl, warm));
        }
        case kQcomFlashSelectorStrobe: {
            if (!args->scalarInput || args->scalarInputCount < 2u) return kIOReturnBadArgument;
            return errnoToIOReturn(qcom_pmic_flash_strobe(static_cast<uint32_t>(args->scalarInput[0]),
                                                          static_cast<uint32_t>(args->scalarInput[1])));
        }
        case kQcomFlashSelectorStrobeCct: {
            if (!args->scalarInput || args->scalarInputCount < 3u) return kIOReturnBadArgument;
            return errnoToIOReturn(qcom_pmic_flash_strobe_cct(static_cast<uint32_t>(args->scalarInput[0]),
                                                              static_cast<uint32_t>(args->scalarInput[1]),
                                                              static_cast<uint32_t>(args->scalarInput[2])));
        }
        case kQcomFlashSelectorOff:
            return errnoToIOReturn(qcom_pmic_flash_off());
        case kQcomFlashSelectorClearFaults:
            return errnoToIOReturn(qcom_pmic_flash_clear_faults());
        default:
            return kIOReturnUnsupported;
        }
    }
};

OSDefineMetaClassAndStructors(QcomPmicFlash, IOService)
OSDefineMetaClassAndStructors(QcomPmicFlashUserClient, IOUserClient)

extern "C" void qcom_pmic_flash_service_notify(void) {
    if (QcomPmicFlash *svc = __atomic_load_n(&gFlashService, __ATOMIC_ACQUIRE)) {
        svc->publishState();
    }
}

extern "C" void qcom_pmic_flash_service_probe(void) {
    static bool started = false;
    if (started) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return;
    qcom_pmic_flash_service_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) return;

    IOService *platform = IOService::getPlatform();
    if (!platform) return;
    QcomPmicFlash *svc = OSTypeAlloc(QcomPmicFlash);
    if (!svc || !svc->init() || !svc->attach(platform) || !svc->startFlashService()) {
        if (svc) svc->release();
        return;
    }
    svc->release();
    started = true;
}

#endif  // KERNEL || XNU_KERNEL_PRIVATE
