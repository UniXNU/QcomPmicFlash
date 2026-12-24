// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel BSD sysctl bridge for QcomPmicFlash (SM8550 PM8550 4-ch MVFLASH & iOS Torch).
// Compile with UniXNU bsd_rec (matching BootDiagExport.c / FairPlayPager.c).
//
// Exposed sysctls:
//   hw.fuxi_torch        (RW int, root): 0=off, 1..1000 continuous torch level
//   hw.fuxi_torch_step   (RW int, root): 0=off, 1..4 iOS Control Center steps
//   hw.fuxi_torch_warm   (RW int, root): 0..1000 warm/cold split permille (500 = symmetric)
//   hw.fuxi_flash_strobe (WO int, root): packed (per_chan_ma << 16) | (duration_ms & 0xffff), 0=off
//   hw.fuxi_flash_state  (RO str):       compact telemetry snapshot
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include "QcomPmicFlash.h"

#define QPF_DC __attribute__((section("__DATA_CONST,__const")))

SYSCTL_DECL(_hw);

static uint32_t g_sysctl_warm_permille = 500u;

static int qpf_require_root(const struct sysctl_req *req) {
    if (!req->newptr) return 0;
    return kauth_cred_getuid(kauth_cred_get()) == 0 ? 0 : EPERM;
}

static int qpf_errno(int rc) {
    if (rc == 0) return 0;
    if (rc < 0) return -rc;
    return EIO;
}

static int qpf_sysctl_torch SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    qcom_pmic_flash_state_t st;
    int value = (qcom_pmic_flash_get_state(&st) == 0 && st.mode == 1u)
        ? (int)st.torch_level_milli : 0;
    int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if ((error = qpf_require_root(req)) != 0) return error;
    if (value < 0 || value > 1000) return EINVAL;
    if (!qcom_pmic_flash_available()) return ENODEV;
    if (value == 0) return qpf_errno(qcom_pmic_flash_off());
    return qpf_errno(qcom_pmic_flash_set_torch_cct((uint32_t)value, g_sysctl_warm_permille));
}

static int qpf_sysctl_torch_step SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    qcom_pmic_flash_state_t st;
    int value = (qcom_pmic_flash_get_state(&st) == 0 && st.mode == 1u)
        ? (int)st.torch_step : 0;
    int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if ((error = qpf_require_root(req)) != 0) return error;
    if (value < 0 || value > 4) return EINVAL;
    if (!qcom_pmic_flash_available()) return ENODEV;
    return qpf_errno(qcom_pmic_flash_set_torch_step((uint32_t)value));
}

static int qpf_sysctl_torch_warm SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int value = (int)g_sysctl_warm_permille;
    int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if ((error = qpf_require_root(req)) != 0) return error;
    if (value < 0 || value > 1000) return EINVAL;
    g_sysctl_warm_permille = (uint32_t)value;
    qcom_pmic_flash_state_t st;
    if (qcom_pmic_flash_get_state(&st) == 0 && st.mode == 1u && st.torch_level_milli > 0u) {
        return qpf_errno(qcom_pmic_flash_set_torch_cct(st.torch_level_milli, g_sysctl_warm_permille));
    }
    return 0;
}

static int qpf_sysctl_flash_strobe SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int packed = 0;
    int error = sysctl_handle_int(oidp, &packed, 0, req);
    if (error || !req->newptr) return error;
    if ((error = qpf_require_root(req)) != 0) return error;
    if (!qcom_pmic_flash_available()) return ENODEV;
    if (packed == 0) return qpf_errno(qcom_pmic_flash_off());
    const uint32_t u = (uint32_t)packed;
    const uint32_t ma = (u >> 16) & 0xffffu;
    const uint32_t ms = u & 0xffffu;
    return qpf_errno(qcom_pmic_flash_strobe(ma, ms));
}

static int qpf_sysctl_flash_state SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    qcom_pmic_flash_state_t st;
    char buf[192];
    if (qcom_pmic_flash_get_state(&st) != 0) {
        snprintf(buf, sizeof(buf), "ready=0");
    } else {
        snprintf(buf, sizeof(buf),
                 "ready=%u mode=%u ppid=0x%x rev=%u sub=0x%x mask=0x%x step=%u lvl=%u "
                 "warm=%u ch=(%u,%u) total=%umA lmh=%u cap=(hw:%u,sw:%u) flt=0x%x st=(0x%x,0x%x,0x%x)",
                 st.ready, st.mode, st.ppid, st.revision, st.periph_subtype, st.chan_mask,
                 st.torch_step, st.torch_level_milli, st.warm_permille,
                 st.chan_ma[0], st.chan_ma[1], st.total_ma, st.lmh_active,
                 st.hw_thermal_cap_ma, st.sw_thermal_cap_ma, st.fault_flags,
                 st.status1, st.status2, st.status3);
    }
    return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static const char d_fuxi_torch[] QPF_DC =
    "PM8550 rear torch brightness (0=off, 1..1000)";
static const char d_fuxi_torch_step[] QPF_DC =
    "PM8550 rear torch iOS Control Center step (0=off, 1..4)";
static const char d_fuxi_torch_warm[] QPF_DC =
    "PM8550 dual-LED warm/cold split permille (0..1000, 500=symmetric)";
static const char d_fuxi_flash_strobe[] QPF_DC =
    "PM8550 flash strobe packed (per_chan_ma<<16 | duration_ms), 0=off";
static const char d_fuxi_flash_state[] QPF_DC =
    "PM8550 MVFLASH live state and fault telemetry";

SYSCTL_PROC(_hw, OID_AUTO, fuxi_torch,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            qpf_sysctl_torch, "I", d_fuxi_torch);
SYSCTL_PROC(_hw, OID_AUTO, fuxi_torch_step,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            qpf_sysctl_torch_step, "I", d_fuxi_torch_step);
SYSCTL_PROC(_hw, OID_AUTO, fuxi_torch_warm,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            qpf_sysctl_torch_warm, "I", d_fuxi_torch_warm);
SYSCTL_PROC(_hw, OID_AUTO, fuxi_flash_strobe,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            qpf_sysctl_flash_strobe, "I", d_fuxi_flash_strobe);
SYSCTL_PROC(_hw, OID_AUTO, fuxi_flash_state,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            qpf_sysctl_flash_state, "A", d_fuxi_flash_state);
