/*
 * SM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS, TSENS v2 Thermal Monitor,
 * and S0ix / Modern Standby Deep Sleep Hardware Coordinator for Xiaomi Pad 6S Pro (sheng).
 *
 * Strictly matches verified mainline Linux (qcom-cpufreq-hw.c, tsens-v2.c, qcom_stats.c,
 * qcom-pdc.c, rpmh-rsc.c):
 *   - EPSS L3/Clusters: 0x17D90000..0x17D93000 (enable=0x00, LUT=0x100, vote=0x90/0x320)
 *   - TSENS0..2:        0x0C271000..0x0C273000 (read-only status @ 0xA0+4*n)
 *   - RPMh Sleep Stats: 0x0C3F0000 (+0x48 = aosd, +0x68 = cxsd, +0x88 = ddr; 32B records)
 *   - PDC v3.2:         0x0B220000 (IRQ_CFG @ 0x0110 + 4*n, bit3=IRQ_ENABLE, bit5=GPIO_STS)
 *   - APPS RSC DRV2:    0x17A20000 (tcs-offset=0xD00, DRV_SOLVER_CONFIG @ 0x04)
 *   - Modern Standby:   PoRegisterPowerSettingCallback(GUID_LOW_POWER_EPOCH) drops EPSS
 *                       floors during S0ix DRIPS, audits PDC wake sources, and logs
 *                       before/after AOSD/CXSD/DDR counters + elapsed sleep duration.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "winsheng_klog.h"

#define EPSS_REG_ENABLE             0x0000U
#define EPSS_REG_DOMAIN_STATE       0x0020U
#define EPSS_REG_L3_VOTE            0x0090U
#define EPSS_REG_DCVS_CTRL          0x00B0U
#define EPSS_REG_LUT_BASE           0x0100U
#define EPSS_REG_LUT_ROW_SIZE       4U
#define EPSS_REG_PERF_STATE         0x0320U
#define EPSS_MAX_LUT_ENTRIES        40U
#define EPSS_XO_KHZ                 19200U
#define EPSS_GPLL_HALF_KHZ          300000U

/* TEMP TEST BUILD: when 1, pin every EPSS domain to its highest LUT state
 * (Silver 2016 MHz, Gold 2803.2 MHz, Prime 3187.2 MHz incl. core_count==1 turbo row, L3 top)
 * and bypass DVFS / thermal step-down while the display is on. */
#ifndef SM8550PERF_TEST_LOCK_MAX
#define SM8550PERF_TEST_LOCK_MAX 1  /* enabled in this temporary test branch */
#endif

#define TSENS_TM_SN_STATUS(n)       (0x00A0U + (n) * 4U)
#define TSENS_SENSOR_VALID_BIT      (1U << 21)
#define TSENS_TEMP_MASK             0x00000FFFU

#define PA_RPMH_STATS               0x0C3F0000ULL
#define SZ_RPMH_STATS               0x0400U
#define RPMH_STATS_OFF              0x0048U /* aosd (0x48), cxsd (0x68), ddr (0x88) */
#define RPMH_RECORD_STRIDE          0x0020U /* struct sleep_stats = 32 bytes */

#define PA_PDC_DRV2                 0x0B220000ULL
#define SZ_PDC_DRV2                 0x2000U
#define PDC_VERSION_REG             0x1000U
#define PDC_IRQ_CFG_BASE            0x0110U
#define PDC_NUM_AUDIT_PINS          143U

#define PA_APPS_RSC_DRV2            0x17A20000ULL
#define SZ_APPS_RSC_DRV2            0x3000U
#define RSC_DRV_SOLVER_CONFIG       0x0004U

#define IOCTL_PERF_GET_STATUS       0x80002000U
#define IOCTL_PERF_SET_CEILING      0x80002004U
#define IOCTL_PERF_GET_SLEEP_STATS  0x80002008U
#define IOCTL_PERF_SET_PRIME_CAP    0x80002018U /* Input: ULONG cap_khz (0 = uncapped / 3.19 GHz) */
#define IOCTL_PERF_GET_PRIME_CAP    0x8000201CU /* Output: ULONG cap_khz */

#define SYS_INFO_PROC_PERF          8U
#define SM8550_MAX_CPUS             8U

typedef struct _SYS_PROC_PERF_INFO {
    int64_t  IdleTime;
    int64_t  KernelTime; /* includes IdleTime on Windows NT */
    int64_t  UserTime;
    int64_t  DpcTime;
    int64_t  InterruptTime;
    uint32_t InterruptCount;
    uint32_t Reserved0;
} SYS_PROC_PERF_INFO;

__declspec(dllimport) NTSTATUS NTAPI ZwQuerySystemInformation(
    ULONG SystemInformationClass,
    PVOID SystemInformation,
    ULONG SystemInformationLength,
    PULONG ReturnLength);

__declspec(dllimport) NTSTATUS NTAPI KeWaitForMultipleObjects(
    ULONG Count,
    PVOID Object[],
    ULONG WaitType,
    ULONG WaitReason,
    int8_t WaitMode,
    BOOLEAN Alertable,
    PLARGE_INTEGER Timeout,
    PVOID WaitBlockArray);

typedef struct _PERF_STATUS_OUT {
    LONG  max_temp_mc;
    ULONG thermal_zone;
    ULONG lut_count[4];
    ULONG current_level[4];
    ULONG current_freq_khz[4];
} PERF_STATUS_OUT;

typedef struct _SLEEP_STAT_REC {
    uint32_t stat_type;
    uint32_t count;
    uint64_t last_entered;
    uint64_t last_exited;
    uint64_t accumulated;
} SLEEP_STAT_REC;

typedef struct _PERF_SLEEP_OUT {
    uint32_t aosd_count;
    uint32_t cxsd_count;
    uint32_t ddr_count;
    uint64_t aosd_accum;
    uint64_t cxsd_accum;
    uint64_t ddr_accum;
    uint32_t standby_entries;
    uint32_t standby_exits;
    uint32_t last_standby_ms;
    uint32_t in_standby;
    uint32_t pdc_version;
    uint32_t pdc_enabled_count;
    uint32_t pdc_pin1_cfg;
    uint32_t rsc_solver_cfg;
} PERF_SLEEP_OUT;

/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} (0=off/standby, 1=on, 2=dim) */
static const uint8_t kGuidConsoleDisplayState[16] = {
    0x56, 0x95, 0xE6, 0x6F, 0x4A, 0x70, 0xA0, 0x47,
    0x8F, 0x24, 0xC2, 0x8D, 0x93, 0x6F, 0xDA, 0x47
};

#define CPU_THERMAL_ZONES           14U
#define CPU_TRIP0_MC                90000
#define CPU_TRIP1_MC                95000
#define CPU_TRIP_HYST_MC            2000
#define THERMAL_NO_TARGET           (-1)

typedef struct _CPU_TZ_STATE {
    LONG    prev_mc;
    BOOLEAN init;
    BOOLEAN trip0_active;
    BOOLEAN trip1_active;
    LONG    target0;
    LONG    target1;
} CPU_TZ_STATE;

typedef struct _PERF_EXT {
    PDEVICE_OBJECT lower_dev;
    PDEVICE_OBJECT pdo;
    volatile void *epss_va[4];   /* L3, Silver, Gold, Prime */
    volatile void *tsens_va[3];  /* TSENS0, TSENS1, TSENS2 */
    volatile void *stats_va;     /* 0x0C3F0000 RPMh sleep stats */
    volatile void *pdc_va;       /* 0x0B220000 PDC v3.2 */
    volatile void *rsc_va;       /* 0x17A20000 apps_rsc DRV2 */
    PVOID          lpe_reg;      /* PoRegisterPowerSettingCallback(GUID_LOW_POWER_EPOCH) handle */
    PVOID          disp_reg;     /* PoRegisterPowerSettingCallback(GUID_CONSOLE_DISPLAY_STATE) handle */
    volatile LONG  max_temp_mc;
    volatile ULONG thermal_zone; /* 0=normal, 1=trip0(90C) active, 2=trip1(95C) active */
    ULONG          lut_count[4];
    ULONG          lut_khz[4][EPSS_MAX_LUT_ENTRIES];
    ULONG          best_non_turbo[4];
    BOOLEAN        per_core_dcvs[4];
    volatile ULONG current_level[4];
    ULONG          lmh_hw_khz[4];
    volatile ULONG standby_entries;
    volatile ULONG standby_exits;
    volatile ULONG last_standby_ms;
    volatile LONG  in_standby;
    volatile LONG  display_off;
    LONGLONG       standby_enter_qpc;
    uint32_t       enter_aosd;
    uint32_t       enter_cxsd;
    uint32_t       enter_ddr;
    volatile LONG  stopping;
    BOOLEAN        started;
    KEVENT         stop_ev;
    KEVENT         wake_ev;
    PVOID          thermal_thread;
    volatile ULONG user_ceiling_pct;
    volatile ULONG prime_cap_khz;        /* Optional Prime (X3) ceiling in kHz; 0 = uncapped (max 3.19 GHz) */
    volatile ULONG applied_pct;
    ULONG          cluster_util[4];      /* L3, Silver(0-2), Gold(3-6), Prime(7) */
    ULONG          ema_khz[4];           /* asymmetric PELT-like target freq (fast attack, smooth decay) */
    LONG           cluster_temp_mc[4];   /* per-cluster TSENS peak (mC) */
    ULONG          cluster_cool_st[4];   /* mainline gov_step_wise cooling state (D1..D3; D0 L3 never thermally cooled) */
    CPU_TZ_STATE   cpu_tz[CPU_THERMAL_ZONES];
    SYS_PROC_PERF_INFO perf_ring[4][SM8550_MAX_CPUS]; /* 4x25ms = 100ms sliding window for 25ms DVFS cadence */
    ULONG          perf_ring_idx;
    ULONG          perf_ring_fill;
    BOOLEAN        wdt_armed;
    volatile void *gicd_va;
    uint32_t       msi_prev_pend;
    volatile ULONG msi_heal_count;
} PERF_EXT;

/* Gunyah hypervisor hardware watchdog SMC ABI (matches UEFI-sheng BootResetCore.h).
 * Read-only status query ONLY: never pet the test-build Gunyah HW WDT from the OS,
 * so a userspace/Setup/OOBE hang can never defeat the 900s hard-reset failsafe! */
#define GH_WDT_STATUS_SMC  0x86000006ULL

static inline uint64_t gunyah_wdt_smc(uint64_t fn, uint64_t *out1) {
    register uint64_t x0 __asm__("x0") = fn;
    register uint64_t x1 __asm__("x1") = 0;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile ("smc #0"
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
        :
        : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17");
    if (out1) *out1 = x1;
    return x0;
}

#ifndef PERF_VERBOSE_LOG
#define PERF_VERBOSE_LOG 0
#endif

static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;
static WINSHENG_KLOG  g_PerfLog;
static WINSHENG_KLOG  g_SleepLog;
static const WCHAR    g_PerfLogPath[]  = L"\\??\\C:\\Users\\Public\\sm8550_perf.log";
static const WCHAR    g_SleepLogPath[] = L"\\??\\C:\\Users\\Public\\sm8550_sleep.log";
static const uint32_t g_DomainCpus[4]  = { 1U, 3U, 4U, 1U };

static inline ULONG epss_lut_khz(uint32_t row) {
    return (row >> 30) ? (EPSS_XO_KHZ * (row & 0xFFU)) : EPSS_GPLL_HALF_KHZ;
}

static void read_rpmh_rec(volatile void *base, uint32_t idx, SLEEP_STAT_REC *out) {
    for (size_t i = 0; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0;
    if (!base) return;
    uint32_t off = RPMH_STATS_OFF + idx * RPMH_RECORD_STRIDE;
    out->stat_type = mmio_read32(base, off + 0x00U);
    out->count     = mmio_read32(base, off + 0x04U);
    uint64_t lo, hi;
    lo = mmio_read32(base, off + 0x08U); hi = mmio_read32(base, off + 0x0CU);
    out->last_entered = lo | (hi << 32);
    lo = mmio_read32(base, off + 0x10U); hi = mmio_read32(base, off + 0x14U);
    out->last_exited = lo | (hi << 32);
    lo = mmio_read32(base, off + 0x18U); hi = mmio_read32(base, off + 0x1CU);
    out->accumulated = lo | (hi << 32);
}

static void fill_sleep_out(PERF_EXT *ext, PERF_SLEEP_OUT *o) {
    for (size_t i = 0; i < sizeof(*o); i++) ((uint8_t *)o)[i] = 0;
    SLEEP_STAT_REC r[3];
    for (uint32_t i = 0; i < 3U; i++) read_rpmh_rec(ext->stats_va, i, &r[i]);
    o->aosd_count = r[0].count; o->aosd_accum = r[0].accumulated;
    o->cxsd_count = r[1].count; o->cxsd_accum = r[1].accumulated;
    o->ddr_count  = r[2].count; o->ddr_accum  = r[2].accumulated;
    o->standby_entries = ext->standby_entries;
    o->standby_exits   = ext->standby_exits;
    o->last_standby_ms = ext->last_standby_ms;
    o->in_standby      = (uint32_t)__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE);
    if (ext->pdc_va) {
        o->pdc_version  = mmio_read32(ext->pdc_va, PDC_VERSION_REG);
        o->pdc_pin1_cfg = mmio_read32(ext->pdc_va, PDC_IRQ_CFG_BASE + 4U * 1U);
        uint32_t en_cnt = 0;
        for (uint32_t p = 0; p < PDC_NUM_AUDIT_PINS; p++) {
            uint32_t cfg = mmio_read32(ext->pdc_va, PDC_IRQ_CFG_BASE + 4U * p);
            if (cfg & (1U << 3)) en_cnt++;
        }
        o->pdc_enabled_count = en_cnt;
    }
    if (ext->rsc_va) {
        o->rsc_solver_cfg = mmio_read32(ext->rsc_va, RSC_DRV_SOLVER_CONFIG);
    }
}

static void discover_epss_luts(PERF_EXT *ext) {
    for (uint32_t d = 0; d < 4; d++) {
        volatile void *base = ext->epss_va[d];
        ext->lut_count[d] = 0;
        ext->best_non_turbo[d] = 0;
        ext->per_core_dcvs[d] = FALSE;
        if (!base) continue;
        if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) continue;
        if (d > 0U && (mmio_read32(base, EPSS_REG_DCVS_CTRL) & 1U) != 0U) {
            ext->per_core_dcvs[d] = TRUE;
        }
        ULONG prev_khz = 0, best_idx = 0, best_khz = 0;
        for (uint32_t i = 0; i < EPSS_MAX_LUT_ENTRIES; i++) {
            uint32_t row = mmio_read32(base, EPSS_REG_LUT_BASE + i * EPSS_REG_LUT_ROW_SIZE);
            ULONG khz = epss_lut_khz(row);
            if (i > 0 && khz == prev_khz) break;
            ext->lut_khz[d][i] = khz;
            ext->lut_count[d] = i + 1U;
            prev_khz = khz;
            if (d > 0 && (((row >> 16) & 7U) == 1U)) continue;
            if (khz >= best_khz) { best_khz = khz; best_idx = i; }
        }
        ext->best_non_turbo[d] = best_idx;
    }
}

static BOOLEAN read_tsens_sensor_mc(volatile void *base, uint32_t s, LONG *out_mc) {
    if (!base || s >= 16U) return FALSE;
    uint32_t r[3];
    int32_t picked = 0;
    BOOLEAN ok = FALSE;
    /* Fast path: read once and accept immediately when TSENS_SENSOR_VALID_BIT is set
     * (avoids 2 extra non-cached MMIO reads per sensor when healthy). */
    r[0] = mmio_read32(base, TSENS_TM_SN_STATUS(s));
    if (r[0] & TSENS_SENSOR_VALID_BIT) {
        uint32_t f = r[0] & TSENS_TEMP_MASK;
        picked = (f & 0x800U) ? ((int32_t)f - 0x1000) : (int32_t)f;
        ok = TRUE;
    } else {
        for (uint32_t k = 1U; k < 3U; k++) {
            r[k] = mmio_read32(base, TSENS_TM_SN_STATUS(s));
            if (r[k] & TSENS_SENSOR_VALID_BIT) {
                uint32_t f = r[k] & TSENS_TEMP_MASK;
                picked = (f & 0x800U) ? ((int32_t)f - 0x1000) : (int32_t)f;
                ok = TRUE;
                break;
            }
        }
        if (!ok) {
            for (uint32_t k = 1U; k < 3U; k++) {
                if ((r[k] & TSENS_TEMP_MASK) == (r[k - 1U] & TSENS_TEMP_MASK)) {
                    uint32_t f = r[k] & TSENS_TEMP_MASK;
                    picked = (f & 0x800U) ? ((int32_t)f - 0x1000) : (int32_t)f;
                    ok = TRUE;
                    break;
                }
            }
        }
    }
    if (!ok) return FALSE;
    LONG mc = (LONG)picked * 100;
    if (mc <= -40000 || mc >= 130000) return FALSE;
    *out_mc = mc;
    return TRUE;
}

static LONG read_tsens_max_mc(volatile void *base) {
    LONG peak = 20000;
    if (!base) return peak;
    for (uint32_t s = 0; s < 16U; s++) {
        LONG mc = 0;
        if (read_tsens_sensor_mc(base, s, &mc) && mc > peak) peak = mc;
    }
    return peak;
}

/* Mainline Linux drivers/thermal/gov_step_wise.c get_target_state() with smooth release
 * (steps down by -1 per interval below trip-hyst to prevent 84C<->95C sawtooth, and steps up
 * if pegged steady at trip1 >= 95C). */
static LONG stepwise_get_target(LONG cur_state, LONG upper, LONG trend, BOOLEAN throttle, BOOLEAN severe, BOOLEAN initialized, LONG old_target) {
    if (!initialized) {
        if (throttle) {
            LONG nxt = cur_state + 1;
            return (nxt > upper) ? upper : nxt;
        }
        return THERMAL_NO_TARGET;
    }
    if (throttle) {
        if (trend > 0 || (severe && trend == 0)) {
            LONG nxt = cur_state + 1;
            return (nxt > upper) ? upper : nxt;
        }
        if (trend < 0) {
            /* Never relax severe trip1 (>=95C) mitigation until temp drops below trip1-hyst. */
            if (severe) {
                return (cur_state > 0) ? cur_state : 1;
            }
            LONG lo = (upper > 0) ? 1 : 0;
            LONG nxt = cur_state - 1;
            if (nxt < lo) nxt = lo;
            if (nxt > upper) nxt = upper;
            return nxt;
        }
    } else if (trend <= 0) {
        if (cur_state > 1) return cur_state - 1;
        return THERMAL_NO_TARGET;
    }
    return old_target;
}

/* Exact mainline Linux sm8550.dtsi 14 CPU thermal-zones + gov_step_wise.c:
 *   Zones 0..2:   cpu0..2-thermal            (TSENS1 1..3)  -> D1 Silver
 *   Zones 3..10:  cpu3..6-{top,bottom}       (TSENS0 5..12) -> D2 Gold/Gold+
 *   Zones 11..13: cpu7-{top,middle,bottom}   (TSENS0 13..15)-> D3 Prime
 *   Trips: trip0 = 90000 mC (hyst 2000), trip1 = 95000 mC (hyst 2000).
 *   D0 (epss_l3) is an interconnect, NOT a thermal cooling device in mainline sm8550.dtsi! */
static LONG update_cluster_stepwise_thermal(PERF_EXT *ext) {
    static const struct { uint8_t tsens; uint8_t sensor; uint8_t domain; } kCpuZones[CPU_THERMAL_ZONES] = {
        { 1,  1, 1 }, { 1,  2, 1 }, { 1,  3, 1 },                         /* cpu0..2 (Silver) */
        { 0,  5, 2 }, { 0,  6, 2 }, { 0,  7, 2 }, { 0,  8, 2 },           /* cpu3..4 top/bot (Gold) */
        { 0,  9, 2 }, { 0, 10, 2 }, { 0, 11, 2 }, { 0, 12, 2 },           /* cpu5..6 top/bot (Gold) */
        { 0, 13, 3 }, { 0, 14, 3 }, { 0, 15, 3 },                         /* cpu7 top/mid/bot (Prime) */
    };

    LONG cpeak[4] = { 20000, 20000, 20000, 20000 };
    ULONG new_cool[4] = { 0, 0, 0, 0 };
    BOOLEAN domain_seen[4] = { FALSE, FALSE, FALSE, FALSE };
    ULONG active_trip = 0U;

    for (uint32_t z = 0; z < CPU_THERMAL_ZONES; z++) {
        uint32_t d = kCpuZones[z].domain;
        LONG cur = 0;
        if (!read_tsens_sensor_mc(ext->tsens_va[kCpuZones[z].tsens], kCpuZones[z].sensor, &cur)) {
            continue;
        }
        domain_seen[d] = TRUE;
        if (cur > cpeak[d]) cpeak[d] = cur;
        if (cur > cpeak[0]) cpeak[0] = cur;

        CPU_TZ_STATE *st = &ext->cpu_tz[z];
        LONG prev = st->init ? st->prev_mc : cur;
        st->prev_mc = cur;

        if (!st->trip0_active) {
            if (cur >= CPU_TRIP0_MC) st->trip0_active = TRUE;
        } else if (cur < (CPU_TRIP0_MC - CPU_TRIP_HYST_MC)) {
            st->trip0_active = FALSE;
        }
        if (!st->trip1_active) {
            if (cur >= CPU_TRIP1_MC) st->trip1_active = TRUE;
        } else if (cur < (CPU_TRIP1_MC - CPU_TRIP_HYST_MC)) {
            st->trip1_active = FALSE;
        }

        if (st->trip1_active && active_trip < 2U) active_trip = 2U;
        else if (st->trip0_active && active_trip < 1U) active_trip = 1U;

        LONG upper = (LONG)ext->best_non_turbo[d];
        LONG cur_st = (LONG)ext->cluster_cool_st[d];
        LONG trend = (cur > prev) ? 1 : ((cur < prev) ? -1 : 0);

        st->target0 = stepwise_get_target(cur_st, upper, trend, st->trip0_active, FALSE, st->init, st->target0);
        st->target1 = stepwise_get_target(cur_st, upper, trend, st->trip1_active, st->trip1_active, st->init, st->target1);
        st->init = TRUE;

        if (st->target0 > (LONG)new_cool[d]) new_cool[d] = (ULONG)st->target0;
        if (st->target1 > (LONG)new_cool[d]) new_cool[d] = (ULONG)st->target1;
    }

    ext->cluster_cool_st[0] = 0U; /* L3 never thermally cooled independently */
    for (uint32_t d = 0; d < 4U; d++) {
        if (d == 0U || domain_seen[d]) {
            ext->cluster_temp_mc[d] = cpeak[d];
            if (d > 0U) ext->cluster_cool_st[d] = new_cool[d];
        }
    }
    ext->thermal_zone = active_trip;

    LONG global_peak = cpeak[0];
    for (uint32_t t = 0; t < 3U; t++) {
        LONG v = read_tsens_max_mc(ext->tsens_va[t]);
        if (v > global_peak) global_peak = v;
    }
    return global_peak;
}

/* Exact mainline sm8550.dtsi cpu{0,3,7}_opp_table -> epss_l3 interconnect mapping (opp-peak-kBps[2] / 32) */
static ULONG mainline_l3_khz_for_cluster(uint32_t domain, ULONG cpu_khz) {
    typedef struct { ULONG cpu_khz; ULONG l3_khz; } L3_MAP;
    static const L3_MAP kSilverL3[] = {
        { 307200U,  307200U }, { 441600U,  384000U }, { 556800U,  499200U }, { 672000U,  499200U },
        { 787200U,  729600U }, { 902400U,  844800U }, { 1017600U, 940800U }, { 1113600U, 1056000U },
        { 1228800U, 1152000U }, { 1344000U, 1267200U }, { 1459200U, 1267200U }, { 1555200U, 1478400U },
        { 1670400U, 1478400U }, { 1785600U, 1478400U }, { 1900800U, 1689600U }, { 2016000U, 1804800U },
    };
    static const L3_MAP kGoldL3[] = {
        { 499200U,  307200U }, { 614400U,  499200U }, { 729600U,  499200U }, { 844800U,  499200U },
        { 940800U,  729600U }, { 1056000U, 729600U }, { 1171200U, 940800U }, { 1286400U, 940800U },
        { 1401600U, 1056000U }, { 1536000U, 1056000U }, { 1651200U, 1267200U }, { 1785600U, 1267200U },
        { 1920000U, 1267200U }, { 2054400U, 1478400U }, { 2188800U, 1478400U }, { 2323200U, 1478400U },
        { 2457600U, 1478400U }, { 2592000U, 1478400U }, { 2707200U, 1478400U }, { 2803200U, 1689600U },
    };
    static const L3_MAP kPrimeL3[] = {
        { 595200U,  307200U }, { 729600U,  499200U }, { 864000U,  499200U }, { 998400U,  729600U },
        { 1132800U, 729600U }, { 1248000U, 940800U }, { 1363200U, 940800U }, { 1478400U, 1056000U },
        { 1593600U, 1056000U }, { 1708800U, 1267200U }, { 1843200U, 1267200U }, { 1977600U, 1267200U },
        { 2092800U, 1478400U }, { 2227200U, 1478400U }, { 2342400U, 1478400U }, { 2476800U, 1478400U },
        { 2592000U, 1478400U }, { 2726400U, 1478400U }, { 2841600U, 1689600U }, { 2956800U, 1689600U },
        { 3187200U, 1689600U },
    };
    const L3_MAP *tbl = (domain == 1U) ? kSilverL3 : ((domain == 2U) ? kGoldL3 : kPrimeL3);
    size_t cnt = (domain == 1U) ? (sizeof(kSilverL3) / sizeof(kSilverL3[0]))
               : ((domain == 2U) ? (sizeof(kGoldL3) / sizeof(kGoldL3[0]))
                                 : (sizeof(kPrimeL3) / sizeof(kPrimeL3[0])));
    ULONG res = tbl[0].l3_khz;
    for (size_t i = 0; i < cnt; i++) {
        res = tbl[i].l3_khz;
        if (tbl[i].cpu_khz >= cpu_khz) break;
    }
    return res;
}

static void vote_epss_level(PERF_EXT *ext, uint32_t domain, ULONG idx) {
    if (domain >= 4U || !ext->epss_va[domain] || ext->lut_count[domain] == 0U) return;
    if (idx >= ext->lut_count[domain]) idx = ext->lut_count[domain] - 1U;
    if (domain == 0U) {
        mmio_write32(ext->epss_va[0], EPSS_REG_L3_VOTE, idx);
    } else {
        /* Mainline qcom-cpufreq-hw.c:123-127: always write reg_perf_state, plus per-core if per_core_dcvs */
        mmio_write32(ext->epss_va[domain], EPSS_REG_PERF_STATE, idx);
        if (ext->per_core_dcvs[domain]) {
            uint32_t ncpu = g_DomainCpus[domain];
            for (uint32_t c = 1; c < ncpu; c++) {
                mmio_write32(ext->epss_va[domain], EPSS_REG_PERF_STATE + c * 4U, idx);
            }
        }
    }
    ext->current_level[domain] = idx;
}

#if SM8550PERF_TEST_LOCK_MAX
static void lock_all_to_top(PERF_EXT *ext) {
    for (uint32_t d = 0U; d < 4U; d++) {
        ULONG top = 0U;
        if (ext->lut_count[d] == 0U) continue;
        for (ULONG i = 1U; i < ext->lut_count[d]; i++) {
            if (ext->lut_khz[d][i] >= ext->lut_khz[d][top]) top = i;
        }
        if (ext->current_level[d] != top) vote_epss_level(ext, d, top);
    }
}
#endif

static void vote_l3_from_clusters(PERF_EXT *ext) {
    if (ext->lut_count[0] == 0U) return;
    ULONG req_l3_khz = 307200U;
    for (uint32_t d = 1U; d < 4U; d++) {
        if (ext->lut_count[d] == 0U) continue;
        ULONG cur_khz = ext->lut_khz[d][ext->current_level[d]];
        ULONG need = mainline_l3_khz_for_cluster(d, cur_khz);
        if (need > req_l3_khz) req_l3_khz = need;
    }
    ULONG best0 = ext->best_non_turbo[0];
    ULONG target0 = 0U;
    for (ULONG i = 0U; i <= best0 && i < ext->lut_count[0]; i++) {
        target0 = i;
        if (ext->lut_khz[0][i] >= req_l3_khz) break;
    }
    if (target0 != ext->current_level[0]) {
        vote_epss_level(ext, 0U, target0);
    }
}

static ULONG compute_domain_max_idx(PERF_EXT *ext, uint32_t d, ULONG ceiling_pct) {
    ULONG best = ext->best_non_turbo[d];
    ULONG cool = ext->cluster_cool_st[d];
    ULONG thermal_max_idx = (cool < best) ? (best - cool) : 0U;
    ULONG user_max_idx = (best * ceiling_pct) / 100U;
    ULONG max_idx = (thermal_max_idx < user_max_idx) ? thermal_max_idx : user_max_idx;
    if (d == 3U) {
        ULONG cap_khz = __atomic_load_n(&ext->prime_cap_khz, __ATOMIC_ACQUIRE);
        if (cap_khz > 0U && ext->lut_count[3] > 0U) {
            ULONG cap_idx = 0U;
            for (ULONG i = 0U; i <= best && i < ext->lut_count[3]; i++) {
                if (ext->lut_khz[3][i] <= cap_khz) {
                    cap_idx = i;
                } else {
                    break;
                }
            }
            if (cap_idx < max_idx) max_idx = cap_idx;
        }
    }
    return max_idx;
}

static void apply_epss_pct(PERF_EXT *ext, ULONG pct) {
    if (pct > 100U) pct = 100U;
    for (uint32_t d = 1U; d < 4U; d++) {
        if (ext->lut_count[d] > 0U) {
            ULONG idx = compute_domain_max_idx(ext, d, pct);
            vote_epss_level(ext, d, idx);
        }
    }
    vote_l3_from_clusters(ext);
    ext->applied_pct = pct;
}

/* Sample real per-CPU utilization via a 4x25ms sliding window (25 ms DVFS responsiveness without
 * 15.6 ms NT clock quantization noise) and run frequency-invariant Linux schedutil:
 *   next_khz = cur_khz * raw_util * 1.25 (with fast saturation ramp & smooth PELT-like decay),
 * reading settled EPSS_REG_DOMAIN_STATE BEFORE voting the next level so LMh telemetry is real. */
#if !SM8550PERF_TEST_LOCK_MAX
static void update_schedutil_epss(PERF_EXT *ext, ULONG ceiling_pct) {
    SYS_PROC_PERF_INFO cur[SM8550_MAX_CPUS];
    ULONG ret_len = 0;
    NTSTATUS st = ZwQuerySystemInformation(SYS_INFO_PROC_PERF, cur, sizeof(cur), &ret_len);
    if (st < 0 || ret_len < sizeof(SYS_PROC_PERF_INFO)) {
        apply_epss_pct(ext, ceiling_pct);
        return;
    }
    ULONG ncpu = ret_len / sizeof(SYS_PROC_PERF_INFO);
    if (ncpu > SM8550_MAX_CPUS) ncpu = SM8550_MAX_CPUS;

    if (ext->perf_ring_fill == 0U) {
        for (ULONG s = 0; s < 4U; s++) {
            for (ULONG c = 0; c < ncpu; c++) ext->perf_ring[s][c] = cur[c];
        }
        ext->perf_ring_idx = 0U;
        ext->perf_ring_fill = 1U;
        apply_epss_pct(ext, ceiling_pct);
        for (uint32_t d = 1U; d < 4U; d++) {
            if (ext->lut_count[d] > 0U) ext->ema_khz[d] = ext->lut_khz[d][ext->current_level[d]];
        }
        return;
    }

    /* Compare against oldest slot in ring (100 ms window once full) AND previous 25 ms slot for burst detection */
    ULONG oldest_slot = (ext->perf_ring_fill < 4U) ? 0U : ext->perf_ring_idx;
    ULONG prev_slot = (ext->perf_ring_idx + 3U) & 3U;

    ULONG cpu_u[SM8550_MAX_CPUS];
    ULONG cpu_burst[SM8550_MAX_CPUS];
    for (ULONG c = 0; c < SM8550_MAX_CPUS; c++) { cpu_u[c] = 0U; cpu_burst[c] = 0U; }

    for (ULONG c = 0; c < ncpu; c++) {
        int64_t d_idle = cur[c].IdleTime - ext->perf_ring[oldest_slot][c].IdleTime;
        int64_t d_tot  = (cur[c].KernelTime - ext->perf_ring[oldest_slot][c].KernelTime) +
                         (cur[c].UserTime   - ext->perf_ring[oldest_slot][c].UserTime);
        if (d_tot > 0) {
            int64_t d_busy = (d_tot > d_idle) ? (d_tot - d_idle) : 0;
            ULONG pct = (ULONG)(((uint64_t)d_busy * 100ULL) / (uint64_t)d_tot);
            cpu_u[c] = (pct > 100U) ? 100U : pct;
        }
        int64_t b_idle = cur[c].IdleTime - ext->perf_ring[prev_slot][c].IdleTime;
        int64_t b_tot  = (cur[c].KernelTime - ext->perf_ring[prev_slot][c].KernelTime) +
                         (cur[c].UserTime   - ext->perf_ring[prev_slot][c].UserTime);
        if (b_tot > 0) {
            int64_t b_busy = (b_tot > b_idle) ? (b_tot - b_idle) : 0;
            ULONG bpct = (ULONG)(((uint64_t)b_busy * 100ULL) / (uint64_t)b_tot);
            cpu_burst[c] = (bpct > 100U) ? 100U : bpct;
        }
        ext->perf_ring[ext->perf_ring_idx][c] = cur[c];
    }
    ext->perf_ring_idx = (ext->perf_ring_idx + 1U) & 3U;
    if (ext->perf_ring_fill < 4U) ext->perf_ring_fill++;

    /* Aggregate per SM8550 EPSS cluster (mainline sm8550.dtsi):
     *   D1 Silver = max(cpu 0..2), D2 Gold/Gold+ = max(cpu 3..6), D3 Prime = cpu 7 */
    ULONG u1 = cpu_u[0], b1 = cpu_burst[0];
    for (ULONG c = 1; c <= 2; c++) {
        if (cpu_u[c] > u1) u1 = cpu_u[c];
        if (cpu_burst[c] > b1) b1 = cpu_burst[c];
    }
    ULONG u2 = cpu_u[3], b2 = cpu_burst[3];
    for (ULONG c = 4; c <= 6; c++) {
        if (cpu_u[c] > u2) u2 = cpu_u[c];
        if (cpu_burst[c] > b2) b2 = cpu_burst[c];
    }
    ULONG u3 = cpu_u[7], b3 = cpu_burst[7];
    ULONG u0 = u1;
    if (u2 > u0) u0 = u2;
    if (u3 > u0) u0 = u3;

    ULONG cl_burst[4] = { 0U, b1, b2, b3 };
    ext->cluster_util[0] = u0;
    ext->cluster_util[1] = u1;
    ext->cluster_util[2] = u2;
    ext->cluster_util[3] = u3;
    ext->applied_pct = ceiling_pct;

    for (uint32_t d = 1U; d < 4U; d++) {
        if (ext->lut_count[d] == 0U) continue;
        ULONG best = ext->best_non_turbo[d];
        ULONG max_idx = compute_domain_max_idx(ext, d, ceiling_pct);

        ULONG cur_khz = ext->lut_khz[d][ext->current_level[d]];
#if PERF_VERBOSE_LOG
        if (ext->epss_va[d]) {
            ULONG lval = mmio_read32(ext->epss_va[d], EPSS_REG_DOMAIN_STATE) & 0xFFU;
            ext->lmh_hw_khz[d] = lval * EPSS_XO_KHZ;
        }
#endif

        /* Mainline Linux frequency-invariant schedutil:
         *   effective_util = (cur_khz / max_khz) * raw_busy  =>  next_khz = cur_khz * raw_busy * 1.25.
         * Clamp BOTH next_khz and existing ema_khz to cap_khz BEFORE smoothing so 75-89% step_up
         * (cur_khz * 1.75) never overshoots past max_khz (e.g. 5.58 GHz on X3) and delays downclocking! */
        ULONG max_khz = ext->lut_khz[d][best];
        ULONG cap_khz = ext->lut_khz[d][max_idx];
        ULONG raw_u = ext->cluster_util[d];
        ULONG eff_u = (cl_burst[d] > raw_u && cl_burst[d] >= 75U) ? cl_burst[d] : raw_u;
        ULONG next_khz = (ULONG)(((uint64_t)cur_khz * (uint64_t)eff_u * 125ULL) / 10000ULL);
        if (eff_u >= 90U) {
            next_khz = cap_khz;
        } else if (eff_u >= 75U) {
            ULONG step_up = (ULONG)(((uint64_t)cur_khz * 175ULL) / 100ULL);
            ULONG mid = max_khz / 2U;
            if (step_up < mid) step_up = mid;
            if (next_khz < step_up) next_khz = step_up;
        }
        if (next_khz > cap_khz) next_khz = cap_khz;
        if (ext->ema_khz[d] > cap_khz) ext->ema_khz[d] = cap_khz;

        if (next_khz >= ext->ema_khz[d]) {
            ext->ema_khz[d] = next_khz; /* Instant upward attack (bounded by cap_khz) */
        } else {
            ext->ema_khz[d] = (ext->ema_khz[d] * 3U + next_khz) / 4U; /* Smooth PELT-like decay */
        }

        ULONG target_idx = 0U;
        for (ULONG i = 0U; i <= max_idx && i < ext->lut_count[d]; i++) {
            target_idx = i;
            if (ext->lut_khz[d][i] >= ext->ema_khz[d]) break;
        }
        if (target_idx > max_idx) target_idx = max_idx;

        if (target_idx != ext->current_level[d]) {
            vote_epss_level(ext, d, target_idx);
        }
    }

    /* Mainline sm8550.dtsi epss_l3 interconnect: driven strictly by active Silver/Gold/Prime OPPs */
    vote_l3_from_clusters(ext);
}

#endif /* !SM8550PERF_TEST_LOCK_MAX */

static void sample_and_log(PERF_EXT *ext) {
    LONG peak = ext->max_temp_mc ? ext->max_temp_mc : update_cluster_stepwise_thermal(ext);
    ULONG zone = ext->thermal_zone;

    klog_str(&g_PerfLog, "[SM8550Perf] Tmax=");
    klog_u32(&g_PerfLog, (uint32_t)(peak / 1000));
    klog_str(&g_PerfLog, "C cool=");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[1]); klog_str(&g_PerfLog, "/");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[2]); klog_str(&g_PerfLog, "/");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[3]);
    klog_str(&g_PerfLog, " z=");
    klog_u32(&g_PerfLog, zone);
    for (uint32_t d = 0; d < 4U; d++) {
        klog_str(&g_PerfLog, " D");
        klog_u32(&g_PerfLog, d);
        klog_str(&g_PerfLog, "=");
        klog_u32(&g_PerfLog, ext->lut_count[d] ? (ext->lut_khz[d][ext->current_level[d]] / 1000U) : 0U);
        klog_str(&g_PerfLog, "MHz(");
        klog_u32(&g_PerfLog, ext->cluster_util[d]);
        klog_str(&g_PerfLog, "%)");
        if (d > 0U && ext->lmh_hw_khz[d] > 0U && ext->lut_count[d] > 0U &&
            ext->lmh_hw_khz[d] + 50000U < ext->lut_khz[d][ext->current_level[d]]) {
            klog_str(&g_PerfLog, "[lmh=");
            klog_u32(&g_PerfLog, ext->lmh_hw_khz[d] / 1000U);
            klog_str(&g_PerfLog, "]");
        }
    }
    if (ext->wdt_armed) {
        klog_str(&g_PerfLog, " wdt=armed(hard)");
    }
    klog_str(&g_PerfLog, "\r\n");
    klog_flush(&g_PerfLog, g_PerfLogPath);
}

/* Guard SM8550 PCIe0 GIC_MSI_FRAME (0x17110000) SPIs 800..831 (WCN7850 Wi-Fi 7).
 * Single 32-bit GICD word (reg index 25 = 800..831): 3 MMIO reads (<1 us) when healthy.
 * If any enabled MSI SPI stays (en=1, pend=1, act=0) across 2 consecutive ticks (>=25 ms),
 * heal that single edge-triggered SPI so WCN7850 REO/TX/MHI rings never wedge permanently. */
static void guard_pcie0_msi_spis(PERF_EXT *ext) {
    if (!ext || !ext->gicd_va) return;
    const uint32_t reg = (800U >> 5) * 4U; /* 25 * 4 = 0x64 -> SPIs 800..831 */
    uint32_t en   = mmio_read32(ext->gicd_va, 0x0100U + reg);
    uint32_t pend = mmio_read32(ext->gicd_va, 0x0200U + reg);
    uint32_t act  = mmio_read32(ext->gicd_va, 0x0300U + reg);
    uint32_t cand = en & pend & ~act;
    uint32_t stuck = cand & ext->msi_prev_pend;
    if (stuck != 0U) {
        for (uint32_t b = 0U; b < 32U; b++) {
            if (stuck & (1U << b)) {
                sm8550_gic_msi_heal_stuck(ext->gicd_va, 800U + b);
                __atomic_fetch_add(&ext->msi_heal_count, 1U, __ATOMIC_RELAXED);
            }
        }
    }
    ext->msi_prev_pend = cand & ~stuck;
}

static VOID NTAPI ThermalMonitorThread(PVOID Context) {
    PERF_EXT *ext = (PERF_EXT *)Context;
    LARGE_INTEGER interval_active, interval_idle;
    interval_active.QuadPart = -250000LL;   /* 25 ms fast schedutil tick while display is ON */
    interval_idle.QuadPart   = -20000000LL; /* 2000 ms low-wake tick while display is OFF / standby (98.75% fewer wakeups) */
    uint32_t ticks = 0;
    PVOID wait_objs[2] = { &ext->stop_ev, &ext->wake_ev };

    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        BOOLEAN in_s0ix = (__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) != 0);
        BOOLEAN disp_off = (__atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE) != 0);
        /* In Modern Standby (in_standby=1), EPSS is already parked at level 0 and PCIe0 MSI
         * guard is paused -> sleep infinitely (0 Hz wakeups) until wake_ev or stop_ev.
         * While screen-off in active S0 (disp_off && !in_s0ix), keep 2s tick for PCIe0 MSI guard. */
        LARGE_INTEGER *cur_iv = in_s0ix ? NULL : (disp_off ? &interval_idle : &interval_active);
        NTSTATUS wt = KeWaitForMultipleObjects(2U, wait_objs, 1U /*WaitAny*/, 0, 0, FALSE, cur_iv, NULL);
        if (wt == STATUS_SUCCESS || __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0) {
            break;
        }
        if (!ext->started) {
            continue;
        }
        if (__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) == 0) {
            guard_pcie0_msi_spis(ext);
        }
        if (__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) != 0 ||
            __atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE) != 0) {
            /* Keep EPSS parked at minimum level 0 while display is off / standby */
            for (uint32_t d = 0; d < 4U; d++) {
                if (ext->lut_count[d] > 0U && ext->current_level[d] != 0U) {
                    vote_epss_level(ext, d, 0U);
                }
            }
            continue;
        }
        ticks++;
#if SM8550PERF_TEST_LOCK_MAX
        lock_all_to_top(ext);
        if ((ticks % 4U) == 1U) {
            ext->max_temp_mc = update_cluster_stepwise_thermal(ext);
        }
#if PERF_VERBOSE_LOG
        if ((ticks % 400U) == 0U) sample_and_log(ext);
#endif
#else
        ULONG prev_cool = ext->cluster_cool_st[1] + ext->cluster_cool_st[2] + ext->cluster_cool_st[3];
        /* Poll 14 CPU thermal zones every 100 ms when hot (>=80C or cooling active), else every 500 ms */
        ULONG therm_mod = (ext->max_temp_mc >= 80000 || prev_cool > 0U) ? 4U : 20U;
        if ((ticks % therm_mod) == 1U) {
            LONG peak = update_cluster_stepwise_thermal(ext);
            ext->max_temp_mc = peak;
        }

        ULONG u_pct = ext->user_ceiling_pct ? ext->user_ceiling_pct : 100U;
        update_schedutil_epss(ext, u_pct);

        ULONG cur_cool = ext->cluster_cool_st[1] + ext->cluster_cool_st[2] + ext->cluster_cool_st[3];
#if PERF_VERBOSE_LOG
        if ((cur_cool != prev_cool) || (ticks % 400U) == 0U) { /* Log on cooling change or every 10s */
            sample_and_log(ext);
        }
#else
        (void)cur_cool; (void)prev_cool;
#endif
#endif
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static void log_sleep_snapshot(PERF_EXT *ext, const char *tag) {
    PERF_SLEEP_OUT o;
    fill_sleep_out(ext, &o);
    klog_str(&g_SleepLog, "[S0ix] ");
    klog_str(&g_SleepLog, tag);
    klog_str(&g_SleepLog, " aosd="); klog_u32(&g_SleepLog, o.aosd_count);
    klog_str(&g_SleepLog, " cxsd="); klog_u32(&g_SleepLog, o.cxsd_count);
    klog_str(&g_SleepLog, " ddr=");  klog_u32(&g_SleepLog, o.ddr_count);
    klog_str(&g_SleepLog, " pdc_en="); klog_u32(&g_SleepLog, o.pdc_enabled_count);
    klog_str(&g_SleepLog, " pin1="); klog_hex32(&g_SleepLog, o.pdc_pin1_cfg);
    klog_str(&g_SleepLog, " rsc="); klog_hex32(&g_SleepLog, o.rsc_solver_cfg);
    klog_str(&g_SleepLog, " last_ms="); klog_u32(&g_SleepLog, o.last_standby_ms);
    klog_str(&g_SleepLog, "\r\n");
    klog_flush(&g_SleepLog, g_SleepLogPath);
}

static NTSTATUS DisplayStateCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    PERF_EXT *ext = (PERF_EXT *)Context;
    if (!ext || !ext->started || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    ULONG dispState = *(const ULONG *)Value; /* 0 = Off (all console displays off / Modern Standby), 1 = On, 2 = Dimmed */
    LARGE_INTEGER freq;
    LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
    if (dispState == 0U) {
        __atomic_store_n(&ext->display_off, 1, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&ext->in_standby, 1, __ATOMIC_ACQ_REL) == 0) {
            ext->standby_entries++;
            ext->standby_enter_qpc = now.QuadPart;
            PERF_SLEEP_OUT snap;
            fill_sleep_out(ext, &snap);
            ext->enter_aosd = snap.aosd_count;
            ext->enter_cxsd = snap.cxsd_count;
            ext->enter_ddr  = snap.ddr_count;
            /* Drop EPSS floors to minimum (level 0) while all displays are off / Modern Standby */
            for (uint32_t d = 0; d < 4U; d++) {
                if (ext->lut_count[d] > 0U) vote_epss_level(ext, d, 0U);
            }
#if PERF_VERBOSE_LOG
            log_sleep_snapshot(ext, "ENTER");
#endif
        }
    } else {
        __atomic_store_n(&ext->display_off, 0, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&ext->in_standby, 0, __ATOMIC_ACQ_REL) != 0) {
            ext->standby_exits++;
            if (freq.QuadPart > 0 && now.QuadPart >= ext->standby_enter_qpc) {
                ext->last_standby_ms = (ULONG)(((uint64_t)(now.QuadPart - ext->standby_enter_qpc) * 1000ULL) / (uint64_t)freq.QuadPart);
            }
            /* Restore EPSS respecting active mainline step_wise cooling state on wake */
            ULONG u_pct = ext->user_ceiling_pct ? ext->user_ceiling_pct : 100U;
            apply_epss_pct(ext, u_pct);
#if SM8550PERF_TEST_LOCK_MAX
            lock_all_to_top(ext);
#endif
            KeSetEvent(&ext->wake_ev, 0, FALSE);
#if PERF_VERBOSE_LOG
            log_sleep_snapshot(ext, "EXIT");
#endif
        }
    }
    return STATUS_SUCCESS;
}

static void perf_cleanup_hw(PERF_EXT *ext) {
    __atomic_store_n(&ext->stopping, 1, __ATOMIC_RELEASE);
    ext->started = FALSE;
    if (ext->thermal_thread) {
        KeSetEvent(&ext->stop_ev, 0, FALSE);
        KeSetEvent(&ext->wake_ev, 0, FALSE);
        KeWaitForSingleObject(ext->thermal_thread, 0, 0, FALSE, NULL);
        ObDereferenceObject(ext->thermal_thread);
        ext->thermal_thread = NULL;
    }
    if (ext->disp_reg) { PoUnregisterPowerSettingCallback(ext->disp_reg); ext->disp_reg = NULL; }
    if (ext->lpe_reg)  { PoUnregisterPowerSettingCallback(ext->lpe_reg);  ext->lpe_reg  = NULL; }
    if (ext->rsc_va)   { MmUnmapIoSpace((PVOID)ext->rsc_va, SZ_APPS_RSC_DRV2); ext->rsc_va = NULL; }
    if (ext->pdc_va)   { MmUnmapIoSpace((PVOID)ext->pdc_va, SZ_PDC_DRV2); ext->pdc_va = NULL; }
    if (ext->stats_va) { MmUnmapIoSpace((PVOID)ext->stats_va, SZ_RPMH_STATS); ext->stats_va = NULL; }
    if (ext->gicd_va)  { MmUnmapIoSpace((PVOID)ext->gicd_va, SM8550_SZ_GICD); ext->gicd_va = NULL; }
    for (uint32_t i = 0; i < 4; i++) {
        if (ext->epss_va[i]) { MmUnmapIoSpace((PVOID)ext->epss_va[i], SM8550_SZ_EPSS_DOMAIN); ext->epss_va[i] = NULL; }
    }
    for (uint32_t i = 0; i < 3; i++) {
        if (ext->tsens_va[i]) { MmUnmapIoSpace((PVOID)ext->tsens_va[i], SM8550_SZ_TSENS_TM); ext->tsens_va[i] = NULL; }
    }
}

static NTSTATUS PerfPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfSysCtrl(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(ext->lower_dev, Irp)) {
            st = Irp->IoStatus.Status;
            if (NT_SUCCESS(st) && !ext->started) {
                static const uint64_t epss_pa[4] = {
                    SM8550_PA_EPSS_L3, SM8550_PA_EPSS_SILVER, SM8550_PA_EPSS_GOLD, SM8550_PA_EPSS_GOLD_PLUS
                };
                static const uint64_t tsens_pa[3] = {
                    SM8550_PA_TSENS0_TM, SM8550_PA_TSENS1_TM, SM8550_PA_TSENS2_TM
                };
                for (uint32_t i = 0; i < 4; i++) {
                    PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)epss_pa[i];
                    ext->epss_va[i] = MmMapIoSpace(pa, SM8550_SZ_EPSS_DOMAIN, MmNonCached);
                }
                for (uint32_t i = 0; i < 3; i++) {
                    PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)tsens_pa[i];
                    ext->tsens_va[i] = MmMapIoSpace(pa, SM8550_SZ_TSENS_TM, MmNonCached);
                }
                {
                    PHYSICAL_ADDRESS pa;
                    pa.QuadPart = (LONGLONG)PA_RPMH_STATS;
                    ext->stats_va = MmMapIoSpace(pa, SZ_RPMH_STATS, MmNonCached);
                    pa.QuadPart = (LONGLONG)PA_PDC_DRV2;
                    ext->pdc_va = MmMapIoSpace(pa, SZ_PDC_DRV2, MmNonCached);
                    pa.QuadPart = (LONGLONG)PA_APPS_RSC_DRV2;
                    ext->rsc_va = MmMapIoSpace(pa, SZ_APPS_RSC_DRV2, MmNonCached);
                    pa.QuadPart = (LONGLONG)SM8550_PA_GICD;
                    ext->gicd_va = MmMapIoSpace(pa, SM8550_SZ_GICD, MmNonCached);
                }
                discover_epss_luts(ext);
                ext->user_ceiling_pct = 100U;
                ext->thermal_zone = 0U;
                apply_epss_pct(ext, 100U);
#if SM8550PERF_TEST_LOCK_MAX
                lock_all_to_top(ext);
#endif
                {
                    uint64_t wdt_st = 0;
                    uint64_t rc = gunyah_wdt_smc(GH_WDT_STATUS_SMC, &wdt_st);
                    if (rc == 0ULL && (wdt_st & 1ULL) != 0ULL) {
                        ext->wdt_armed = TRUE;
                    }
                }
                ext->started = TRUE;
                __atomic_store_n(&ext->stopping, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&ext->display_off, 0, __ATOMIC_RELEASE);
                KeInitializeEvent(&ext->stop_ev, 0 /*NotificationEvent*/, FALSE);
                KeInitializeEvent(&ext->wake_ev, 1 /*SynchronizationEvent*/, FALSE);
                {
                    HANDLE hThread = NULL;
                    if (NT_SUCCESS(PsCreateSystemThread(&hThread, 0x001F03FFU /*THREAD_ALL_ACCESS*/, NULL, NULL, NULL, ThermalMonitorThread, ext))) {
                        PVOID thObj = NULL;
                        if (NT_SUCCESS(ObReferenceObjectByHandle(hThread, 0x001F03FFU, NULL, 0 /*KernelMode*/, &thObj, NULL))) {
                            ext->thermal_thread = thObj;
                        }
                        ZwClose(hThread);
                    }
                }
                (void)PoRegisterPowerSettingCallback(Dev, kGuidConsoleDisplayState, DisplayStateCb, ext, &ext->disp_reg);
                sample_and_log(ext);
                log_sleep_snapshot(ext, "BOOT");
            }
        }
        Irp->IoStatus.Status = st;
        Irp->IoStatus.Information = 0;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;
    }
    if (minor == IRP_MN_REMOVE_DEVICE) {
        perf_cleanup_hw(ext);
        IoDeleteSymbolicLink(&g_SymLink);
        PDEVICE_OBJECT lower = ext->lower_dev;
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL) {
        perf_cleanup_hw(ext);
        Irp->IoStatus.Status = STATUS_SUCCESS;
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL && ext->started) {
        ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
        ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
        ULONG in_len  = sl->Parameters.DeviceIoControl.InputBufferLength;
        if (code == IOCTL_PERF_GET_STATUS && out_len >= sizeof(PERF_STATUS_OUT) && Irp->AssociatedIrp.SystemBuffer) {
#if PERF_VERBOSE_LOG
            sample_and_log(ext);
#endif
            PERF_STATUS_OUT *o = (PERF_STATUS_OUT *)Irp->AssociatedIrp.SystemBuffer;
            o->max_temp_mc = ext->max_temp_mc;
            o->thermal_zone = ext->thermal_zone;
            for (uint32_t d = 0; d < 4; d++) {
                o->lut_count[d] = ext->lut_count[d];
                o->current_level[d] = ext->current_level[d];
                o->current_freq_khz[d] = ext->lut_count[d] ? ext->lut_khz[d][ext->current_level[d]] : 0U;
            }
            info = sizeof(PERF_STATUS_OUT);
        } else if (code == IOCTL_PERF_GET_SLEEP_STATS && out_len >= sizeof(PERF_SLEEP_OUT) && Irp->AssociatedIrp.SystemBuffer) {
            PERF_SLEEP_OUT *o = (PERF_SLEEP_OUT *)Irp->AssociatedIrp.SystemBuffer;
            fill_sleep_out(ext, o);
            info = sizeof(PERF_SLEEP_OUT);
#define IOCTL_PERF_GET_GIC_SPI      0x80002010UL

        } else if (code == IOCTL_PERF_SET_CEILING && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG pct = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (pct < 1U) pct = 1U;
            if (pct > 100U) pct = 100U;
            __atomic_store_n(&ext->user_ceiling_pct, pct, __ATOMIC_RELEASE);
            if (__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) == 0 &&
                __atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE) == 0) {
                KeSetEvent(&ext->wake_ev, 0, FALSE);
            }
        } else if (code == IOCTL_PERF_SET_PRIME_CAP && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG cap_khz = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (cap_khz > 0U && cap_khz < 595200U) cap_khz = 595200U;
            __atomic_store_n(&ext->prime_cap_khz, cap_khz, __ATOMIC_RELEASE);
            if (__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) == 0 &&
                __atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE) == 0) {
                KeSetEvent(&ext->wake_ev, 0, FALSE);
            }
        } else if (code == IOCTL_PERF_GET_PRIME_CAP && out_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            *(ULONG *)Irp->AssociatedIrp.SystemBuffer = __atomic_load_n(&ext->prime_cap_khz, __ATOMIC_ACQUIRE);
            info = sizeof(ULONG);
        } else if (code == IOCTL_PERF_GET_GIC_SPI && in_len >= 8U && Irp->AssociatedIrp.SystemBuffer) {
            uint32_t base_id = ((const uint32_t *)Irp->AssociatedIrp.SystemBuffer)[0];
            uint32_t count   = ((const uint32_t *)Irp->AssociatedIrp.SystemBuffer)[1];
            if (count > 64U) count = 64U;
            if (out_len < count * sizeof(SM8550_GIC_SPI_INFO)) {
                st = STATUS_BUFFER_TOO_SMALL;
            } else if (!ext->gicd_va) {
                st = STATUS_INSUFFICIENT_RESOURCES;
            } else {
                SM8550_GIC_SPI_INFO *arr = (SM8550_GIC_SPI_INFO *)Irp->AssociatedIrp.SystemBuffer;
                for (uint32_t i = 0; i < count; i++) {
                    (void)sm8550_gic_spi_info(ext->gicd_va, base_id + i, &arr[i]);
                }
                info = count * sizeof(SM8550_GIC_SPI_INFO);
            }
        } else if (code == 0x80002014UL && out_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            *(ULONG *)Irp->AssociatedIrp.SystemBuffer = __atomic_load_n(&ext->msi_heal_count, __ATOMIC_RELAXED);
            info = sizeof(ULONG);
        } else if (out_len >= sizeof(LONG) && Irp->AssociatedIrp.SystemBuffer) {
            *(LONG *)Irp->AssociatedIrp.SystemBuffer = ext->max_temp_mc;
            info = sizeof(LONG);
        } else {
            st = STATUS_BUFFER_TOO_SMALL;
        }
    }
    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS PerfAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT PhysicalDeviceObject) {
    PDEVICE_OBJECT fdo = NULL;
    RtlInitUnicodeString(&g_DevName, L"\\Device\\SM8550Perf");
    RtlInitUnicodeString(&g_SymLink, L"\\DosDevices\\SM8550Perf");
    NTSTATUS st = IoCreateDevice(DriverObject, sizeof(PERF_EXT), &g_DevName, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st)) return st;
    PERF_EXT *ext = (PERF_EXT *)fdo->DeviceExtension;
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->pdo = PhysicalDeviceObject;
    ext->lower_dev = IoAttachDeviceToDeviceStack(fdo, PhysicalDeviceObject);
    if (!ext->lower_dev) { IoDeleteDevice(fdo); return STATUS_UNSUCCESSFUL; }
    IoCreateSymbolicLink(&g_SymLink, &g_DevName);
    fdo->Flags |= DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID PerfUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = PerfUnload;
    DriverObject->DriverExtension->AddDevice = PerfAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = PerfDispatch;
    DriverObject->MajorFunction[IRP_MJ_POWER] = PerfPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = PerfSysCtrl;
    DriverObject->MajorFunction[IRP_MJ_PNP] = PerfPnp;
    return STATUS_SUCCESS;
}
