/*
 * EpssLock.c - TEMPORARY on-demand test helper for SM8550 (sheng).
 *
 * Plain kernel-mode service (NOT a PnP device driver, NOT auto-start).
 * When loaded via `sc start EpssLock` it maps the four EPSS domains and
 * continuously votes each domain to the highest LUT entry, including the
 * core_count==1 prime turbo row (3187.2 MHz) that the stock SM8550Perf
 * driver skips when computing best_non_turbo.
 *
 * Stock SM8550Perf keeps running untouched. Because it only writes EPSS
 * when its own tracked target changes (and never reads the hardware state
 * back in release builds), this helper's last-writer-wins votes hold the
 * domains at the top state. If this helper crashes the system, a reboot
 * will not load it again (service StartType = demand), so the boot path
 * stays with the original driver.
 *
 * Control device: \\.\EpssLock
 *   IOCTL 0x80002000 -> EPSS_LOCK_STATUS (128 bytes)
 */
#include "win_nt_min.h"
#include "sm8550_mmio.h"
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

#define EPSSLOCK_IOCTL_GET_STATUS   0x80002000U
#define EPSSLOCK_IOCTL_GET_LUT      0x80002004U
#define EPSSLOCK_IOCTL_SET_IDX      0x80002008U
#define EPSSLOCK_IOCTL_LMH_OP       0x8000200CU
#define EPSSLOCK_MAGIC              0x4B4C5045U /* EPLK */

typedef struct _EPSS_LUT_OUT {
    ULONG domain;
    ULONG count;
    ULONG rows[EPSS_MAX_LUT_ENTRIES];
} EPSS_LUT_OUT, *PEPSS_LUT_OUT;

typedef struct _EPSS_SET_IDX_IN {
    ULONG domain;
    ULONG idx;
    ULONG enable;
} EPSS_SET_IDX_IN, *PEPSS_SET_IDX_IN;

typedef struct _EPSS_LMH_IN {
    ULONG domain;
    ULONG action;   /* 0=query, 1=clear intr bit2, 2=write intr_clear value */
    ULONG value;
} EPSS_LMH_IN, *PEPSS_LMH_IN;

typedef struct _EPSS_LMH_OUT {
    ULONG intr_status;   /* 0x30c */
    ULONG intr_clear;    /* 0x308 */
    ULONG dom_state;     /* 0x20 */
    ULONG perf_state;    /* 0x320 */
} EPSS_LMH_OUT, *PEPSS_LMH_OUT;

typedef struct _EPSS_LOCK_STATUS {
    ULONG magic;
    ULONG init_err;
    ULONG lut_count[4];
    ULONG top_idx[4];
    ULONG top_khz[4];
    ULONG vote_readback[4];
    ULONG per_core_dcvs[4];
    ULONG domain_state[4];
    ULONG state_khz[4];
    ULONG ticks;
    ULONG stop;
} EPSS_LOCK_STATUS, *PEPSS_LOCK_STATUS;

static volatile void *g_epss[4];
static ULONG g_lut_count[4];
static uint32_t g_raw[4][EPSS_MAX_LUT_ENTRIES];
static ULONG g_top_idx[4];
static ULONG g_top_khz[4];
static ULONG g_dcvs[4];
static BOOLEAN g_enabled[4];
static volatile LONG g_stop;
static volatile ULONG g_ovr_idx[4];
static volatile ULONG g_ovr_en[4];
static volatile LONG g_ticks;
static PVOID g_thread;
static PDEVICE_OBJECT g_dev;
static UNICODE_STRING g_devname;
static UNICODE_STRING g_symlink;
static ULONG g_init_err;

static const uint32_t g_domain_cpus[4] = { 1U, 3U, 4U, 1U };
static WINSHENG_KLOG g_bootlog;

static inline ULONG epss_lut_khz(uint32_t row) {
    return (row >> 30) ? (EPSS_XO_KHZ * (row & 0xFFU)) : EPSS_GPLL_HALF_KHZ;
}

static void lock_tick(void) {
    for (uint32_t d = 0U; d < 4U; d++) {
        if (!g_epss[d] || !g_enabled[d] || g_lut_count[d] == 0U) continue;
        ULONG idx = __atomic_load_n(&g_ovr_en[d], __ATOMIC_ACQUIRE)
                  ? __atomic_load_n(&g_ovr_idx[d], __ATOMIC_ACQUIRE) : g_top_idx[d];
        if (idx >= g_lut_count[d]) idx = g_lut_count[d] - 1U;
        if (d == 0U) {
            mmio_write32(g_epss[0], EPSS_REG_L3_VOTE, idx);
        } else {
            mmio_write32(g_epss[d], EPSS_REG_PERF_STATE, idx);
            if (g_dcvs[d]) {
                uint32_t ncpu = g_domain_cpus[d];
                for (uint32_t c = 1U; c < ncpu; c++) {
                    mmio_write32(g_epss[d], EPSS_REG_PERF_STATE + c * 4U, idx);
                }
            }
        }
    }
    __atomic_fetch_add(&g_ticks, 1L, __ATOMIC_RELAXED);
}

static VOID NTAPI EpssLockThread(PVOID Context) {
    LARGE_INTEGER iv;
    (void)Context;
    iv.QuadPart = -100000LL; /* 10 ms relative wait */
    while (__atomic_load_n(&g_stop, __ATOMIC_ACQUIRE) == 0) {
        lock_tick();
        KeDelayExecutionThread(KernelMode, FALSE, &iv);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS EpssDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL) {
        ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
        ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
        if (code == EPSSLOCK_IOCTL_GET_STATUS && out_len >= sizeof(EPSS_LOCK_STATUS) &&
            Irp->AssociatedIrp.SystemBuffer != NULL) {
            EPSS_LOCK_STATUS *o = (EPSS_LOCK_STATUS *)Irp->AssociatedIrp.SystemBuffer;
            ULONG i;
            o->magic = EPSSLOCK_MAGIC;
            o->init_err = g_init_err;
            for (i = 0U; i < 4U; i++) {
                o->lut_count[i] = g_lut_count[i];
                o->top_idx[i] = g_top_idx[i];
                o->top_khz[i] = g_top_khz[i];
                o->per_core_dcvs[i] = g_dcvs[i];
                if (g_epss[i] && g_enabled[i]) {
                    o->vote_readback[i] = (i == 0U)
                        ? mmio_read32(g_epss[i], EPSS_REG_L3_VOTE)
                        : mmio_read32(g_epss[i], EPSS_REG_PERF_STATE);
                    o->domain_state[i] = mmio_read32(g_epss[i], EPSS_REG_DOMAIN_STATE);
                    o->state_khz[i] = (o->domain_state[i] & 0xFFU) * EPSS_XO_KHZ;
                } else {
                    o->vote_readback[i] = 0U;
                    o->domain_state[i] = 0U;
                    o->state_khz[i] = 0U;
                }
            }
            o->ticks = (ULONG)__atomic_load_n(&g_ticks, __ATOMIC_RELAXED);
            o->stop = (ULONG)__atomic_load_n(&g_stop, __ATOMIC_RELAXED);
            info = sizeof(EPSS_LOCK_STATUS);
        } else if (code == EPSSLOCK_IOCTL_SET_IDX) {
            ULONG in_len = sl->Parameters.DeviceIoControl.InputBufferLength;
            if (in_len >= sizeof(EPSS_SET_IDX_IN) && Irp->AssociatedIrp.SystemBuffer != NULL) {
                EPSS_SET_IDX_IN *in = (EPSS_SET_IDX_IN *)Irp->AssociatedIrp.SystemBuffer;
                ULONG d = in->domain;
                if (d < 4U) {
                    if (in->enable != 0U && in->idx < g_lut_count[d]) {
                        __atomic_store_n(&g_ovr_idx[d], in->idx, __ATOMIC_RELEASE);
                        __atomic_store_n(&g_ovr_en[d], 1U, __ATOMIC_RELEASE);
                        info = 0;
                    } else if (in->enable == 0U) {
                        __atomic_store_n(&g_ovr_en[d], 0U, __ATOMIC_RELEASE);
                        info = 0;
                    } else {
                        st = STATUS_INVALID_PARAMETER;
                    }
                } else {
                    st = STATUS_INVALID_PARAMETER;
                }
            } else {
                st = STATUS_BUFFER_TOO_SMALL;
            }
        } else if (code == EPSSLOCK_IOCTL_LMH_OP) {
            ULONG in_len = sl->Parameters.DeviceIoControl.InputBufferLength;
            if (in_len >= sizeof(EPSS_LMH_IN) && out_len >= sizeof(EPSS_LMH_OUT) && Irp->AssociatedIrp.SystemBuffer != NULL) {
                EPSS_LMH_IN in;
                in = *(EPSS_LMH_IN *)Irp->AssociatedIrp.SystemBuffer;
                if (in.domain < 4U && g_epss[in.domain] && g_enabled[in.domain]) {
                    volatile void *base = g_epss[in.domain];
                    if (in.action == 1U) {
                        uint32_t v = mmio_read32(base, 0x308U);
                        mmio_write32(base, 0x308U, v | (1U << 2));
                    } else if (in.action == 2U) {
                        mmio_write32(base, 0x308U, in.value);
                    }
                    EPSS_LMH_OUT *o = (EPSS_LMH_OUT *)Irp->AssociatedIrp.SystemBuffer;
                    o->intr_status = mmio_read32(base, 0x30CU);
                    o->intr_clear = mmio_read32(base, 0x308U);
                    o->dom_state = mmio_read32(base, EPSS_REG_DOMAIN_STATE);
                    o->perf_state = mmio_read32(base, EPSS_REG_PERF_STATE);
                    info = sizeof(EPSS_LMH_OUT);
                } else {
                    st = STATUS_INVALID_PARAMETER;
                }
            } else {
                st = STATUS_BUFFER_TOO_SMALL;
            }
        } else if (code == EPSSLOCK_IOCTL_GET_LUT) {
            ULONG in_len = sl->Parameters.DeviceIoControl.InputBufferLength;
            if (in_len >= sizeof(ULONG) && out_len >= sizeof(EPSS_LUT_OUT) && Irp->AssociatedIrp.SystemBuffer != NULL) {
                ULONG d = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
                if (d < 4U) {
                    EPSS_LUT_OUT *o = (EPSS_LUT_OUT *)Irp->AssociatedIrp.SystemBuffer;
                    ULONG cnt = g_lut_count[d];
                    if (cnt > EPSS_MAX_LUT_ENTRIES) cnt = EPSS_MAX_LUT_ENTRIES;
                    o->domain = d;
                    o->count = cnt;
                    for (ULONG k = 0U; k < cnt; k++) o->rows[k] = g_raw[d][k];
                    info = sizeof(EPSS_LUT_OUT);
                } else {
                    st = STATUS_INVALID_PARAMETER;
                }
            } else {
                st = STATUS_BUFFER_TOO_SMALL;
            }
        } else if (code == EPSSLOCK_IOCTL_GET_STATUS) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else {
            st = STATUS_INVALID_DEVICE_REQUEST;
        }
    } else if (sl->MajorFunction == IRP_MJ_CREATE || sl->MajorFunction == IRP_MJ_CLOSE) {
        st = STATUS_SUCCESS;
    } else {
        st = STATUS_INVALID_DEVICE_REQUEST;
    }

    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static void epss_unmap_all(void) {
    for (uint32_t i = 0U; i < 4U; i++) {
        if (g_epss[i]) {
            MmUnmapIoSpace((PVOID)g_epss[i], SM8550_SZ_EPSS_DOMAIN);
            g_epss[i] = NULL;
        }
    }
}

static VOID EpssUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    __atomic_store_n(&g_stop, 1L, __ATOMIC_RELEASE);
    if (g_thread) {
        KeWaitForSingleObject(g_thread, 0, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_thread);
        g_thread = NULL;
    }
    if (g_dev) {
        IoDeleteSymbolicLink(&g_symlink);
        IoDeleteDevice(g_dev);
        g_dev = NULL;
    }
    epss_unmap_all();
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    static const uint64_t epss_pa[4] = {
        SM8550_PA_EPSS_L3, SM8550_PA_EPSS_SILVER, SM8550_PA_EPSS_GOLD, SM8550_PA_EPSS_GOLD_PLUS
    };
    (void)RegistryPath;
    NTSTATUS st;
    uint32_t i;

    g_init_err = 0U;
    __atomic_store_n(&g_stop, 0L, __ATOMIC_RELEASE);
    __atomic_store_n(&g_ticks, 0L, __ATOMIC_RELEASE);

    for (i = 0U; i < 4U; i++) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)epss_pa[i];
        g_epss[i] = MmMapIoSpace(pa, SM8550_SZ_EPSS_DOMAIN, MmNonCached);
        if (!g_epss[i]) {
            g_init_err = STATUS_INSUFFICIENT_RESOURCES;
            st = STATUS_INSUFFICIENT_RESOURCES;
            goto fail;
        }
        if ((mmio_read32(g_epss[i], EPSS_REG_ENABLE) & 1U) == 0U) continue;
        g_enabled[i] = TRUE;
        if (i > 0U && (mmio_read32(g_epss[i], EPSS_REG_DCVS_CTRL) & 1U) != 0U) {
            g_dcvs[i] = 1U;
        }
        ULONG prev = 0U, best_idx = 0U, best_khz = 0U, count = 0U;
        for (uint32_t k = 0U; k < EPSS_MAX_LUT_ENTRIES; k++) {
            uint32_t row = mmio_read32(g_epss[i], EPSS_REG_LUT_BASE + k * EPSS_REG_LUT_ROW_SIZE);
            ULONG khz = epss_lut_khz(row);
            if (k > 0U && khz == prev) break;
            g_raw[i][k] = row;
            count = k + 1U;
            prev = khz;
            if (khz >= best_khz) {
                best_khz = khz;
                best_idx = k;
            }
        }
        g_lut_count[i] = count;
        g_top_idx[i] = best_idx;
        g_top_khz[i] = best_khz;
    }

    RtlInitUnicodeString(&g_devname, L"\\Device\\EpssLock");
    RtlInitUnicodeString(&g_symlink, L"\\DosDevices\\EpssLock");
    st = IoCreateDevice(DriverObject, 0, &g_devname, FILE_DEVICE_UNKNOWN,
                        FILE_DEVICE_SECURE_OPEN, FALSE, &g_dev);
    if (!NT_SUCCESS(st)) {
        g_init_err = (ULONG)st;
        goto fail;
    }
    g_dev->Flags |= DO_BUFFERED_IO;
    st = IoCreateSymbolicLink(&g_symlink, &g_devname);
    if (!NT_SUCCESS(st)) {
        g_init_err = (ULONG)st;
        IoDeleteDevice(g_dev);
        g_dev = NULL;
        goto fail;
    }

    for (i = 0U; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) {
        DriverObject->MajorFunction[i] = EpssDispatch;
    }
    DriverObject->DriverUnload = EpssUnload;

    {
        HANDLE hThread = NULL;
        st = PsCreateSystemThread(&hThread, 0x001F03FFU, NULL, NULL, NULL, EpssLockThread, NULL);
        if (!NT_SUCCESS(st)) {
            g_init_err = (ULONG)st;
            IoDeleteSymbolicLink(&g_symlink);
            IoDeleteDevice(g_dev);
            g_dev = NULL;
            goto fail;
        }
        st = ObReferenceObjectByHandle(hThread, 0x001F03FFU, NULL, KernelMode, &g_thread, NULL);
        ZwClose(hThread);
        if (!NT_SUCCESS(st)) {
            /* Extremely unlikely: stop the worker but do not unmap while it may still run. */
            g_init_err = (ULONG)st;
            __atomic_store_n(&g_stop, 1L, __ATOMIC_RELEASE);
            return st;
        }
    }

    /* One-shot boot log for diagnostics (best effort). */
    klog_reset(&g_bootlog);
    klog_str(&g_bootlog, "[EpssLock] init ok dcvs=");
    for (i = 0U; i < 4U; i++) klog_u32(&g_bootlog, g_dcvs[i]);
    klog_str(&g_bootlog, " lut=");
    for (i = 0U; i < 4U; i++) { klog_u32(&g_bootlog, g_lut_count[i]); klog_char(&g_bootlog, i == 3U ? ' ' : ','); }
    klog_str(&g_bootlog, "top_khz=");
    for (i = 0U; i < 4U; i++) { klog_u32(&g_bootlog, g_top_khz[i]); klog_char(&g_bootlog, i == 3U ? '\r' : ','); }
    klog_char(&g_bootlog, '\n');
    klog_flush(&g_bootlog, L"\\??\\C:\\Users\\Public\\epss_lock.log");

    return STATUS_SUCCESS;

fail:
    epss_unmap_all();
    return st;
}
