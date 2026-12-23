/* SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * SM-T970 (SM8250/kona) USB CDC-ACM Control Channel Driver for iPadOS 18.
 *
 * Hardware facts and precedents:
 *  - MUIC: MAX77705 I2C slave 0x25 via TLMM North GPIO 28 (SDA) / 29 (SCL)
 *    (ref/gts7xl-mainline/tools/usbroute.c, MIT; ref/G986N-iOS, BSD-2-Clause)
 *  - DWC3 core: 0x0a600000, QSCRATCH glue: 0x0a6f8800 (ref/UniXNU-pong, BSD-2-Clause-Patent)
 *  - GCC Clocks/GDSC: 0x00100000 (SM8250 gcc-sm8250.c, USB30_PRIM_GDSC=0xf004, Master CBCR=0xf010)
 *  - Apps SMMU: 0x15000000, SID 0 read-only check (SMMUv2 global registers owned by TZ/Hypervisor)
 *  - IMEM reboot: 0x146bf65c = 0x77665502 (ref/gts7xl-mainline/linux-patches)
 *  - Ramoops console: 0x9FA40000 (0001-pong-darwin24.patch)
 *  - Framebuffer: vinfo.v_baseaddr (2800x1752 BGRA)
 *  - Touch injection: pong_touch_post(type, finger, x, y)
 *  - Thread snapshot: pong_dump_task_threads_pmsg(task, comm, pid, sec)
 *  - Standard USB CDC-ACM: driverless on Windows 10/11 (usbser.sys)
 */

#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/crc.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/reboot.h>
#include <console/video_console.h>
#include <sys/pong_usb_ctl.h>
#include <sys/bsdtask_info.h>
#include <IOKit/IOLib.h>
#include <kern/kalloc.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern void *IOMallocContiguous(vm_size_t size, vm_size_t alignment, IOPhysicalAddress *physicalAddress);
extern void IOFreeContiguous(void *address, vm_size_t size);
int pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len);
extern void pong_ramoops_diagnostic_write(const char *buf, int len);
extern unsigned int vm_page_free_count;

typedef int (*proc_iterate_fn_t)(proc_t, void *);
#define PROC_ALLPROCLIST        (1U << 0)
extern void proc_iterate(unsigned int flags, proc_iterate_fn_t callout, void *arg, proc_iterate_fn_t filterfn, void *filterarg);
extern const char *proc_best_name(proc_t p);
extern int reboot_kernel(int howto, char *bootstr);
/* bsd/vfs/vfs_syscalls.c: the in-kernel sync power management uses; returns within sync_timeout seconds */
extern int sync_internal(void);
static bool reboot_nosync;   /* `reboot force`: restart without the file system sync */
extern bool pong_pmic_restart_reason(unsigned reason);   /* pong_buttons.c */
extern uint32_t pong_pmic_restart_result;
extern int pong_pon_dump(char *out, size_t cap);
static bool reboot_recovery_warm;                         /* `reboot-recovery warm` */
extern task_t proc_task(proc_t);
extern int proc_pid(proc_t);
extern void pong_dump_task_threads_pmsg(task_t task, const char *comm, int pid, uint32_t snap_sec);
extern void pong_touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y);
extern uint64_t pong_cpu_idle_mach(unsigned int cpu);
extern int pong_cpu_perf_status(char *out, size_t cap);
extern int pong_cpu_perf_set(const char *what, int value);   /* `cpuperf limit C`, `cpuperf park 0|1` (z132) */
extern int pong_prefer_cluster;
extern kern_return_t pong_task_prefer_cluster(task_t task, uint32_t cluster_id);
extern task_t kernel_task;
/* ArmCpu (T970 patch): per-core IPIs asked for, IPIs taken, timer interrupts taken */
extern volatile uint64_t armcpu_ipi_sent[8], armcpu_ipi_recv[8], armcpu_timer_recv[8];
extern volatile uint64_t armcpu_ipi_max_ticks, armcpu_ipi_slow;   /* ArmCpu: one IPI send, in 19.2 MHz ticks */
/* ArmCpu (T970 patch): raw GIC access and the way an IPI is raised (0 ISPENDR, 1 SGI, 2 SETSPI_NSR) */
extern volatile uint32_t armcpu_ipi_mode;
extern uint32_t armcpu_ipi_spi_base(void);
extern uint32_t armcpu_gic_peek(uint32_t off);
extern void armcpu_gic_poke(uint32_t off, uint32_t value);
extern uint32_t armcpu_redist_peek(uint32_t cpu, uint32_t off);
extern void armcpu_redist_poke(uint32_t cpu, uint32_t off, uint32_t value);
extern void armcpu_icc_state(uint64_t out[6]);
/* ArmCpu (T970 patch): the fallback for IPIs that never arrive, and where the IPIs went */
extern volatile uint32_t armcpu_idle_tick_us, armcpu_timer_ipi, armcpu_idle_registered;
extern volatile uint64_t armcpu_idle_wakes[8], armcpu_ipi_last_ms[8], armcpu_sgi_recv[8];
extern volatile uint32_t armcpu_ipi_cfg[8][4];
extern uint64_t armcpu_now_ms(void);
/* pong_wifi_link.c: PCIe0 power-up and link training to the Wi-Fi chip; one result line each */
extern int pong_wifi_link_up(char *reply, size_t reply_len);
extern int pong_wifi_link_down(char *reply, size_t reply_len);
extern int pong_wifi_mhi_read(char *reply, size_t reply_len);
extern int pong_wifi_stage3a(char *reply, size_t reply_len, int banks);
extern int pong_wifi_stage3b(char *reply, size_t reply_len, int what);
extern int pong_wifi_stage3c(char *reply, size_t reply_len, int what);
extern int pong_wifi_stage3d(char *reply, size_t reply_len, int what);
extern int pong_wifi_stage4(char *reply, size_t reply_len, int what);
/* pong_backlight_t970.c: DSI0 DCS backlight probe; one result line (mode 0 read, 1 write) */
extern int pong_backlight_usb(char *reply, size_t reply_cap, int mode, uint32_t level);
/* IOPMPowerSource.cpp: battery temperature in tenths of a degree, -32768 until the gauge was read */
extern int pong_battery_last_decic;
extern int pong_battery_last_permille, pong_battery_last_ma;
/* z132: coulomb counter (mAh) and its sample time, `chgoff` request and state (IOPMPowerSource.cpp) */
extern int pong_battery_last_qh, pong_chg_hold_state;
extern uint64_t pong_battery_last_at;
extern volatile int pong_chg_hold_min;
extern uint8_t pong_charger_cnfg[14];      /* CHG_CNFG_00..12 as the battery thread last read them, [13] = valid */
/* pong_gpu_probe.c: staged Adreno 650 power/clock/SMMU/RBBM probe; one result line */
extern int pong_gpu_probe_usb(char *reply, size_t reply_cap, int mode);
extern int pong_adsp_usb(char *reply, size_t reply_cap, int mode);
extern int pong_bt_usb(char *reply, size_t reply_cap, int mode);
extern int pong_wifi_stack_usb(char *reply, size_t reply_cap, int what);   /* pong_wifi_stack.c */
extern int pong_wifi_tools_usb(char *reply, size_t reply_cap, int what);   /* pong_wifi_tools.c */
extern int pong_wifi_tools_nettest(char *reply, size_t cap, const char *args);   /* `nettest [dns]` */
extern int pong_wifi_tools_fileget(char *reply, size_t cap, const char *args);   /* `fileget <path> <offset>` */
extern int pong_wifi_tools_fileraw(char *reply, size_t cap, const char *args, const uint8_t **data, uint32_t *len);
extern int pong_proc_diag_usb(char *reply, size_t cap, const char *cmd);   /* `exits`, `ps`, `filels` (pong_wifi_tools.c) */
extern int pong_launch_policy_usb(char *reply, size_t cap, const char *args);   /* `launchpolicy [write|clear]` */
extern int pong_gpu_gmu_gx(unsigned perf, char *reply, size_t cap);   /* `gpuprobe gxon` (pong_gpu_gmu.c) */
extern int pong_gpu_gmu_perf(int perf, char *reply, size_t cap);   /* z162 `gpuprobe perf [1..7]` (pong_gpu_gmu.c) */
extern int pong_gpu_cp_init(char *reply, size_t cap);                 /* `gpuprobe cpinit` (pong_gpu_gmu.c) */
extern int pong_gpu_cp_zap(char *reply, size_t cap);                  /* `gpuprobe cpzap` (pong_gpu_gmu.c) */
extern int pong_t970_gpu_start(char *reply, size_t cap);              /* `gpuprobe gpustart` (PongAdrenoCpT970.cpp) */
extern int pong_gpu_store_lookup(const char *name, const uint8_t **data, uint32_t *len);
extern int pong_metal_diag_usb(char *out, size_t cap);   /* `metaldiag` (NativeAdrenoPublish.cpp, T970 patch) */
extern int pong_gpu_diag_usb(char *reply, size_t cap);   /* `gpudiag` (bsd/kern/kern_exit.c, z93) */
extern int pong_wifi_join_usb(char *reply, size_t cap, const char *cmd);   /* `wifijoin` (pong_wifi_tools.c, z92) */
extern int pong_iobusy_usb(char *reply, size_t cap);   /* `iobusy` (IOService.cpp, z119) */
extern int pong_keybag_usb(char *reply, size_t cap, const char *cmd);   /* `keybag [reset [erase]]` (MiniAppleKeyStore.cpp, z133) */
extern int pong_fs_usb(char *reply, size_t cap, const char *cmd);   /* `fsput`, `fsmkdir`, `fsstat`, `fssum` (pong_wifi_tools.c) */
extern int pong_gpu_tools_usb(char *reply, size_t cap, int what);     /* `gpuauto`, `gpusave` (pong_wifi_tools.c) */
extern int pong_t970_gpu_selftest(char *reply, size_t cap);           /* `gpuprobe selftest` (PongAdrenoCpT970.cpp) */
extern int pong_surf_usb(char *reply, size_t cap, const char *cmd);   /* `surfstat`, `surflog`, `surftrace` (MiniIOSurface.cpp) */
extern int pong_stackshot_usb(char *reply, size_t cap, const char *cmd);   /* `stackshot <pid>`, `stackget <offset>` */
extern int pong_publish_bare_accelerator(void);   /* drivers/PongAdreno/PongAdrenoAccelerator.cpp */
extern void pong_wifi_tools_init(void);                                     /* pong_wifi_tools.c: Wi-Fi starts by itself */
/* pong_boot_write.c: a new boot image received over this channel and written to the boot partition */
extern int pong_boot_usb(char *reply, size_t cap, const char *cmd);
extern int pong_boot_rx_active(void);
extern int pong_boot_feed(const uint8_t *data, unsigned len, char *reply, size_t cap);
extern int pong_boot_check_timeout(char *reply, size_t cap);
extern int pong_boot_busy(void);
extern struct vc_info vinfo;

/* Diagnostic pmsg output with synchronous barrier flush */
static void
pmsg_log(const char *fmt, ...)
{
	char buf[128];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > 0) {
		pong_ramoops_diagnostic_write(buf, n);
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

/* TLMM North Tile: GPIO 28 (SDA), GPIO 29 (SCL) */
#define TLMM_NORTH_PHYS         0x0f900000UL
#define TLMM_SIZE               0x100000UL
#define PIN_SDA                 28
#define PIN_SCL                 29
#define GPIO_CFG(tlmm, n)       ((tlmm) + 0x1000UL * (n))
#define GPIO_IO(tlmm, n)        ((tlmm) + 0x1000UL * (n) + 4)
#define CFG_FUNCTION            (0xfu << 2)
#define CFG_OUTPUT_ENABLE       (1u << 9)
#define HALF_BIT_US             5
#define STRETCH_US              1000
#define MUIC_I2C_ADDR           0x25

/* GCC Clock & Power registers for SM8250 (SM-T970) */
#define GCC_PHYS_BASE           0x00100000UL
#define GCC_MAP_SIZE            0x00020000UL
#define GCC_USB30_PRIM_GDSCR    0x0f004
#define GCC_USB30_PRIM_MASTER_CBCR 0x0f010
#define GCC_USB30_PRIM_MOCK_CBCR   0x0f018
#define GCC_USB30_PRIM_SLEEP_CBCR  0x0f024

/* Apps SMMU Base */
#define APPS_SMMU_PHYS          0x15000000UL
#define APPS_SMMU_SIZE          0x100000UL

/* DWC3 and QSCRATCH MMIO Bases */
#define DWC3_CORE_PHYS          0x0a600000UL
#define DWC3_CORE_SIZE          0x10000UL
#define QSCRATCH_PHYS           0x0a6f8800UL
#define QSCRATCH_SIZE           0x400UL

/* IMEM Reboot Target Base */
#define IMEM_PHYS_BASE          0x146bf000UL
#define IMEM_SIZE               0x1000UL
#define IMEM_RECOVERY_OFFSET    0x65c
#define IMEM_MAGIC_RECOVERY     0x77665502U

/* Ramoops Console Ring Buffer */
#define PONG_RAMOOPS_PHYS_BASE      0x9FA00000ULL
#define PONG_RAMOOPS_CONSOLE_OFFSET 0x00040000U
#define PONG_RAMOOPS_CONSOLE_BYTES  0x00040000U
#define PONG_RAMOOPS_MAGIC          0x43474244U
#define PONG_RAMOOPS_HEADER_BYTES   12U

struct pong_ramoops_header {
	volatile uint32_t sig;
	volatile uint32_t start;
	volatile uint32_t size;
};

/* DWC3 Register Offsets */
#define DWC3_GCTL               0xC110
#define DWC3_GSNPSID            0xC120
#define DWC3_GUSB2PHYCFG(n)     (0xC200 + ((n) * 4))
#define DWC3_GEVNTADRLO(n)      (0xC400 + ((n) * 0x10))
#define DWC3_GEVNTADRHI(n)      (0xC404 + ((n) * 0x10))
#define DWC3_GEVNTSIZ(n)        (0xC408 + ((n) * 0x10))
#define DWC3_GEVNTCOUNT(n)      (0xC40C + ((n) * 0x10))
#define DWC3_DCFG               0xC700
#define DWC3_DCTL               0xC704
#define DWC3_DEVTEN             0xC708
#define DWC3_DSTS               0xC70C
#define DWC3_DALEPENA           0xC720
#define DWC3_DEPCMDPAR2(n)      (0xC800 + ((n) * 0x10))
#define DWC3_DEPCMDPAR1(n)      (0xC804 + ((n) * 0x10))
#define DWC3_DEPCMDPAR0(n)      (0xC808 + ((n) * 0x10))
#define DWC3_DEPCMD(n)          (0xC80C + ((n) * 0x10))

#define DWC3_DCTL_RUN_STOP      (1u << 31)
#define DWC3_DCTL_CSFTRST       (1u << 30)
#define DWC3_DSTS_DEVCTRLHLT    (1u << 22)
#define DWC3_DSTS_CONNECTSPD(n) ((n) & 7u)
#define DWC3_GCTL_DSBLCLKGTNG   (1u << 0)
#define DWC3_GUSB2PHYCFG_SUSPHY (1u << 6)
#define DWC3_GUSB2PHYCFG_ENBLSLPM (1u << 8)

#define DWC3_DEPCMD_DEPSTARTCFG         (9u | (1u << 10))
#define DWC3_DEPCMD_SETEPCONFIG         (1u | (1u << 10))
#define DWC3_DEPCMD_SETTRANSFRESOURCE   (2u | (1u << 10))
#define DWC3_DEPCMD_STARTTRANSFER       (6u | (1u << 10))
#define DWC3_DEPCMD_CLEARSTALL          (5u | (1u << 10))
#define DWC3_DEPCMD_SETSTALL            (4u | (1u << 10))
#define DWC3_DEPCMD_CMDACT              (1u << 10)
#define DWC3_DEPCMD_STATUS(x)           (((x) >> 12) & 0x0Fu)

#define DWC3_DEPCFG_EP_TYPE(x)          ((x) << 1)
#define DWC3_DEPCFG_MAX_PACKET_SIZE(x)  ((x) << 3)
#define DWC3_DEPCFG_FIFO_NUMBER(x)      ((x) << 17)
#define DWC3_DEPCFG_EP_NUMBER(x)        (((x) & 0x1Fu) << 25)
#define DWC3_DEPCFG_XFER_COMPLETE_EN    (1u << 8)
#define DWC3_DEPCFG_XFER_NOT_READY_EN   (1u << 10)

#define DWC3_TRB_CTRL_TRBCTL(n)         (((n) & 0x3Fu) << 4)
#define DWC3_TRBCTL_NORMAL              DWC3_TRB_CTRL_TRBCTL(1)
#define DWC3_TRBCTL_CONTROL_SETUP       DWC3_TRB_CTRL_TRBCTL(2)
#define DWC3_TRBCTL_CONTROL_STATUS2     DWC3_TRB_CTRL_TRBCTL(3)
#define DWC3_TRBCTL_CONTROL_STATUS3     DWC3_TRB_CTRL_TRBCTL(4)
#define DWC3_TRBCTL_CONTROL_DATA        DWC3_TRB_CTRL_TRBCTL(5)

#define DWC3_TRB_CTRL_HWO               (1u << 0)
#define DWC3_TRB_CTRL_LST               (1u << 1)
#define DWC3_TRB_CTRL_ISP_IMI           (1u << 10)
#define DWC3_TRB_CTRL_IOC               (1u << 11)

#define DWC3_DEPEVT_XFERCOMPLETE        1u
#define DWC3_DEPEVT_XFERNOTREADY        3u
#define DWC3_DEPEVT_STATUS_CONTROL_DATA   1u
#define DWC3_DEPEVT_STATUS_CONTROL_STATUS 2u

/* DMA Buffer Offsets inside 32 KiB Allocation */
#define USB_DMA_BYTES           32768
#define OFF_EVT_RING            0x0000
#define OFF_EP_TRB              0x1000
#define OFF_EP_DATA             0x1100
#define OFF_RX_TRB              0x2000
#define OFF_RX_DATA             0x2100
#define OFF_TX_TRB              0x3000
#define OFF_TX_DATA             0x3100
#define OFF_INTR_TRB            0x4000
#define OFF_INTR_DATA           0x4100

/*
 * USB network (z124, boot-arg pong_usb_ncm=1; work/usbnet_scope/PLAN.md). The device becomes composite (IAD,
 * PID 0x316e so Windows binds afresh): the CDC-ACM debug channel unchanged (interfaces 0-1, endpoints 1 and 2)
 * plus a CDC-NCM function (interfaces 2-3: notifications on EP3 IN, NTB16 bulk on EP4 IN/OUT). The DMA buffer
 * grows to 64 KiB for one 16 KiB NTB each way. pong_usbnet.c turns NTBs into the en1 interface's frames.
 */
#define USB_DMA_NCM_BYTES       0x10000
#define OFF_NCM_RX_TRB          0x5000
#define OFF_NCM_TX_TRB          0x5100
#define OFF_NCM_INT_TRB         0x5200
#define OFF_NCM_INT_DATA        0x5300
#define OFF_NCM_RX              0x8000
#define OFF_NCM_TX              0xC000
#define NCM_NTB_MAX             0x4000u
#define EP_NCM_INT              7       /* physical endpoint numbers: (USB number << 1) | IN */
#define EP_NCM_OUT              8
#define EP_NCM_IN               9

extern int pong_usbnet_attach(void);
extern void pong_usbnet_link(int up);
extern void pong_usbnet_rx(const volatile uint8_t *ntb, unsigned len);
extern int pong_usbnet_tx_ready(void);
extern unsigned pong_usbnet_tx(volatile uint8_t *dst, unsigned cap, unsigned packet);
extern int pong_usbnet_stat(char *out, size_t cap);
extern const uint8_t pong_usbnet_mac[6];

static uint32_t usb_ncm;                /* pong_usb_ncm bit 0 */
static unsigned usb_dma_bytes = 32768;
static unsigned ncm_alt;                /* data interface 3's alternate setting: 1 = NTBs flow */
static unsigned ncm_in_max = NCM_NTB_MAX;
static unsigned ncm_notify;             /* 1 = speed change next, 2 = connection next */
static bool ncm_rx_active, ncm_tx_active, ncm_int_active;
static unsigned ncm_rsc[10];            /* transfer resource index per endpoint, for End Transfer */
static unsigned ncm_activity;
static struct { unsigned rx, tx, rx_err, xfer_fail, ends, alt_sets, reqs, stalls; } ncm_st;

/*
 * USB mux (pclink, boot-arg pong_usb_mux; work/pclink_scope/PLAN.md). Bit 0 adds a vendor interface FF/FE/02 with one
 * bulk pair (EP5 OUT/IN) after the CDC function(s): the usbmux interface a PC's usbmuxd claims. pong_usbmux.c speaks
 * the protocol and connects each stream to 127.0.0.1:<port> (lockdownd 62078). The device is composite (IAD), PID
 * 0x316f (0x3170 with NCM), and answers Microsoft OS 1.0 descriptors so Windows binds WinUSB to the mux interface by
 * itself. Bit 1 sends VID 05AC PID 12AB instead, the id libimobiledevice's usbmuxd and macOS look for.
 * The DMA buffer grows to 128 KiB; the mux uses only 0x5400-0x55ff and 0x10000-0x17fff.
 */
#define USB_DMA_MUX_BYTES       0x20000
#define OFF_MUX_RX_TRB          0x5400
#define OFF_MUX_TX_TRB          0x5500
#define OFF_MUX_RX              0x10000
#define OFF_MUX_TX              0x14000
#define MUX_XFER_MAX            0x4000u
#define EP_MUX_OUT              10
#define EP_MUX_IN               11
#define MS_VENDOR_CODE          0x20

extern int pong_usbmux_init(void);
extern void pong_usbmux_link(int up);
extern void pong_usbmux_rx(const volatile uint8_t *p, unsigned len);
extern unsigned pong_usbmux_tx(volatile uint8_t *dst, unsigned cap);
extern int pong_usbmux_poll(void);
extern int pong_usbmux_stat(char *out, size_t cap);

static uint32_t usb_mux;                /* pong_usb_mux: bit 0 on, bit 1 Apple VID/PID */
static int mux_init_rc = 1;
static bool mux_on, mux_rx_active, mux_tx_active, mux_zlp;
static unsigned mux_rsc[2];
static struct { unsigned rx, tx, rx_err, xfer_fail, ends, ms_reqs; } mux_st;

/* State Variables */
static vm_offset_t tlmm_base;
static uint32_t cfg_sda, cfg_scl;
static vm_offset_t core_base;
static vm_offset_t qscratch_base;
static vm_offset_t smmu_base;
static vm_offset_t imem_base;
static vm_offset_t ramoops_console_base;
static vm_offset_t dma_wcomb;
static void *dma_virt;
static IOPhysicalAddress dma_phys;

static bool ctl_enabled;
static bool ctl_configured;
static bool ctl_dtr;
static bool ctl_rts;
static volatile bool ctl_tx_active;
static volatile bool ctl_rx_active;
static unsigned ctl_stage;
static unsigned ctl_control_bytes;
static unsigned ctl_status_dep;
static uint8_t ctl_req_type;
static uint8_t ctl_req_cmd;
static uint8_t ctl_line_coding[7] = {0x00, 0xc2, 0x01, 0x00, 0x00, 0x00, 0x08}; /* 115200 8N1 */
static unsigned ctl_event_offset;
static unsigned diag_event_count;
static unsigned diag_event_overflow;
static unsigned diag_command_count;
static unsigned ctl_packet_size = 64;

static char cmd_buf[128];
static unsigned cmd_len;

/* Diagnostic event logging budget counters (low frequency to avoid filling pmsg) */
static unsigned diag_dev_evt_count = 0;
static unsigned diag_conndone_count = 0;
static unsigned diag_ep0_evt_count = 0;
static unsigned diag_setup_count = 0;
static unsigned diag_cdc_set_line_coding = 0;
static unsigned diag_cdc_get_line_coding = 0;
static unsigned diag_cdc_set_ctrl_line = 0;
static unsigned diag_cdc_send_break = 0;
static unsigned diag_cdc_other = 0;
static unsigned diag_rx_line_count = 0;

/* Low-level MMIO helpers */
static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; }

static inline uint32_t core_r(unsigned o) {
	uint32_t v = *(volatile uint32_t *)(core_base + o);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}
static inline void core_w(unsigned o, uint32_t v) {
	*(volatile uint32_t *)(core_base + o) = v;
	__asm__ volatile("dsb oshst" ::: "memory");
}
static inline uint32_t qs_r(unsigned o) {
	uint32_t v = *(volatile uint32_t *)(qscratch_base + o);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}
static inline void qs_w(unsigned o, uint32_t v) {
	*(volatile uint32_t *)(qscratch_base + o) = v;
	__asm__ volatile("dsb oshst" ::: "memory");
}

/* Microsecond spin loop using mach_absolute_time */
static void
spin_us(uint32_t us)
{
	uint64_t interval = 0, deadline = 0;
	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &interval);
	deadline = mach_absolute_time() + interval;
	while (mach_absolute_time() < deadline) {
	}
}

/* Simple unsigned integer parser for command arguments */
static unsigned
parse_uint(const char **p)
{
	while (**p == ' ') (*p)++;
	unsigned val = 0;
	while (**p >= '0' && **p <= '9') {
		val = val * 10 + (**p - '0');
		(*p)++;
	}
	return val;
}

/* Open-drain bit-bang I2C */
static void
line(unsigned pin, uint32_t cfg, bool high)
{
	if (high) {
		wr(GPIO_CFG(tlmm_base, pin), cfg & ~CFG_OUTPUT_ENABLE);
	} else {
		wr(GPIO_IO(tlmm_base, pin), 0);
		wr(GPIO_CFG(tlmm_base, pin), cfg | CFG_OUTPUT_ENABLE);
	}
	spin_us(HALF_BIT_US);
}

static bool
scl_release(void)
{
	line(PIN_SCL, cfg_scl, true);
	for (unsigned waited = 0; !(rd(GPIO_IO(tlmm_base, PIN_SCL)) & 1); waited++) {
		if (waited >= STRETCH_US) {
			return false;
		}
		spin_us(1);
	}
	return true;
}

static void sda(bool high) { line(PIN_SDA, cfg_sda, high); }
static void scl_low(void) { line(PIN_SCL, cfg_scl, false); }

static void
bus_start(void)
{
	sda(true);
	scl_release();
	sda(false);
	scl_low();
}

static void
bus_stop(void)
{
	sda(false);
	scl_release();
	sda(true);
}

static bool
bus_recover(void)
{
	unsigned pulses = 0;
	if ((rd(GPIO_IO(tlmm_base, PIN_SDA)) & 1) && (rd(GPIO_IO(tlmm_base, PIN_SCL)) & 1)) {
		return true;
	}
	if (!(rd(GPIO_IO(tlmm_base, PIN_SCL)) & 1)) {
		return false;
	}
	while (!(rd(GPIO_IO(tlmm_base, PIN_SDA)) & 1) && pulses < 9) {
		scl_low();
		scl_release();
		pulses++;
	}
	bus_stop();
	return (rd(GPIO_IO(tlmm_base, PIN_SDA)) & 1) && (rd(GPIO_IO(tlmm_base, PIN_SCL)) & 1);
}

static bool
bus_put(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		sda((byte >> bit) & 1);
		if (!scl_release()) return false;
		scl_low();
	}
	sda(true);
	if (!scl_release()) return false;
	bool ack = !(rd(GPIO_IO(tlmm_base, PIN_SDA)) & 1);
	scl_low();
	return ack;
}

static bool
muic_write_reg(uint8_t slave_addr, uint8_t reg, const uint8_t *val, unsigned len)
{
	if (!bus_recover()) return false;
	bus_start();
	if (!bus_put(slave_addr << 1)) { bus_stop(); return false; }
	if (!bus_put(reg)) { bus_stop(); return false; }
	for (unsigned i = 0; i < len; i++) {
		if (!bus_put(val[i])) { bus_stop(); return false; }
	}
	bus_stop();
	return true;
}

static bool
bus_get(uint8_t *out, bool ack)
{
	uint8_t v = 0;
	sda(true);
	for (int bit = 7; bit >= 0; bit--) {
		if (!scl_release()) return false;
		if (rd(GPIO_IO(tlmm_base, PIN_SDA)) & 1) v |= (uint8_t)(1u << bit);
		scl_low();
	}
	sda(!ack);
	if (!scl_release()) return false;
	scl_low();
	sda(true);
	*out = v;
	return true;
}

/* For pong_usbhost.c (z109), which runs while the battery worker is paused: one register read / a burst write. */
bool pong_usbc_i2c_write(uint8_t addr, uint8_t reg, const uint8_t *val, unsigned len);
bool pong_usbc_i2c_read(uint8_t addr, uint8_t reg, uint8_t *val);
bool
pong_usbc_i2c_write(uint8_t addr, uint8_t reg, const uint8_t *val, unsigned len)
{
	return tlmm_base && muic_write_reg(addr, reg, val, len);
}

bool
pong_usbc_i2c_read(uint8_t addr, uint8_t reg, uint8_t *val)
{
	bool ok;
	if (!tlmm_base || !bus_recover()) return false;
	bus_start();
	ok = bus_put((uint8_t)(addr << 1)) && bus_put(reg);
	if (ok) {
		bus_start();                     /* repeated start */
		ok = bus_put((uint8_t)((addr << 1) | 1)) && bus_get(val, false);
	}
	bus_stop();
	return ok;
}

static bool
pong_muic_route(void)
{
	uint8_t cmd1[2] = {0x06, 0x09};
	uint8_t cmd2[1] = {0x00};
	bool ok1 = muic_write_reg(MUIC_I2C_ADDR, 0x21, cmd1, 2);
	bool ok2 = muic_write_reg(MUIC_I2C_ADDR, 0x41, cmd2, 1);
	return ok1 && ok2;
}

/* GCC Clocks and Power Domain Pre-Check (SM8250 / SM-T970) */
static bool
pong_usb_check_clocks_and_power(void)
{
	vm_offset_t gcc_base = ml_io_map(GCC_PHYS_BASE, GCC_MAP_SIZE);
	if (!gcc_base) {
		pmsg_log("[PONG_USB] gcc: ml_io_map failed (skip check)\n");
		return true;
	}
	uint32_t gdscr = *(volatile uint32_t *)(gcc_base + GCC_USB30_PRIM_GDSCR);
	uint32_t master_cbcr = *(volatile uint32_t *)(gcc_base + GCC_USB30_PRIM_MASTER_CBCR);
	uint32_t mock_cbcr = *(volatile uint32_t *)(gcc_base + GCC_USB30_PRIM_MOCK_CBCR);
	uint32_t sleep_cbcr = *(volatile uint32_t *)(gcc_base + GCC_USB30_PRIM_SLEEP_CBCR);

	pmsg_log("[PONG_USB] gcc: gdscr=0x%08x master=0x%08x mock=0x%08x sleep=0x%08x\n",
	    gdscr, master_cbcr, mock_cbcr, sleep_cbcr);

	/* Check GDSC power status (bit 31: PWR_ON) */
	if (!(gdscr & (1u << 31))) {
		pmsg_log("[PONG_USB] fail: USB30_PRIM_GDSC is not powered on (0x%08x)\n", gdscr);
		return false;
	}

	/* Check Master clock status (bit 31: CLK_OFF, bit 0: ENABLE) */
	if ((master_cbcr & (1u << 31)) || !(master_cbcr & 1u)) {
		pmsg_log("[PONG_USB] fail: USB30 master clk is not active (0x%08x)\n", master_cbcr);
		return false;
	}

	return true;
}

/* SMMUv2 SID 0 Check (Read-Only)
 * On Qualcomm SM8250, Apps SMMU global register space (0x15000000)
 * is owned by TrustZone / Hypervisor. Non-secure EL1 must NOT write
 * to global SMR/S2CR registers (triggers SError / XPU reset).
 * UEFI already configured SID 0 bypass during bootloader handoff.
 */
static bool
pong_smmu_check_sid0_bypass(vm_offset_t smmu)
{
	uint32_t idr0 = *(volatile uint32_t *)(smmu + 0x20);
	unsigned count = idr0 & 0xff;
	if (count > 128) count = 128;
	int sid0_slot = -1;

	for (unsigned i = 0; i < count; i++) {
		uint32_t smr = *(volatile uint32_t *)(smmu + 0x800 + 4 * i);
		if (!(smr & 0x80000000U)) continue;
		if ((smr & 0x7fff) == 0) {
			sid0_slot = (int)i;
			uint32_t s2cr = *(volatile uint32_t *)(smmu + 0xc00 + 4 * i);
			pmsg_log("[PONG_USB] smmu: SID 0 found slot=%d smr=0x%08x s2cr=0x%08x (ro)\n",
			    sid0_slot, smr, s2cr);
			return true;
		}
	}

	pmsg_log("[PONG_USB] smmu: SID 0 not found in %u slots (continuing)\n", count);
	return false;
}

/* DWC3 Endpoint Commands and Transfers */
static bool
ep_cmd(unsigned ep, unsigned command, uint32_t p0, uint32_t p1, uint32_t p2)
{
	core_w(DWC3_DEPCMDPAR0(ep), p0);
	core_w(DWC3_DEPCMDPAR1(ep), p1);
	core_w(DWC3_DEPCMDPAR2(ep), p2);
	core_w(DWC3_DEPCMD(ep), command | DWC3_DEPCMD_CMDACT);
	for (unsigned i = 0; i < 1000; i++) {
		uint32_t v = core_r(DWC3_DEPCMD(ep));
		if (!(v & DWC3_DEPCMD_CMDACT)) {
			return (DWC3_DEPCMD_STATUS(v) == 0);
		}
		spin_us(1);
	}
	return false;
}

static bool
ep_transfer(unsigned ep, unsigned trb_off, unsigned buf_off, unsigned size, unsigned type)
{
	volatile uint32_t *p = (volatile uint32_t *)(dma_wcomb + trb_off);
	uint64_t addr = dma_phys + buf_off;
	p[0] = (uint32_t)addr;
	p[1] = (uint32_t)(addr >> 32);
	p[2] = size;
	__asm__ volatile("dsb sy" ::: "memory");
	p[3] = type | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_HWO;
	__asm__ volatile("dsb sy" ::: "memory");
	uint64_t trb_addr = dma_phys + trb_off;
	return ep_cmd(ep, DWC3_DEPCMD_STARTTRANSFER, (uint32_t)(trb_addr >> 32), (uint32_t)trb_addr, 0);
}

static bool
ep_config(unsigned ep, unsigned type, unsigned max_pkt)
{
	unsigned p0 = DWC3_DEPCFG_EP_TYPE(type) | DWC3_DEPCFG_MAX_PACKET_SIZE(max_pkt);
	if (ep & 1) p0 |= DWC3_DEPCFG_FIFO_NUMBER(ep >> 1);
	unsigned p1 = DWC3_DEPCFG_EP_NUMBER(ep) | DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN;
	bool ok = ep_cmd(ep, DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0);
	ep_cmd(ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
	return ok;
}

static void
arm_setup(void)
{
	ctl_stage = 0;
	ep_transfer(0, OFF_EP_TRB, OFF_EP_DATA, 8, DWC3_TRBCTL_CONTROL_SETUP);
}

static void
stall_control(void)
{
	ep_cmd(0, DWC3_DEPCMD_SETSTALL, 0, 0, 0);
	arm_setup();
}

static void
status_stage(unsigned ep)
{
	ctl_stage = 3;
	ep_transfer(ep, OFF_EP_TRB, OFF_EP_DATA, 0,
	    ctl_control_bytes ? DWC3_TRBCTL_CONTROL_STATUS3 : DWC3_TRBCTL_CONTROL_STATUS2);
}

static void
control_data(unsigned ep, unsigned length)
{
	ctl_stage = 1;
	ep_transfer(ep, OFF_EP_TRB, OFF_EP_DATA + 0x100, ep ? length : 64, DWC3_TRBCTL_CONTROL_DATA);
}

/* Send CDC ACM SERIAL_STATE notification (Interrupt IN EP5) */
static void
send_serial_state(void)
{
	if (!ctl_configured) return;
	uint8_t *p = (uint8_t *)(dma_wcomb + OFF_INTR_DATA);
	p[0] = 0xa1; /* bmRequestType: Device-to-Host, Class, Interface */
	p[1] = 0x20; /* bNotification: SERIAL_STATE */
	p[2] = 0; p[3] = 0; /* wValue = 0 */
	p[4] = 0; p[5] = 0; /* wIndex = 0 (Interface 0) */
	p[6] = 2; p[7] = 0; /* wLength = 2 */
	p[8] = 0x03;        /* bRxCarrier=1 (DCD), bTxCarrier=1 (DSR) */
	p[9] = 0x00;
	ep_transfer(5, OFF_INTR_TRB, OFF_INTR_DATA, 10, DWC3_TRBCTL_NORMAL);
}

/* ---- CDC-NCM function (z124) ---- */
static bool
ncm_xfer(unsigned ep, unsigned trb_off, unsigned buf_off, unsigned size)
{
	bool ok = ep_transfer(ep, trb_off, buf_off, size, DWC3_TRBCTL_NORMAL);
	if (ok) ncm_rsc[ep] = (core_r(DWC3_DEPCMD(ep)) >> 16) & 0x7fu;
	else ncm_st.xfer_fail++;
	return ok;
}

/* End Transfer (ForceRM) on an endpoint with a TRB still owned by the controller; no completion event asked. */
static void
ncm_end(unsigned ep)
{
	ep_cmd(ep, 8u | (1u << 11) | (ncm_rsc[ep] << 16), 0, 0, 0);
	ncm_st.ends++;
	spin_us(100);
}

static void
ncm_arm_rx(void)
{
	if (ncm_alt == 1 && !ncm_rx_active) {
		ncm_rx_active = ncm_xfer(EP_NCM_OUT, OFF_NCM_RX_TRB, OFF_NCM_RX, NCM_NTB_MAX);
	}
}

/* Notifications after the data interface goes live: CONNECTION_SPEED_CHANGE, then NETWORK_CONNECTION (connected). */
static void
ncm_send_notify(void)
{
	uint8_t m[16];
	unsigned n;
	uint32_t rate = (ctl_packet_size == 512) ? 480000000u : 12000000u;

	if (ncm_int_active || !ncm_notify || !ctl_configured) return;
	memset(m, 0, sizeof(m));
	m[0] = 0xa1;
	m[4] = 2;                                       /* wIndex: the communication interface */
	if (ncm_notify == 1) {
		m[1] = 0x2a;                                /* CONNECTION_SPEED_CHANGE, wLength 8 */
		m[6] = 8;
		for (unsigned i = 0; i < 4; i++) m[8 + i] = m[12 + i] = (uint8_t)(rate >> (8 * i));
		n = 16;
		ncm_notify = 2;
	} else {
		m[1] = 0x00;                                /* NETWORK_CONNECTION, wValue 1 = connected */
		m[2] = 1;
		n = 8;
		ncm_notify = 0;
	}
	memcpy((void *)(dma_wcomb + OFF_NCM_INT_DATA), m, n);
	ncm_int_active = ncm_xfer(EP_NCM_INT, OFF_NCM_INT_TRB, OFF_NCM_INT_DATA, n);
}

/* Leave alternate setting 1 (host's SET_INTERFACE 0, USB reset, disconnect): transfers ended, link down. */
static void
ncm_stop(void)
{
	if (!usb_ncm) return;
	if (ncm_rx_active) ncm_end(EP_NCM_OUT);
	if (ncm_tx_active) ncm_end(EP_NCM_IN);
	if (ncm_int_active) ncm_end(EP_NCM_INT);
	ncm_rx_active = ncm_tx_active = ncm_int_active = false;
	ncm_notify = 0;
	if (ncm_alt) {
		ncm_alt = 0;
		core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) & ~((1u << EP_NCM_OUT) | (1u << EP_NCM_IN)));
	}
	pong_usbnet_link(0);
}

static void
ncm_set_alt(unsigned alt)
{
	ncm_st.alt_sets++;
	if (alt == 0) {
		ncm_stop();
		return;
	}
	if (ncm_alt == 1) return;
	if (!ep_config(EP_NCM_OUT, 2, ctl_packet_size) || !ep_config(EP_NCM_IN, 2, ctl_packet_size)) {
		pmsg_log("[PONG_USB] ncm: bulk endpoint config failed\n");
		return;
	}
	core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) | (1u << EP_NCM_OUT) | (1u << EP_NCM_IN));
	ncm_alt = 1;
	ncm_arm_rx();
	ncm_notify = 1;
	ncm_send_notify();
	pong_usbnet_link(1);
	pmsg_log("[PONG_USB] ncm: data interface on (bulk %u, rx %d)\n", ctl_packet_size, ncm_rx_active);
}

/* The bulk IN side: the next NTB once the previous one went out. From the thread's loop and after events. */
static void
ncm_pump_tx(void)
{
	if (ncm_alt != 1 || ncm_tx_active || !pong_usbnet_tx_ready()) return;
	unsigned n = pong_usbnet_tx((volatile uint8_t *)(dma_wcomb + OFF_NCM_TX), ncm_in_max, ctl_packet_size);
	if (n) {
		ncm_tx_active = ncm_xfer(EP_NCM_IN, OFF_NCM_TX_TRB, OFF_NCM_TX, n);
		ncm_activity++;
	}
}

static void
ncm_ep_event(unsigned ep, unsigned kind, unsigned status)
{
	if (kind != DWC3_DEPEVT_XFERCOMPLETE) return;
	ncm_activity++;
	if (ep == EP_NCM_INT) {
		ncm_int_active = false;
		ncm_send_notify();
	} else if (ep == EP_NCM_IN) {
		ncm_tx_active = false;
		ncm_st.tx++;
		ncm_pump_tx();
	} else if (ep == EP_NCM_OUT && ncm_rx_active) {
		__asm__ volatile("dsb sy" ::: "memory");
		uint32_t residual = *(volatile uint32_t *)(dma_wcomb + OFF_NCM_RX_TRB + 8) & 0xffffff;
		ncm_rx_active = false;
		if (!(status & 1) && residual <= NCM_NTB_MAX) {
			ncm_st.rx++;
			pong_usbnet_rx((const volatile uint8_t *)(dma_wcomb + OFF_NCM_RX), NCM_NTB_MAX - residual);
		} else {
			ncm_st.rx_err++;
		}
		ncm_arm_rx();
	}
}

/* ---- USB mux function (pclink) ---- */
static bool
mux_xfer(unsigned ep, unsigned trb_off, unsigned buf_off, unsigned size)
{
	bool ok = ep_transfer(ep, trb_off, buf_off, size, DWC3_TRBCTL_NORMAL);
	if (ok) mux_rsc[ep & 1] = (core_r(DWC3_DEPCMD(ep)) >> 16) & 0x7fu;
	else mux_st.xfer_fail++;
	return ok;
}

static void
mux_arm_rx(void)
{
	if (mux_on && !mux_rx_active) {
		mux_rx_active = mux_xfer(EP_MUX_OUT, OFF_MUX_RX_TRB, OFF_MUX_RX, MUX_XFER_MAX);
	}
}

/* Unconfigured, reset or unplugged: transfers ended (ForceRM), endpoints off, every stream closed. */
static void
mux_stop(void)
{
	if (mux_init_rc != 0) return;
	if (mux_rx_active) { ep_cmd(EP_MUX_OUT, 8u | (1u << 11) | (mux_rsc[0] << 16), 0, 0, 0); mux_st.ends++; }
	if (mux_tx_active) { ep_cmd(EP_MUX_IN, 8u | (1u << 11) | (mux_rsc[1] << 16), 0, 0, 0); mux_st.ends++; }
	if (mux_rx_active || mux_tx_active) spin_us(100);
	mux_rx_active = mux_tx_active = mux_zlp = false;
	if (mux_on) {
		mux_on = false;
		core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) & ~((1u << EP_MUX_OUT) | (1u << EP_MUX_IN)));
	}
	pong_usbmux_link(0);
}

/* SET_CONFIGURATION 1: the bulk pair is live from here (the interface has no alternate setting). */
static bool
mux_start(void)
{
	if (mux_init_rc != 0) return true;
	if (!ep_config(EP_MUX_OUT, 2, ctl_packet_size) || !ep_config(EP_MUX_IN, 2, ctl_packet_size)) {
		pmsg_log("[PONG_USB] mux: bulk endpoint config failed\n");
		return false;
	}
	core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) | (1u << EP_MUX_OUT) | (1u << EP_MUX_IN));
	mux_on = true;
	pong_usbmux_link(1);
	mux_arm_rx();
	pmsg_log("[PONG_USB] mux: interface on (bulk %u, rx %d)\n", ctl_packet_size, mux_rx_active);
	return true;
}

/* Next frame to the host; a frame filling its last packet is followed by a zero-length packet (usbmuxd reads 16 KiB). */
static void
mux_pump_tx(void)
{
	if (!mux_on || mux_tx_active) return;
	if (mux_zlp) {
		mux_zlp = false;
		mux_tx_active = mux_xfer(EP_MUX_IN, OFF_MUX_TX_TRB, OFF_MUX_TX, 0);
		return;
	}
	unsigned n = pong_usbmux_tx((volatile uint8_t *)(dma_wcomb + OFF_MUX_TX), MUX_XFER_MAX);
	if (n) {
		mux_zlp = (n % ctl_packet_size) == 0;
		mux_tx_active = mux_xfer(EP_MUX_IN, OFF_MUX_TX_TRB, OFF_MUX_TX, n);
		ncm_activity++;
	}
}

static void
mux_ep_event(unsigned ep, unsigned kind, unsigned status)
{
	if (kind != DWC3_DEPEVT_XFERCOMPLETE) return;
	ncm_activity++;
	if (ep == EP_MUX_IN) {
		mux_tx_active = false;
		mux_st.tx++;
		mux_pump_tx();
	} else if (ep == EP_MUX_OUT && mux_rx_active) {
		__asm__ volatile("dsb sy" ::: "memory");
		uint32_t residual = *(volatile uint32_t *)(dma_wcomb + OFF_MUX_RX_TRB + 8) & 0xffffff;
		mux_rx_active = false;
		if (!(status & 1) && residual <= MUX_XFER_MAX) {
			mux_st.rx++;
			pong_usbmux_rx((const volatile uint8_t *)(dma_wcomb + OFF_MUX_RX), MUX_XFER_MAX - residual);
		} else {
			mux_st.rx_err++;
		}
		mux_arm_rx();
		mux_pump_tx();
	}
}

/* The mux interface's number: after ACM (0-1) and, with NCM, after it (2-3). */
static unsigned
mux_interface(void)
{
	return usb_ncm ? 4 : 2;
}

/*
 * Microsoft OS 1.0 descriptors (vendor request MS_VENDOR_CODE): wIndex 4 = extended compat ID (the mux function is
 * WINUSB), wIndex 5 = extended properties (its DeviceInterfaceGUIDs, the GUID work/pclink_scope/usbmuxd_win.py opens).
 * Returns the length written to out, 0 to stall.
 */
static unsigned
mux_ms_descriptor(uint16_t idx, uint8_t *out)
{
	static const char name[] = "DeviceInterfaceGUIDs";
	static const char guid[] = "{6F8A2C41-5B0E-4D37-9C21-7E5F3A0B9D54}";
	unsigned n;

	mux_st.ms_reqs++;
	if (idx == 4) {
		memset(out, 0, 40);
		out[0] = 40;                    /* dwLength */
		out[5] = 1;                     /* bcdVersion 1.00 */
		out[6] = 4;                     /* wIndex */
		out[8] = 1;                     /* bCount */
		out[16] = (uint8_t)mux_interface();
		out[17] = 1;
		memcpy(out + 18, "WINUSB", 6);
		return 40;
	}
	if (idx != 5) return 0;
	const unsigned name_len = 2 * sizeof(name);           /* UTF-16 with its NUL */
	const unsigned data_len = 2 * (sizeof(guid) + 1);     /* REG_MULTI_SZ: the string, NUL, final NUL */
	const unsigned prop = 4 + 4 + 2 + name_len + 4 + data_len;
	n = 10 + prop;
	memset(out, 0, n);
	out[0] = (uint8_t)n; out[1] = (uint8_t)(n >> 8);
	out[5] = 1;                         /* bcdVersion 1.00 */
	out[6] = 5;                         /* wIndex */
	out[8] = 1;                         /* wCount */
	uint8_t *p = out + 10;
	p[0] = (uint8_t)prop;
	p[4] = 7;                           /* REG_MULTI_SZ */
	p[8] = (uint8_t)name_len;
	p += 10;
	for (unsigned i = 0; i < sizeof(name); i++) p[2 * i] = (uint8_t)name[i];
	p += name_len;
	p[0] = (uint8_t)data_len;
	p += 4;
	for (unsigned i = 0; i < sizeof(guid); i++) p[2 * i] = (uint8_t)guid[i];
	return n;
}

/*
 * Class requests to the NCM communication interface (2). Returns -1 to stall, 0 for no data stage, 1 with
 * *resp_len bytes in out for an IN data stage, 2 to take an OUT data stage (at most 64 bytes).
 */
static int
ncm_class_request(uint8_t type, uint8_t req, uint16_t val, uint16_t len, uint8_t *out, unsigned *resp_len)
{
	ncm_st.reqs++;
	if (type & 0x80) {
		memset(out, 0, 32);
		switch (req) {
		case 0x80: {    /* GET_NTB_PARAMETERS: NTB16 only, 16 KiB each way, 4-byte alignment */
			static const uint8_t p[28] = {
				28, 0, 1, 0, 0x00, 0x40, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0,
				0x00, 0x40, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0
			};
			memcpy(out, p, sizeof(p));
			*resp_len = sizeof(p);
			return 1;
		}
		case 0x83:      /* GET_NTB_FORMAT: 16-bit */
		case 0x89:      /* GET_CRC_MODE: none */
			*resp_len = 2;
			return 1;
		case 0x85:      /* GET_NTB_INPUT_SIZE */
			out[0] = (uint8_t)ncm_in_max; out[1] = (uint8_t)(ncm_in_max >> 8);
			out[2] = (uint8_t)(ncm_in_max >> 16); out[3] = (uint8_t)(ncm_in_max >> 24);
			*resp_len = (len >= 8) ? 8 : 4;
			return 1;
		case 0x87:      /* GET_MAX_DATAGRAM_SIZE */
			out[0] = 0xea; out[1] = 0x05;
			*resp_len = 2;
			return 1;
		default:
			ncm_st.stalls++;
			return -1;
		}
	}
	if (req == 0x84 || req == 0x8a) {   /* SET_NTB_FORMAT / SET_CRC_MODE: only 16-bit, no CRC */
		if (val != 0) { ncm_st.stalls++; return -1; }
		return 0;
	}
	if (!len) return 0;                 /* SET_ETHERNET_PACKET_FILTER (0x43) and the like: accepted */
	if (len > 64) { ncm_st.stalls++; return -1; }
	return 2;                           /* SET_NTB_INPUT_SIZE (0x86) is read when the data arrives */
}

/* Bulk wMaxPacketSize of every bulk endpoint in a configuration descriptor (64 at full speed, 512 at high). */
static void
cfg_bulk_packet(uint8_t *cfg, unsigned total, unsigned packet)
{
	for (unsigned i = 0; i + 6 < total && cfg[i]; i += cfg[i]) {
		if (cfg[i + 1] == 5 && (cfg[i + 3] & 3) == 2) {
			cfg[i + 4] = (uint8_t)packet;
			cfg[i + 5] = (uint8_t)(packet >> 8);
		}
	}
}

static void
reset_endpoints(void)
{
	ctl_configured = false;
	ctl_dtr = false;
	ctl_rts = false;
	ctl_tx_active = false;
	ctl_rx_active = false;
	cmd_len = 0;
	core_w(DWC3_DALEPENA, 0);
	ep_cmd(0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0);
	ep_config(0, 0, 64);
	ep_config(1, 0, 64);
	core_w(DWC3_DALEPENA, 3);
	arm_setup();
}

/* Descriptors: Standard CDC-ACM */
static const uint8_t dev_desc[18] = {
	18, 1, 0x00, 0x02,  /* bcdUSB 2.0 */
	2, 0, 0,            /* Class 2 (CDC), SubClass 0, Protocol 0 */
	64,                 /* bMaxPacketSize0 = 64 */
	0x09, 0x12,         /* idVendor = 0x1209 (pid.codes open source) */
	0x6d, 0x31,         /* idProduct = 0x316d */
	0x00, 0x01,         /* bcdDevice = 1.00 */
	1, 2, 3,            /* iManufacturer, iProduct, iSerialNumber */
	1                   /* bNumConfigurations = 1 */
};

static uint8_t cfg_desc[67] = {
	9, 2, 67, 0, 2, 1, 0, 0xc0, 50, /* 67 bytes, 2 ifaces, self-powered, 100mA */
	/* Interface 0: CDC Communication */
	9, 4, 0, 0, 1, 2, 2, 1, 0,
	5, 0x24, 0x00, 0x10, 0x01,       /* Header: CDC 1.10 */
	5, 0x24, 0x01, 0x00, 0x01,       /* Call Management: Data iface 1 */
	4, 0x24, 0x02, 0x02,             /* ACM: Support Set/Get Line Coding */
	5, 0x24, 0x06, 0x00, 0x01,       /* Union: Master if 0, Slave if 1 */
	7, 5, 0x82, 3, 16, 0, 16,        /* EP2 IN (Interrupt), 16B, 16ms */
	/* Interface 1: CDC Data */
	9, 4, 1, 0, 2, 10, 0, 0, 0,      /* if 1, 2 endpoints, Class 10 */
	7, 5, 0x81, 2, 64, 0, 0,         /* EP1 IN (Bulk) */
	7, 5, 0x01, 2, 64, 0, 0          /* EP1 OUT (Bulk) */
};

/* pong_usb_ncm=1: the same CDC-ACM function behind an IAD, then CDC-NCM (Windows 11's inbox UsbNcm binds it). */
static uint8_t cfg_ncm[160] = {
	9, 2, 160, 0, 4, 1, 0, 0xc0, 50,
	8, 0x0b, 0, 2, 2, 2, 1, 0,                      /* IAD: interfaces 0-1, CDC-ACM */
	9, 4, 0, 0, 1, 2, 2, 1, 0,
	5, 0x24, 0x00, 0x10, 0x01,
	5, 0x24, 0x01, 0x00, 0x01,
	4, 0x24, 0x02, 0x02,
	5, 0x24, 0x06, 0x00, 0x01,
	7, 5, 0x82, 3, 16, 0, 16,
	9, 4, 1, 0, 2, 10, 0, 0, 0,
	7, 5, 0x81, 2, 64, 0, 0,
	7, 5, 0x01, 2, 64, 0, 0,
	8, 0x0b, 2, 2, 2, 0x0d, 0, 4,                   /* IAD: interfaces 2-3, CDC-NCM */
	9, 4, 2, 0, 1, 2, 0x0d, 0, 4,                   /* communication: 1 interrupt endpoint */
	5, 0x24, 0x00, 0x10, 0x01,                      /* Header: CDC 1.10 */
	5, 0x24, 0x06, 0x02, 0x03,                      /* Union: 2 -> 3 */
	13, 0x24, 0x0f, 5, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0, /* Ethernet: iMACAddress string 5, 1514-byte segments */
	6, 0x24, 0x1a, 0x00, 0x01, 0x01,                /* NCM 1.0, SetEthernetPacketFilter */
	7, 5, 0x83, 3, 16, 0, 9,                        /* EP3 IN interrupt, 16 B */
	9, 4, 3, 0, 0, 10, 0, 1, 0,                     /* data, alternate 0: no endpoints */
	9, 4, 3, 1, 2, 10, 0, 1, 0,                     /* data, alternate 1: NTB */
	7, 5, 0x84, 2, 64, 0, 0,                        /* EP4 IN bulk */
	7, 5, 0x04, 2, 64, 0, 0                         /* EP4 OUT bulk */
};
_Static_assert(sizeof(cfg_ncm) == 160, "cfg_ncm wTotalLength");

/* The device descriptor as sent: with pong_usb_ncm=1 a composite (class EF/02/01) with PID 0x316e. */
static void
device_descriptor(uint8_t *out)
{
	memcpy(out, dev_desc, sizeof(dev_desc));
	if (usb_ncm || usb_mux) {
		out[4] = 0xef; out[5] = 0x02; out[6] = 0x01;
		out[10] = usb_mux ? (usb_ncm ? 0x70 : 0x6f) : 0x6e;
	}
	if (usb_mux & 2) {
		out[8] = 0xac; out[9] = 0x05;   /* the VID/PID usbmuxd and macOS look for */
		out[10] = 0xab; out[11] = 0x12;
	}
}

/*
 * The configuration as sent. Without the mux it is cfg_desc or cfg_ncm unchanged; with it, the ACM function behind its
 * IAD (cfg_ncm's first 75 bytes) or all of cfg_ncm, then the mux interface (FF/FE/02, OUT then IN, as usbmuxd expects).
 */
static unsigned
config_descriptor(uint8_t *out)
{
	if (!usb_mux) {
		if (usb_ncm) {
			memcpy(out, cfg_ncm, sizeof(cfg_ncm));
			return sizeof(cfg_ncm);
		}
		memcpy(out, cfg_desc, sizeof(cfg_desc));
		return sizeof(cfg_desc);
	}
	unsigned n = usb_ncm ? sizeof(cfg_ncm) : 75;
	uint8_t lo = (uint8_t)ctl_packet_size, hi = (uint8_t)(ctl_packet_size >> 8);
	const uint8_t mux[23] = {
		9, 4, (uint8_t)mux_interface(), 0, 2, 0xff, 0xfe, 0x02, 6,
		7, 5, 0x05, 2, lo, hi, 0,
		7, 5, 0x85, 2, lo, hi, 0
	};
	memcpy(out, cfg_ncm, n);
	memcpy(out + n, mux, sizeof(mux));
	n += sizeof(mux);
	out[2] = (uint8_t)n; out[3] = (uint8_t)(n >> 8);
	out[4] = (uint8_t)(mux_interface() + 1);
	return n;
}

static unsigned
string_descriptor(unsigned index, uint8_t *out)
{
	if (index == 0) {
		out[0] = 4; out[1] = 3; out[2] = 0x09; out[3] = 0x04;
		return 4;
	}
	if (index == 0xee && usb_mux) {     /* Microsoft OS string: "MSFT100", vendor code */
		static const char sig[] = "MSFT100";
		out[0] = 18; out[1] = 3;
		for (unsigned i = 0; i < 7; i++) { out[2 + 2 * i] = (uint8_t)sig[i]; out[3 + 2 * i] = 0; }
		out[16] = MS_VENDOR_CODE; out[17] = 0;
		return 18;
	}
	char mac[13];
	if (index == 5) {   /* iMACAddress: the PC adapter's address, the tablet's en1 address + 1 */
		static const char hex[] = "0123456789ABCDEF";
		for (unsigned i = 0; i < 6; i++) {
			uint8_t b = (uint8_t)(pong_usbnet_mac[i] + (i == 5 ? 1 : 0));
			mac[2 * i] = hex[b >> 4];
			mac[2 * i + 1] = hex[b & 15];
		}
		mac[12] = 0;
	}
	const char *str = (index == 1) ? "UniXNU" :
	                  (index == 2) ? "SM-T970 iOS Control Port" :
	                  (index == 3) ? "SM8250-GTS7XLWIFI" :
	                  (index == 4) ? "SM-T970 USB Ethernet" :
	                  (index == 5) ? mac :
	                  (index == 6) ? "SM-T970 USB Mux" : "";
	unsigned len = (unsigned)strlen(str);
	if (len > 32) len = 32;
	out[0] = (uint8_t)(2 + 2 * len);
	out[1] = 3;
	for (unsigned i = 0; i < len; i++) {
		out[2 + 2 * i] = (uint8_t)str[i];
		out[3 + 2 * i] = 0;
	}
	return out[0];
}

/* Event processing forward declaration */
static void process_events(void);

/* Bulk IN Transmission Helper (synchronous wait for transfer complete) */
/* Device mappings must be read through volatile byte accesses. */
static void
copy_from_device(uint8_t *dst, const volatile uint8_t *src, unsigned len)
{
	for (unsigned i = 0; i < len; i++) dst[i] = src[i];
}

/*
 * Bulk IN data goes through OFF_TX_BIG (0x6000..0x7fff, free in the plain, NCM and mux layouts): 8 KiB per TRB.
 * Before z152 it was 4096 bytes at OFF_TX_DATA, whose room ends at 0x4000 (3840 bytes), so every full chunk also
 * overwrote the interrupt endpoint's TRB; and each chunk waited in 1 ms steps (~4 MB/s at best).
 */
#define OFF_TX_BIG              0x6000
#define TX_BIG_BYTES            0x2000u

/* wait up to 500 ms for the previous bulk IN transfer, polling every 50 us */
static void
tx_wait(void)
{
	for (unsigned w = 0; w < 10000 && ctl_tx_active; w++) {
		process_events();
		if (ctl_tx_active) {
			delay_for_interval(50, NSEC_PER_USEC);
		}
	}
}

static void
send_response(const void *data, unsigned len)
{
	if (!ctl_configured || len == 0) return;
	const uint8_t *src = (const uint8_t *)data;
	unsigned remaining = len;

	while (remaining > 0) {
		unsigned chunk = (remaining > TX_BIG_BYTES) ? TX_BIG_BYTES : remaining;
		tx_wait();
		if (ctl_tx_active) {
			pmsg_log("[PONG_USB] tx busy drop\n");
			return;
		}
		memcpy((void *)(dma_wcomb + OFF_TX_BIG), src, chunk);
		ctl_tx_active = true;
		ep_transfer(3, OFF_TX_TRB, OFF_TX_BIG, chunk, DWC3_TRBCTL_NORMAL);
		src += chunk;
		remaining -= chunk;
	}
	tx_wait();
	/* ZLP termination if total transfer length is an exact multiple of packet size */
	if (len > 0 && ctl_packet_size > 0 && (len % ctl_packet_size) == 0 && !ctl_tx_active) {
		ctl_tx_active = true;
		ep_transfer(3, OFF_TX_TRB, OFF_TX_BIG, 0, DWC3_TRBCTL_NORMAL);
		tx_wait();
	}
}

static void
send_str(const char *s)
{
	send_response(s, (unsigned)strlen(s));
}

/* Command Execution Handlers */
struct proc_search {
	const char *target;
	bool found;
};

static int
proc_find_callout(proc_t p, void *arg)
{
	struct proc_search *ps = (struct proc_search *)arg;
	const char *name = proc_best_name(p);
	if (name && strcmp(name, ps->target) == 0) {
		ps->found = true;
		return 1;
	}
	return 0;
}

static void
cmd_handle_status(void)
{
	char reply[256];
	uint64_t uptime_sec = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &uptime_sec);
	uptime_sec /= NSEC_PER_SEC;

	unsigned free_pages = vm_page_free_count;
	unsigned free_mb = (free_pages * 4096u) / (1024u * 1024u);

	struct proc_search ps_launchd = {"launchd", false};
	struct proc_search ps_bbd = {"backboardd", false};
	struct proc_search ps_sb = {"SpringBoard", false};

	proc_iterate(PROC_ALLPROCLIST, proc_find_callout, &ps_launchd, NULL, NULL);
	proc_iterate(PROC_ALLPROCLIST, proc_find_callout, &ps_bbd, NULL, NULL);
	proc_iterate(PROC_ALLPROCLIST, proc_find_callout, &ps_sb, NULL, NULL);

	snprintf(reply, sizeof(reply),
	    "STATUS: OK\nuptime: %llus\nfree_pages: %u (%u MB)\nproc_launchd: %s\nproc_backboardd: %s\nproc_SpringBoard: %s\n",
	    uptime_sec, free_pages, free_mb,
	    ps_launchd.found ? "RUNNING" : "NOT_FOUND",
	    ps_bbd.found ? "RUNNING" : "NOT_FOUND",
	    ps_sb.found ? "RUNNING" : "NOT_FOUND");
	send_str(reply);
}

static void
cmd_handle_log(void)
{
	if (!ramoops_console_base) {
		ramoops_console_base = ml_io_map(PONG_RAMOOPS_PHYS_BASE + PONG_RAMOOPS_CONSOLE_OFFSET, PONG_RAMOOPS_CONSOLE_BYTES);
	}
	if (!ramoops_console_base) {
		send_str("ERROR: cannot map ramoops console\n");
		return;
	}

	volatile struct pong_ramoops_header *hdr = (volatile struct pong_ramoops_header *)ramoops_console_base;
	if (hdr->sig != PONG_RAMOOPS_MAGIC) {
		send_str("ERROR: ramoops console bad magic\n");
		return;
	}

	uint32_t capacity = PONG_RAMOOPS_CONSOLE_BYTES - PONG_RAMOOPS_HEADER_BYTES;
	uint32_t start = hdr->start;
	uint32_t size = hdr->size;
	if (start >= capacity || size > capacity) {
		send_str("ERROR: corrupt ramoops indices\n");
		return;
	}

	/* Bound one log request so USB polling yields regularly on a busy console. */
	const uint32_t max_log_bytes = 65536;
	uint32_t skip = (size > max_log_bytes) ? size - max_log_bytes : 0;
	uint32_t remaining = size - skip;
	uint32_t pos = (size == capacity) ? (start + skip) % capacity : skip;
	uint8_t staging[4096];
	send_str("[LOG_START]\n");
	if (skip) send_str("[LOG_TRUNCATED: newest 65536 bytes]\n");
	volatile const uint8_t *buffer = (volatile const uint8_t *)(ramoops_console_base + PONG_RAMOOPS_HEADER_BYTES);
	while (remaining > 0 && ctl_configured) {
		uint32_t chunk = remaining > sizeof(staging) ? sizeof(staging) : remaining;
		uint32_t tail = capacity - pos;
		if (chunk > tail) chunk = tail;
		copy_from_device(staging, buffer + pos, chunk);
		send_response(staging, chunk);
		remaining -= chunk;
		pos = (pos + chunk) % capacity;
	}
	send_str("\n[LOG_END]\n");
}

static void
cmd_handle_reboot(bool to_recovery)
{
	if (to_recovery) {
		(void)pong_pmic_restart_reason(reboot_recovery_warm ? 0x101 : 1);   /* PMIC restart reason: recovery */
		if (!imem_base) {
			imem_base = ml_io_map(IMEM_PHYS_BASE, IMEM_SIZE);
		}
		if (imem_base) {
			*(volatile uint32_t *)(imem_base + IMEM_RECOVERY_OFFSET) = IMEM_MAGIC_RECOVERY;
			__asm__ volatile("dsb sy" ::: "memory");
			pmsg_log("[PONG_USB] recovery flag 0x%08x set\n", IMEM_MAGIC_RECOVERY);
			{
				char rr[96];

				snprintf(rr, sizeof(rr), "reboot-recovery: ok (rebooting to TWRP) pmic %08x\n", pong_pmic_restart_result);
				send_str(rr);
			}
		} else {
			send_str("reboot-recovery: error mapping IMEM; falling back to normal reboot\n");
		}
	} else {
		send_str("reboot: ok\n");
	}

	delay_for_interval(50, NSEC_PER_MSEC);
	/*
	 * z94: dropping PS_HOLD is a cold reset, so commit the file systems first. Without it APFS lost writes made a minute
	 * before a USB restart (11-16: a 44-byte file written over USB came back as its older 32-byte self).
	 */
	if (!reboot_nosync) {
		pmsg_log("[PONG_USB] syncing file systems before the restart\n");
		(void)sync_internal();
		pmsg_log("[PONG_USB] sync done\n");
	}
	/*
	 * reboot_kernel() panics here with "Halt/Restart Timed Out" (no restart handler answers), and
	 * PSCI SYSTEM_RESET returned without a reset (both 11-10). The stock kernel's restart node is
	 * restart@c264000, "qcom,pshold": drop PS_HOLD and the PMIC resets the board.
	 */
	vm_offset_t pshold = ml_io_map(0x0c264000UL, 0x1000);
	if (pshold) {
		pmsg_log("[PONG_USB] dropping PS_HOLD\n");
		*(volatile uint32_t *)pshold = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		delay_for_interval(500, NSEC_PER_MSEC);
		pmsg_log("[PONG_USB] PS_HOLD dropped, still running\n");
	}
	reboot_kernel(to_recovery ? RB_QUICK : RB_AUTOBOOT, NULL);
}

static void
cmd_handle_screenshot(void)
{
	if (!vinfo.v_baseaddr) {
		send_str("ERROR: video framebuffer not available\n");
		return;
	}
	unsigned width = (unsigned)vinfo.v_width;
	unsigned height = (unsigned)vinfo.v_height;
	unsigned depth = (unsigned)vinfo.v_depth;
	unsigned rowbytes = (unsigned)vinfo.v_rowbytes;

	if (width != 2800 || height != 1752 || depth != 32) {
		send_str("ERROR: unexpected framebuffer geometry\n");
		return;
	}

	char header[64];
	unsigned total_bytes = rowbytes * height;
	snprintf(header, sizeof(header), "SCREENSHOT %u %u BGRA %u\n", width, height, total_bytes);
	send_str(header);

	const volatile uint8_t *fb = (const volatile uint8_t *)vinfo.v_baseaddr;
	uint8_t staging[4096];
	unsigned sent = 0;
	while (sent < total_bytes && ctl_configured) {
		unsigned chunk = total_bytes - sent;
		if (chunk > sizeof(staging)) chunk = sizeof(staging);

		for (unsigned w = 0; w < 500 && ctl_tx_active; w++) {
			process_events();
			delay_for_interval(1, NSEC_PER_MSEC);
		}
		if (ctl_tx_active) {
			pmsg_log("[PONG_USB] screenshot tx drop\n");
			return;
		}

		copy_from_device(staging, fb + sent, chunk);
		memcpy((void *)(dma_wcomb + OFF_TX_BIG), staging, chunk);
		ctl_tx_active = true;
		ep_transfer(3, OFF_TX_TRB, OFF_TX_BIG, chunk, DWC3_TRBCTL_NORMAL);
		sent += chunk;
	}
	for (unsigned w = 0; w < 500 && ctl_tx_active; w++) {
		process_events();
		delay_for_interval(1, NSEC_PER_MSEC);
	}
}

/*
 * `fbraw <step> <line>`: the picture the panel is shown, every <step>-th pixel and line, from output line <line>, as raw
 * BGRA. One line "fbraw: <width> <height> <line> <n> <crc32>" and then n bytes (at most 512 KiB, whole lines), so the
 * PC asks for the next piece itself: `screenshot` sends 19 MB in one go and holds this thread for all of it.
 */
static void
cmd_handle_fbraw(const char *args)
{
	static uint32_t *buf;
	const unsigned cap = 512u * 1024u;
	const char *p = args;
	unsigned step = parse_uint(&p), line = parse_uint(&p), width, height, n = 0;
	char header[80];

	if (!vinfo.v_baseaddr || vinfo.v_depth != 32 || step < 1 || step > 16) {
		send_str("fbraw: error\n");
		return;
	}
	if (!buf && !(buf = kalloc_data(cap, Z_WAITOK))) {
		send_str("fbraw: no memory\n");
		return;
	}
	width = (unsigned)vinfo.v_width / step;
	height = (unsigned)vinfo.v_height / step;
	for (unsigned y = line; y < height && (n + width) * 4 <= cap; y++) {
		const volatile uint32_t *row = (const volatile uint32_t *)(vinfo.v_baseaddr + (unsigned long)y * step * vinfo.v_rowbytes);

		for (unsigned x = 0; x < width; x++) {
			buf[n++] = row[x * step];
		}
	}
	snprintf(header, sizeof(header), "fbraw: %u %u %u %u %08x\n", width, height, line, n * 4, crc32(0, buf, n * 4));
	send_str(header);
	send_response(buf, n * 4);
}

static void
cmd_handle_tap(const char *args)
{
	const char *p = args;
	unsigned x = parse_uint(&p);
	unsigned y = parse_uint(&p);

	if (x > 65535 || y > 65535) {
		send_str("ERROR: coordinates out of range (0..65535)\n");
		return;
	}

	pong_touch_post(1, 0, x, y); /* DOWN */
	delay_for_interval(30, NSEC_PER_MSEC);
	pong_touch_post(3, 0, x, y); /* UP */

	char reply[64];
	snprintf(reply, sizeof(reply), "tap: ok (%u, %u)\n", x, y);
	send_str(reply);
}

static void
cmd_handle_swipe(const char *args)
{
	const char *p = args;
	unsigned x1 = parse_uint(&p);
	unsigned y1 = parse_uint(&p);
	unsigned x2 = parse_uint(&p);
	unsigned y2 = parse_uint(&p);
	unsigned duration_ms = parse_uint(&p);

	if (duration_ms < 50) duration_ms = 50;
	if (duration_ms > 5000) duration_ms = 5000;

	unsigned steps = duration_ms / 10;
	if (steps < 5) steps = 5;

	pong_touch_post(1, 0, x1, y1); /* DOWN */
	delay_for_interval(10, NSEC_PER_MSEC);

	for (unsigned i = 1; i <= steps; i++) {
		unsigned cur_x = x1 + (int)((int)x2 - (int)x1) * (int)i / (int)steps;
		unsigned cur_y = y1 + (int)((int)y2 - (int)y1) * (int)i / (int)steps;
		pong_touch_post(2, 0, cur_x, cur_y); /* MOVE */
		delay_for_interval(10, NSEC_PER_MSEC);
	}

	pong_touch_post(3, 0, x2, y2); /* UP */

	char reply[64];
	snprintf(reply, sizeof(reply), "swipe: ok (%u,%u)->(%u,%u) in %ums\n", x1, y1, x2, y2, duration_ms);
	send_str(reply);
}

/* cpus: how busy each core was since the previous `cpus` (the first call: since boot). */
static void
cmd_handle_cpus(void)
{
	static uint64_t last_idle[8], last_time;
	char reply[160];
	uint64_t now = mach_absolute_time(), elapsed = now - last_time, ms = 0;
	int n;

	absolutetime_to_nanoseconds(elapsed, &ms);
	n = snprintf(reply, sizeof(reply), "cpus: %llu ms prefer=%d busy%%:", ms / NSEC_PER_MSEC, pong_prefer_cluster);
	for (unsigned c = 0; c < 8; c++) {
		uint64_t idle = pong_cpu_idle_mach(c);
		uint64_t delta = idle - last_idle[c];
		unsigned busy = (idle == UINT64_MAX || elapsed == 0 || delta >= elapsed) ? 0 : (unsigned)(100 - delta * 100 / elapsed);

		last_idle[c] = idle;
		if (n > 0 && n < (int)sizeof(reply) - 6) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " %u", busy);
		}
	}
	last_time = now;
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/*
 * top: the processes that used most CPU time since the previous `top` (the first call: since boot),
 * in milliseconds. Pid 0 is the kernel.
 */
#define TOP_SEEN 512
#define TOP_SHOWN 8

struct top_state {
	struct { int pid; uint64_t total; } seen[TOP_SEEN];
	unsigned nseen;
	struct { int pid; uint64_t delta; char name[20]; } best[TOP_SHOWN];
	uint64_t sum;
};

static struct top_state top_state;

static void
top_account(int pid, const char *name, task_t task)
{
	struct proc_taskinfo_internal info;
	uint64_t total, delta;
	unsigned i, slot;

	if (task == TASK_NULL) {
		return;
	}
	bzero(&info, sizeof(info));
	fill_taskprocinfo(task, &info);
	total = info.pti_total_user + info.pti_total_system;
	for (i = 0; i < top_state.nseen && top_state.seen[i].pid != pid; i++) {
	}
	if (i == top_state.nseen) {
		if (top_state.nseen == TOP_SEEN) {
			return;
		}
		top_state.seen[top_state.nseen++].pid = pid;
		top_state.seen[i].total = 0;
	}
	delta = total >= top_state.seen[i].total ? total - top_state.seen[i].total : total;
	top_state.seen[i].total = total;
	top_state.sum += delta;
	/* keep the TOP_SHOWN largest: replace the smallest kept one when this is larger */
	slot = 0;
	for (i = 1; i < TOP_SHOWN; i++) {
		if (top_state.best[i].delta < top_state.best[slot].delta) {
			slot = i;
		}
	}
	if (delta > top_state.best[slot].delta) {
		top_state.best[slot].pid = pid;
		top_state.best[slot].delta = delta;
		strlcpy(top_state.best[slot].name, name ? name : "?", sizeof(top_state.best[slot].name));
	}
}

static int
top_callout(proc_t p, __unused void *arg)
{
	if (proc_pid(p) != 0) {
		top_account(proc_pid(p), proc_best_name(p), proc_task(p));
	}
	return 0;
}

static void
cmd_handle_top(void)
{
	static uint64_t last_time;
	char reply[400];
	uint64_t now = mach_absolute_time(), ms = 0, value = 0;
	int n;

	bzero(top_state.best, sizeof(top_state.best));
	top_state.sum = 0;
	top_account(0, "kernel", kernel_task);
	proc_iterate(PROC_ALLPROCLIST, top_callout, NULL, NULL, NULL);
	absolutetime_to_nanoseconds(now - last_time, &ms);
	last_time = now;
	absolutetime_to_nanoseconds(top_state.sum, &value);
	n = snprintf(reply, sizeof(reply), "top: %llu ms wall, %llu ms cpu:", ms / NSEC_PER_MSEC, value / NSEC_PER_MSEC);
	for (unsigned shown = 0; shown < TOP_SHOWN; shown++) {
		unsigned slot = 0;

		/* largest first */
		for (unsigned i = 1; i < TOP_SHOWN; i++) {
			if (top_state.best[i].delta > top_state.best[slot].delta) {
				slot = i;
			}
		}
		if (top_state.best[slot].delta == 0) {
			break;
		}
		absolutetime_to_nanoseconds(top_state.best[slot].delta, &value);
		if (n > 0 && n < (int)sizeof(reply) - 40) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " %s[%d]=%llu", top_state.best[slot].name,
			    top_state.best[slot].pid, value / NSEC_PER_MSEC);
		}
		top_state.best[slot].delta = 0;
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/*
 * ipis: for every core, IPIs asked for / IPIs taken / timer interrupts taken since the previous `ipis`.
 * A core whose first number grows while the second stays is not being woken.
 */
static void
cmd_handle_ipis(void)
{
	static uint64_t last[3][8];
	const volatile uint64_t *now[3] = { armcpu_ipi_sent, armcpu_ipi_recv, armcpu_timer_recv };
	char reply[400];
	int n = snprintf(reply, sizeof(reply), "ipis sent/recv/timer:");

	for (unsigned c = 0; c < 8; c++) {
		uint64_t delta[3];

		for (unsigned k = 0; k < 3; k++) {
			uint64_t value = now[k][c];

			delta[k] = value - last[k][c];
			last[k][c] = value;
		}
		if (n > 0 && n < (int)sizeof(reply) - 48) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " c%u=%llu/%llu/%llu", c, delta[0], delta[1], delta[2]);
		}
	}
	if (n > 0 && n < (int)sizeof(reply) - 64) {
		/* the longest single IPI send since the last `ipis`, and how many ever took more than 100 us */
		const uint64_t ticks = armcpu_ipi_max_ticks;

		armcpu_ipi_max_ticks = 0;
		n += snprintf(reply + n, sizeof(reply) - (size_t)n, " | send max %lluus slow %llu", ticks * 10 / 192,
		    armcpu_ipi_slow);
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/* Unsigned number, decimal or 0x hexadecimal */
static uint32_t
parse_num(const char **p)
{
	uint32_t val = 0;

	while (**p == ' ') {
		(*p)++;
	}
	if ((*p)[0] != '0' || ((*p)[1] != 'x' && (*p)[1] != 'X')) {
		return parse_uint(p);
	}
	for (*p += 2;; (*p)++) {
		char c = **p;

		if (c >= '0' && c <= '9') {
			val = (val << 4) | (uint32_t)(c - '0');
		} else if (c >= 'a' && c <= 'f') {
			val = (val << 4) | (uint32_t)(c - 'a' + 10);
		} else if (c >= 'A' && c <= 'F') {
			val = (val << 4) | (uint32_t)(c - 'A' + 10);
		} else {
			return val;
		}
	}
}

/*
 * gic: the distributor's view of the eight IPI SPIs (group, enable, pending, active, group modifier, trigger,
 * priorities, routes as high:low) and the CPU interface of the core that runs this command.
 */
static void
cmd_handle_gic(void)
{
	const uint32_t base = armcpu_ipi_spi_base();
	const uint32_t word = (base / 32) * 4;
	uint64_t icc[6];
	char reply[640];
	int n;

	armcpu_icc_state(icc);
	n = snprintf(reply, sizeof(reply),
	    "gic: mode=%u base=%u ctlr=%x typer=%x grp=%x en=%x pend=%x act=%x mod=%x cfg=%x pri=%x/%x rt=",
	    armcpu_ipi_mode, base, armcpu_gic_peek(0), armcpu_gic_peek(4), armcpu_gic_peek(0x80 + word),
	    armcpu_gic_peek(0x100 + word), armcpu_gic_peek(0x200 + word), armcpu_gic_peek(0x300 + word),
	    armcpu_gic_peek(0xd00 + word), armcpu_gic_peek(0xc00 + (base / 16) * 4),
	    armcpu_gic_peek(0x400 + (base / 4) * 4), armcpu_gic_peek(0x404 + (base / 4) * 4));
	for (uint32_t c = 0; c < 8; c++) {
		if (n > 0 && n < (int)sizeof(reply) - 24) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, "%s%x:%x", c ? "," : "",
			    armcpu_gic_peek(0x6004 + 8 * (base + c)), armcpu_gic_peek(0x6000 + 8 * (base + c)));
		}
	}
	if (n > 0 && n < (int)sizeof(reply) - 130) {
		n += snprintf(reply + n, sizeof(reply) - (size_t)n,
		    " | icc mpidr=%llx ctlr=%llx pmr=%llx grpen1=%llx rpr=%llx hppir1=%llx",
		    icc[5], icc[0], icc[1], icc[2], icc[3], icc[4]);
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/*
 * gicr OFF [N] / gicw OFF VALUE: read N (1..8) words of the GIC distributor at OFF, or write one and read it back.
 * rdr CPU OFF [N] / rdw CPU OFF VALUE: the same for the redistributor frames of core CPU (SGI frame at 0x10000).
 */
static void
cmd_handle_gic_rw(const char *args, bool redist, bool write)
{
	const char *p = args;
	uint32_t cpu = redist ? parse_num(&p) : 0;
	uint32_t off = parse_num(&p) & ~3U;
	uint32_t value = parse_num(&p);
	uint32_t count = write ? 1 : (value < 1 ? 1 : (value > 8 ? 8 : value));
	char reply[160];
	int n;

	if (write && redist) {
		armcpu_redist_poke(cpu, off, value);
	} else if (write) {
		armcpu_gic_poke(off, value);
	}
	n = snprintf(reply, sizeof(reply), "%s%u %x:", redist ? "rd" : "gic", cpu, off);
	for (uint32_t i = 0; i < count; i++) {
		if (n > 0 && n < (int)sizeof(reply) - 12) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " %x",
			    redist ? armcpu_redist_peek(cpu, off + 4 * i) : armcpu_gic_peek(off + 4 * i));
		}
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/* ipimode N: how an IPI is raised from now on (0 GICD_ISPENDR, 1 SGI 0, 2 GICD_SETSPI_NSR; anything else: report) */
static void
cmd_handle_ipimode(const char *args)
{
	const char *p = args;
	uint32_t mode = parse_num(&p);
	char reply[48];

	if (mode <= 2) {
		armcpu_ipi_mode = mode;
	}
	snprintf(reply, sizeof(reply), "ipimode: %u\n", armcpu_ipi_mode);
	send_str(reply);
}

/*
 * tick: the fallback's settings and, per core, idle-timer wake-ups since the previous `tick`.
 * idletick N: idle cores wake after N microseconds (0 off, at most 1000000). Works only when the boot argument
 * armcpu-idle-tick-us registered the idle callbacks (registered=1).
 * timeripi N: 1 = every timer interrupt also runs the IPI callback.
 */
static void
cmd_handle_tick(const char *args, int which)
{
	static uint64_t last[8];
	const char *p = args;
	char reply[320];
	int n;

	if (which == 1) {
		uint32_t us = parse_num(&p);

		armcpu_idle_tick_us = us <= 1000000 ? us : 0;
	} else if (which == 2) {
		armcpu_timer_ipi = parse_num(&p) == 1 ? 1 : 0;
	}
	n = snprintf(reply, sizeof(reply), "tick: registered=%u idle_us=%u timer_ipi=%u wakes:",
	    armcpu_idle_registered, armcpu_idle_tick_us, armcpu_timer_ipi);
	for (unsigned c = 0; c < 8; c++) {
		uint64_t value = armcpu_idle_wakes[c];

		if (n > 0 && n < (int)sizeof(reply) - 28) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " c%u=%llu", c, value - last[c]);
		}
		last[c] = value;
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/*
 * ipitrace: per core, when it last took an IPI (ms of uptime, 0 = never) and how many of its IPIs were SGIs; then
 * the distributor words read back when the core's IPI SPI was set up: enable / trigger / route / pending.
 */
static void
cmd_handle_ipitrace(void)
{
	char reply[700];
	int n = snprintf(reply, sizeof(reply), "ipitrace: now=%llu last/sgi:", armcpu_now_ms());

	for (unsigned c = 0; c < 8; c++) {
		if (n > 0 && n < (int)sizeof(reply) - 48) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " c%u=%llu/%llu", c, armcpu_ipi_last_ms[c],
			    armcpu_sgi_recv[c]);
		}
	}
	if (n > 0 && n < (int)sizeof(reply) - 32) {
		n += snprintf(reply + n, sizeof(reply) - (size_t)n, " setup en/cfg/rt/pend:");
	}
	for (unsigned c = 0; c < 8; c++) {
		if (n > 0 && n < (int)sizeof(reply) - 44) {
			n += snprintf(reply + n, sizeof(reply) - (size_t)n, " %x/%x/%x/%x", armcpu_ipi_cfg[c][0],
			    armcpu_ipi_cfg[c][1], armcpu_ipi_cfg[c][2], armcpu_ipi_cfg[c][3]);
		}
	}
	if (n > 0 && n < (int)sizeof(reply) - 2) {
		reply[n] = '\n';
		reply[n + 1] = '\0';
	}
	send_str(reply);
}

/*
 * wifiup: power PCIe0 up, train the link to the Wi-Fi chip and read its ID (about 0.4 s, at most about 1.7 s).
 * wifidown: put the chip back in reset. The reply is pong_wifi_link.c's result line.
 */
static void
cmd_handle_wifi(bool up)
{
	char reply[400];

	reply[0] = '\0';
	if (up) {
		(void)pong_wifi_link_up(reply, sizeof(reply));
	} else {
		(void)pong_wifi_link_down(reply, sizeof(reply));
	}
	send_str(reply[0] ? reply : "wifi: no reply\n");
}

/*
 * gpuprobe [cx|gmuclk|gmu|gmufw]: staged Adreno 650 probe (GCC -> GPUCC -> SMMU GR0 -> RBBM_STATUS).
 * Plain `gpuprobe` (mode 1) is strictly read-only (zero writes); `gpuprobe cx` (mode 3)
 * powers on GPU_CC_CX_GDSCR and enables AHB + SMMU vote clocks before reading SMMU GR0;
 * `gpuprobe gmuclk` (mode 6) also brings up the GMU 200 MHz RCG + 5 GMU branches and reads
 * AOP cmd-db ARC entries and GMU status registers; `gpuprobe gmu` (mode 7) reuses mode 6's
 * clocks and reads the GMU cold-start preconditions (RSCC + fault words) read-only;
 * `gpuprobe gmufw` (mode 8) reuses mode 6's clocks and mode 7's preconditions, then loads
 * `a650_gmu.bin`'s ITCM/DTCM blocks into GMU memory and reads them back (CM3 reset not released).
 */
static void
cmd_handle_gpuprobe(int mode)
{
	char reply[896];

	reply[0] = '\0';
	(void)pong_gpu_probe_usb(reply, sizeof(reply), mode);
	send_str(reply[0] ? reply : "gpuprobe: no reply\n");
}

/*
 * wifimhi: after `wifiup`, give the Wi-Fi chip's BAR0 an address, turn on its memory decoding only and read the
 * MHI and BHI registers (no DMA, no firmware). The reply is pong_wifi_link.c's result line.
 */
static void
cmd_handle_wifimhi(void)
{
	char reply[400];

	reply[0] = '\0';
	(void)pong_wifi_mhi_read(reply, sizeof(reply));
	send_str(reply[0] ? reply : "wifimhi: no reply\n");
}

/*
 * wifis3a [bank]: after `wifiup` and `wifimhi`, read (never write) what the Wi-Fi chip's first DMA will depend on:
 * the Apps SMMU's ID, fault and stream match registers, the PCIe controller's BDF->SID table, the endpoint's MSI and
 * PCIe capabilities and the chip's boot state. `wifis3a bank` also reads the context bank a later stage would take.
 */
static void
cmd_handle_wifis3a(int banks)
{
	char reply[640];

	reply[0] = '\0';
	(void)pong_wifi_stage3a(reply, sizeof(reply), banks);
	send_str(reply[0] ? reply : "wifis3a: no reply\n");
}

/*
 * wifis3b [sid|bank|smr|undo]: Wi-Fi stage 3b, one class of writes per call (pong_wifi_link.c). Plain `wifis3b`
 * only reads and shows the values the writes would use; `sid` writes the endpoint's BDF->SID table word; `bank`
 * allocates the page tables and the DMA arena and programs a free SMMU context bank; `smr` routes PCIe0's streams
 * into that bank; `undo` takes the stream match entry and the bank out again. Bus mastering and MSI stay off.
 */
static void
cmd_handle_wifis3b(int what)
{
	char reply[640];

	reply[0] = '\0';
	(void)pong_wifi_stage3b(reply, sizeof(reply), what);
	send_str(reply[0] ? reply : "wifis3b: no reply\n");
}

/*
 * bl: read-only survey of the DSI0 register block the backlight transfer uses (mode 0, zero writes).
 * `bl N` with N = 10..2047: send the three DCS long-write packets for that DBV once (mode 1).
 * The reply is pong_backlight_t970.c's single result line; an out-of-range N is rejected there.
 */
static void
cmd_handle_bl(const char *arg)
{
	char reply[512];
	const char *p = arg;
	bool has_num = false;
	uint32_t level = 0;

	reply[0] = '\0';
	while (*p == ' ') {
		p++;
	}
	if (*p >= '0' && *p <= '9') {
		has_num = true;
		level = parse_num(&p);
	}
	(void)pong_backlight_usb(reply, sizeof(reply), has_num ? 1 : 0, level);
	send_str(reply[0] ? reply : "bl: no reply\n");
}

/*
 * temp: the SoC's temperature sensors, read only. TSENS v2: sensor n at TM + 0xa0 + 4n, bits 11:0 signed tenths
 * of a degree, bit 21 valid (UniXNU-gts7xlwifi package/CpuFreqProbe.cpp:121-134, same tablet). Stock DTS:
 * tsens@c222000 TM 0xc263000, sensors 0-15 = aoss-0, cpu-0-0..3, cpuss-0, cpuss-1, cpu-1-0..7, gpuss-0;
 * tsens@c223000 TM 0xc265000, sensors 0-8 = aoss-1, cwlan, video, ddr, q6-hvx, camera, cmpss, npu, gpuss-1.
 * The reply lists whole degrees in that order ("-" = no valid reading), the hottest, and the battery's
 * temperature in tenths when the battery worker has read the fuel gauge.
 */
static vm_offset_t tsens_va[2];

static void
cmd_handle_temp(void)
{
	static const vm_offset_t tm[2] = { 0x0c263000UL, 0x0c265000UL };
	static const unsigned sensors[2] = { 16, 9 };
	char reply[400];
	int n = 0, k, hottest = -32768;

	for (unsigned b = 0; b < 2; b++) {
		if (!tsens_va[b]) {
			tsens_va[b] = ml_io_map(tm[b], 0x1000);
		}
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, "%s", b ? " | t1" : "temp: t0");
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
		if (!tsens_va[b]) {
			k = snprintf(reply + n, sizeof(reply) - (size_t)n, " map-failed");
			n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
			continue;
		}
		for (unsigned i = 0; i < sensors[b]; i++) {
			uint32_t v = *(volatile uint32_t *)(tsens_va[b] + 0xa0 + 4 * i);
			int t = (int)(v & 0xfffu);

			if (t & 0x800) {
				t -= 0x1000;
			}
			if (!(v & (1u << 21))) {
				k = snprintf(reply + n, sizeof(reply) - (size_t)n, " -");
			} else {
				if (t > hottest) {
					hottest = t;
				}
				k = snprintf(reply + n, sizeof(reply) - (size_t)n, " %d", t / 10);
			}
			n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
		}
	}
	if (hottest != -32768) {
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, " | max %d.%d", hottest / 10, hottest < 0 ? -hottest % 10 : hottest % 10);
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
	}
	if (pong_battery_last_decic != -32768) {
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, " | batt %d.%d", pong_battery_last_decic / 10,
		    pong_battery_last_decic < 0 ? -pong_battery_last_decic % 10 : pong_battery_last_decic % 10);
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
	}
	if (pong_battery_last_ma != -32768) {
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, " | soc %d.%d%% %dmA", pong_battery_last_permille / 10,
		    pong_battery_last_permille % 10, pong_battery_last_ma);
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
	}
	if (pong_battery_last_qh != -32768) {
		uint64_t ns = 0;

		absolutetime_to_nanoseconds(pong_battery_last_at, &ns);
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, " qh %d @%llus hold %d", pong_battery_last_qh,
		    ns / NSEC_PER_SEC, pong_chg_hold_state);
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
	}
	if (pong_charger_cnfg[13]) {
		/* MAX77705 charger CHG_CNFG_00 (0xb7) .. CHG_CNFG_12 (0xc3), raw: nothing here changes them */
		k = snprintf(reply + n, sizeof(reply) - (size_t)n, " | chg b7");
		n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
		for (unsigned i = 0; i < 13; i++) {
			k = snprintf(reply + n, sizeof(reply) - (size_t)n, " %02x", pong_charger_cnfg[i]);
			n += k > 0 && k < (int)sizeof(reply) - n ? k : 0;
		}
	}
	(void)snprintf(reply + n, sizeof(reply) - (size_t)n, "\n");
	send_str(reply);
}

/*
 * usbrole (z106): where USB-C host mode would start from, read only (work/usbhost_scope/PLAN.md step 1).
 * Line 1: DWC3 globals. GCTL[13:12] PRTCAPDIR (1 host, 2 device), GSTS[1:0] CURMOD (0 device, 1 host),
 * GHWPARAMS0[2:0] mode (2 = dual role), DSTS[2:0] connect speed. QSCRATCH (Qualcomm glue): GENERAL_CFG 0x08,
 * HS_PHY_CTRL 0x10 (UTMI_OTG_VBUS_VALID bit 20, SW_SESSVLD_SEL bit 28), SS_PHY_CTRL 0x30, PWR_EVNT_IRQ_STAT 0x58.
 * Charger: cached CHG_CNFG_00 (0xb7, mode nibble; OTG boost = bits 1 and 3) and CHG_CNFG_02 (0xb9, OTG_ILIM [7:6]).
 * Line 2: the MAX77705 USBC registers, read by the battery worker on its next tick (10 s) once asked, never from
 * this thread (both bit-bang the same pins, no lock). Meanings: ref/gts7xl-mainline docs/usbc-dp-research.md
 * (origin) "MAX77705 CCIC protocol". `usbrole off` stops those reads. `usbrole xhci` adds the xHCI capability
 * registers at core + 0: never read in device mode on this board, so opt-in.
 */
extern uint8_t pong_ccic_regs[13];
extern volatile uint32_t pong_ccic_want;
extern uint64_t pong_ccic_stamp;

static void
cmd_handle_usbrole(const char *args)
{
	char reply[400];
	uint64_t age_ns = 0;
	const uint8_t *c = pong_ccic_regs;

	if (strcmp(args, " off") == 0) {
		pong_ccic_want = 0;
		send_str("usbrole: ccic reads off\n");
		return;
	}
	if (!core_base || !qscratch_base) {
		send_str("usbrole: dwc3 not mapped\n");
		return;
	}
	pong_ccic_want = 1;
	uint32_t gctl = core_r(DWC3_GCTL), gsts = core_r(0xC118), hw0 = core_r(0xC140), dsts = core_r(0xC70C);
	snprintf(reply, sizeof(reply),
	    "usbrole: id %08x gctl %08x prtcap %u gsts %08x curmod %u hw0 %08x mode %u hw1 %08x hw3 %08x u2phy %08x "
	    "u3pipe %08x dcfg %08x dsts %08x spd %u | qs cfg %08x hs %08x ss %08x pwr %08x | chg cnfg00 %02x 02 %02x %s\n",
	    core_r(0xC120), gctl, (gctl >> 12) & 3, gsts, gsts & 3, hw0, hw0 & 7, core_r(0xC144), core_r(0xC14C),
	    core_r(DWC3_GUSB2PHYCFG(0)), core_r(0xC2C0), core_r(0xC700), dsts, dsts & 7, qs_r(0x08), qs_r(0x10), qs_r(0x30),
	    qs_r(0x58), pong_charger_cnfg[0], pong_charger_cnfg[2], pong_charger_cnfg[13] ? "ok" : "none");
	send_str(reply);
	if (strcmp(args, " xhci") == 0) {
		snprintf(reply, sizeof(reply), "usbrole xhci: cap %08x hcs1 %08x hcs2 %08x hcs3 %08x hcc1 %08x dboff %08x rtsoff %08x\n",
		    core_r(0x00), core_r(0x04), core_r(0x08), core_r(0x0C), core_r(0x10), core_r(0x14), core_r(0x18));
		send_str(reply);
	}
	if (!pong_ccic_stamp) {
		send_str("usbrole ccic: none yet (battery worker reads within 10 s; ask again)\n");
		return;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - pong_ccic_stamp, &age_ns);
	snprintf(reply, sizeof(reply),
	    "usbrole ccic: age %llus hw %02x fw %02x st1 %02x vbadc %u st2 %02x bc %02x chgtyp %u cc0 %02x ccstat %u ccpin %u "
	    "cci %u cc1 %02x pd0 %02x pd1 %02x dfp %u masks %02x %02x %02x %02x\n",
	    age_ns / NSEC_PER_SEC, c[0], c[1], c[2], c[2] >> 4, c[3], c[4], c[4] & 3, c[5], c[5] & 7, c[5] >> 6, (c[5] >> 4) & 3,
	    c[6], c[7], c[8], c[8] >> 7, c[9], c[10], c[11], c[12]);
	send_str(reply);
}

static void cmd_handle_usbhost(const char *args);   /* z109, below the event loop */

/* usbnet (z124): the CDC-NCM function and en1 (work/usbnet_scope/PLAN.md). */
static void
cmd_handle_usbnet(void)
{
	char reply[640];
	int n;

	if (!usb_ncm) {
		send_str("usbnet: off (boot-arg pong_usb_ncm=1 turns it on)\n");
		return;
	}
	n = snprintf(reply, sizeof(reply), "usbnet: alt %u in_max %u notify %u act rx %d tx %d int %d | usb rx %u tx %u "
	    "rx_err %u xfer_fail %u ends %u alt_sets %u reqs %u stalls %u\n", ncm_alt, ncm_in_max, ncm_notify,
	    ncm_rx_active, ncm_tx_active, ncm_int_active, ncm_st.rx, ncm_st.tx, ncm_st.rx_err, ncm_st.xfer_fail,
	    ncm_st.ends, ncm_st.alt_sets, ncm_st.reqs, ncm_st.stalls);
	if (n > 0 && (size_t)n < sizeof(reply) && core_base) {
		/* IN endpoint count (GHWPARAMS3) and the TX FIFOs EP3/EP4 IN use (3, 4): a size of 0 would stall them */
		n += snprintf(reply + n, sizeof(reply) - (size_t)n, "dwc3 hw3 %08x txfifo %08x %08x %08x %08x %08x\n",
		    core_r(0xC14C), core_r(0xC300), core_r(0xC304), core_r(0xC308), core_r(0xC30C), core_r(0xC310));
	}
	if (n > 0 && (size_t)n < sizeof(reply)) pong_usbnet_stat(reply + n, sizeof(reply) - (size_t)n);
	send_str(reply);
}

/* tgprefer NAME N: the thread group of every process called NAME prefers cluster N (0 Silver, 1 Gold, 2 Prime). */
struct tgprefer_state {
	char name[24];
	uint32_t cluster;
	unsigned matched;
	int result;
};

static int
tgprefer_callout(proc_t p, void *arg)
{
	struct tgprefer_state *state = (struct tgprefer_state *)arg;
	const char *name = proc_best_name(p);

	if (name && strcmp(name, state->name) == 0) {
		state->matched++;
		state->result = (int)pong_task_prefer_cluster(proc_task(p), state->cluster);
	}
	return 0;
}

static void
cmd_handle_tgprefer(const char *args)
{
	struct tgprefer_state state = { .result = -1 };
	const char *p = args;
	char reply[80];
	unsigned length = 0;

	while (*p == ' ') {
		p++;
	}
	while (*p && *p != ' ' && length < sizeof(state.name) - 1) {
		state.name[length++] = *p++;
	}
	state.name[length] = '\0';
	state.cluster = parse_uint(&p);
	proc_iterate(PROC_ALLPROCLIST, tgprefer_callout, &state, NULL, NULL);
	snprintf(reply, sizeof(reply), "tgprefer: %s cluster=%u matched=%u kr=%d\n", state.name, state.cluster, state.matched,
	    state.result);
	send_str(reply);
}

/* prefer N: the cluster every thread group prefers (0 Silver, 1 Gold, 2 Prime; 99: as before). */
static void
cmd_handle_prefer(const char *args)
{
	const char *p = args;
	unsigned value = parse_uint(&p);
	char reply[48];

	pong_prefer_cluster = value <= 2 ? (int)value : -1;
	snprintf(reply, sizeof(reply), "prefer: %d\n", pong_prefer_cluster);
	send_str(reply);
}

static int
proc_thread_snapshot_callout(proc_t p, __unused void *arg)
{
	task_t t = proc_task(p);
	if (!t) return 0;
	const char *name = proc_best_name(p);
	if (!name) name = "unknown";
	int pid = proc_pid(p);

	uint64_t snap_sec = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &snap_sec);
	snap_sec /= NSEC_PER_SEC;

	pong_dump_task_threads_pmsg(t, name, pid, (uint32_t)snap_sec);
	return 0;
}

static void
cmd_handle_threads(void)
{
	proc_iterate(PROC_ALLPROCLIST, proc_thread_snapshot_callout, NULL, NULL, NULL);
	send_str("threads: snapshot written to pmsg; use 'log' to read\n");
}

/* ---- fwput: firmware upload over the USB control channel ---- */

#define FWPUT_MAX_NAME   31
#define FWPUT_MAX_SLOTS  8      /* the GPU's one and the Wi-Fi stack's four (amss20, m3, board file, regdb) */
#define FWPUT_MAX_SIZE   (8u * 1024u * 1024u)
#define FWPUT_TIMEOUT_MS 10000u

struct fwput_slot {
    char     name[FWPUT_MAX_NAME + 1];
    uint8_t *data;
    uint32_t cap;      /* bytes allocated at data */
    uint32_t len;
    uint32_t crc;
    bool     used;
    bool     heap;     /* data came from kalloc_data (no contiguous range was free), not IOMallocContiguous */
};

static struct fwput_slot fwput_slots[FWPUT_MAX_SLOTS];

/* Binary receive mode: while set, incoming bulk-OUT bytes are firmware, not a command line. */
static bool fwput_rx_active;
static struct fwput_slot *fwput_rx_slot;
static uint32_t fwput_rx_len;
static uint32_t fwput_rx_got;
static uint32_t fwput_rx_crc;
static uint64_t fwput_rx_deadline;

static uint32_t
fwput_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xffffffffu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
    }
    return crc ^ 0xffffffffu;
}

static void
fwput_reset_deadline(void)
{
    uint64_t interval = 0;
    nanoseconds_to_absolutetime((uint64_t)FWPUT_TIMEOUT_MS * NSEC_PER_MSEC, &interval);
    fwput_rx_deadline = mach_absolute_time() + interval;
}

/* Consume one bulk-OUT chunk while in binary receive mode. */
static void
fwput_feed(const uint8_t *data, unsigned len)
{
    struct fwput_slot *slot = fwput_rx_slot;
    uint32_t remaining = fwput_rx_len - fwput_rx_got;

    if (len > remaining) {
        len = remaining;
    }
    copy_from_device(slot->data + fwput_rx_got, (const volatile uint8_t *)data, len);
    fwput_rx_got += len;
    fwput_reset_deadline();

    if (fwput_rx_got == fwput_rx_len) {
        fwput_rx_active = false;
        uint32_t crc = fwput_crc32(slot->data, slot->len);
        char reply[96];
        if (crc == fwput_rx_crc) {
            snprintf(reply, sizeof(reply), "fwput: ok %s %u %08x\n", slot->name, slot->len, crc);
        } else {
            snprintf(reply, sizeof(reply), "fwput: crc-mismatch %s got %08x want %08x\n",
                slot->name, crc, fwput_rx_crc);
            slot->used = false;
        }
        send_str(reply);
    }
}

/* Called from the control thread's main loop: abandon a stalled upload. */
static void
fwput_check_timeout(void)
{
    if (!fwput_rx_active) {
        return;
    }
    if (mach_absolute_time() < fwput_rx_deadline) {
        return;
    }
    fwput_rx_active = false;
    fwput_rx_slot->used = false;
    char reply[64];
    snprintf(reply, sizeof(reply), "fwput: timeout got %u\n", fwput_rx_got);
    send_str(reply);
}

static void
cmd_handle_fwput(const char *args)
{
    const char *p = args;
    char name[FWPUT_MAX_NAME + 1];
    unsigned name_len = 0;

    while (*p == ' ') {
        p++;
    }
    while (*p && *p != ' ' && name_len < FWPUT_MAX_NAME) {
        char c = *p;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-')) {
            send_str("fwput: bad-name\n");
            return;
        }
        name[name_len++] = c;
        p++;
    }
    if (name_len == 0) {
        send_str("fwput: bad-name\n");
        return;
    }
    name[name_len] = '\0';

    uint32_t size = parse_num(&p);
    uint32_t crc = parse_num(&p);

    if (size < 1 || size > FWPUT_MAX_SIZE) {
        send_str("fwput: bad-size\n");
        return;
    }

    struct fwput_slot *slot = NULL;
    struct fwput_slot *free_slot = NULL;
    for (unsigned i = 0; i < FWPUT_MAX_SLOTS; i++) {
        if (fwput_slots[i].used && strcmp(fwput_slots[i].name, name) == 0) {
            slot = &fwput_slots[i];
            break;
        }
        if (!fwput_slots[i].used && !free_slot) {
            free_slot = &fwput_slots[i];
        }
    }
    if (!slot) {
        slot = free_slot;
    }
    if (!slot) {
        send_str("fwput: no-slot\n");
        return;
    }

    if (!slot->data || slot->cap < size) {
        /*
         * Every reader takes the image by its virtual address (pong_fw_lookup): the Wi-Fi stack and the hand-driven
         * stages copy it, the GPU probe reads it. A physically contiguous buffer is only a preference: on the SM-T970
         * the 4.4 MB amss20.bin found no contiguous range on 3 of 5 boots (11-14), so fall back to ordinary memory.
         */
        IOPhysicalAddress phys = 0;
        bool heap = false;
        void *buf = IOMallocContiguous(size, 4096, &phys);
        if (!buf) {
            buf = kalloc_data(size, Z_WAITOK);
            heap = true;
        }
        if (!buf) {
            send_str("fwput: no-mem\n");
            return;
        }
        if (slot->data) {
            if (slot->heap) {
                kfree_data(slot->data, slot->cap);
            } else {
                IOFreeContiguous(slot->data, slot->cap);
            }
        }
        slot->data = buf;
        slot->cap = size;
        slot->heap = heap;
    }

    slot->len = size;
    slot->crc = crc;
    strlcpy(slot->name, name, sizeof(slot->name));
    slot->used = true;

    fwput_rx_active = true;
    fwput_rx_slot = slot;
    fwput_rx_len = size;
    fwput_rx_got = 0;
    fwput_rx_crc = crc;
    fwput_reset_deadline();

    char reply[64];
    snprintf(reply, sizeof(reply), "fwput: ready %u\n", size);
    send_str(reply);
}

static void
cmd_handle_fwlist(void)
{
    char reply[256];
    int n = 0;

    for (unsigned i = 0; i < FWPUT_MAX_SLOTS; i++) {
        if (fwput_slots[i].used) {
            n += snprintf(reply + n, sizeof(reply) - (size_t)n, "%s %u %08x\n",
                fwput_slots[i].name, fwput_slots[i].len, fwput_slots[i].crc);
        }
    }
    if (n == 0) {
        send_str("fwlist: (empty)\n");
    } else {
        send_str(reply);
    }
}

/*
 * Look up an uploaded firmware blob by name. Returns 0 and sets *data and *len on
 * success, -1 if not found. The returned pointer stays valid until the next
 * `fwput` that replaces the same name (or a timeout discards it).
 */
int
pong_fw_lookup(const char *name, const uint8_t **data, uint32_t *len)
{
    for (unsigned i = 0; i < FWPUT_MAX_SLOTS; i++) {
        if (fwput_slots[i].used && strcmp(fwput_slots[i].name, name) == 0) {
            if (data) {
                *data = fwput_slots[i].data;
            }
            if (len) {
                *len = fwput_slots[i].len;
            }
            return 0;
        }
    }
    return pong_gpu_store_lookup(name, data, len);   /* the GPU firmware loaded at boot from the Data volume (pong_wifi_tools.c) */
}

/*
 * wifis3c [msi|bm|undo] and wifis3d [copy|go]: Wi-Fi stages 3c (MSI into the sink page, endpoint bus mastering) and
 * 3d (boot loader image through BHI; needs `fwput amss20.bin` first). One class of writes per call; the reply is
 * pong_wifi_link.c's result line.
 */
static void
cmd_handle_wifis3cd(int stage, int what)
{
	char reply[640];

	reply[0] = '\0';
	if (stage == 3) {
		(void)pong_wifi_stage3c(reply, sizeof(reply), what);
	} else if (stage == 4) {
		(void)pong_wifi_stage3d(reply, sizeof(reply), what);
	} else {
		(void)pong_wifi_stage4(reply, sizeof(reply), what);    /* wifis4 [ctx|m0|copy|go|poll] */
	}
	send_str(reply[0] ? reply : "wifis3: no reply\n");
}

/* Dispatch Received Command String */
static void
dispatch_command(const char *cmd)
{
	pmsg_log("[PONG_USB] cmd: '%s'\n", cmd);

	if (strcmp(cmd, "ping") == 0) {
		send_str("pong\n");
	} else if (strcmp(cmd, "status") == 0) {
		cmd_handle_status();
	} else if (strcmp(cmd, "log") == 0) {
		cmd_handle_log();
	} else if ((strcmp(cmd, "reboot") == 0 || strncmp(cmd, "reboot-recovery", 15) == 0) && pong_boot_busy()) {
		/* bsd/dev/pong_boot_write.c is writing chunks of the boot partition: a restart now leaves it mixed */
		send_str("reboot: refused, the boot partition is being written ('bootwrite status'; 'reboot force' overrides)\n");
	} else if (strcmp(cmd, "reboot") == 0 || strcmp(cmd, "reboot force") == 0) {
		reboot_nosync = strcmp(cmd, "reboot force") == 0;
		cmd_handle_reboot(false);
	} else if (strcmp(cmd, "reboot-recovery") == 0) {
		cmd_handle_reboot(true);
	} else if (strcmp(cmd, "reboot-recovery warm") == 0) {
		reboot_recovery_warm = true;
		cmd_handle_reboot(true);
	} else if (strncmp(cmd, "bootput", 7) == 0 || strcmp(cmd, "bootloc") == 0 || strcmp(cmd, "bootwrite status") == 0 ||
	    strncmp(cmd, "bootcrc", 7) == 0 || strncmp(cmd, "bootpatch", 9) == 0) {
		/* a new boot image written from iOS (bsd/dev/pong_boot_write.c) */
		static char bw_reply[400];

		bw_reply[0] = '\0';
		(void)pong_boot_usb(bw_reply, sizeof(bw_reply), cmd);
		send_str(bw_reply[0] ? bw_reply : "bootput: no reply\n");
	} else if (strcmp(cmd, "ponstat") == 0) {
		/* the PMIC power-on peripheral: reset reasons, PS_HOLD reset type, restart reason (pong_buttons.c) */
		char pon_reply[200];

		pon_reply[0] = '\0';
		(void)pong_pon_dump(pon_reply, sizeof(pon_reply));
		send_str(pon_reply[0] ? pon_reply : "ponstat: no reply\n");
	} else if (strcmp(cmd, "screenshot") == 0) {
		cmd_handle_screenshot();
	} else if (strncmp(cmd, "fbraw ", 6) == 0) {
		cmd_handle_fbraw(cmd + 6);
	} else if (strncmp(cmd, "button ", 7) == 0) {
		/* `button KEYS MS`: press the hardware buttons named by KEYS together (digits: 0 power, 1 volume up, 2 volume down),
		 * hold MS milliseconds (default 150), release; "button 01 300" is the iPad screenshot */
		const char *k = cmd + 7;
		unsigned mask = 0, ms = 0;
		char reply[64];

		for (; *k >= '0' && *k <= '2'; k++) {
			mask |= 1u << (*k - '0');
		}
		while (*k == ' ') {
			k++;
		}
		for (; *k >= '0' && *k <= '9' && ms < 10000; k++) {
			ms = ms * 10 + (unsigned)(*k - '0');
		}
		if (ms == 0) {
			ms = 150;
		}
		if (ms > 10000) {
			ms = 10000;
		}
		for (unsigned b = 0; b < 3; b++) {
			if (mask & (1u << b)) {
				pong_touch_post(4, b, 0, 0);   /* PONG_BUTTON_DOWN (sys/pong_input.h) */
				delay_for_interval(20, NSEC_PER_MSEC);
			}
		}
		delay_for_interval(ms, NSEC_PER_MSEC);
		for (unsigned b = 0; b < 3; b++) {
			if (mask & (1u << b)) {
				pong_touch_post(5, b, 0, 0);   /* PONG_BUTTON_UP */
			}
		}
		snprintf(reply, sizeof(reply), "button: ok (mask %u, %u ms)\n", mask, ms);
		send_str(reply);
	} else if (strncmp(cmd, "tap ", 4) == 0) {
		cmd_handle_tap(cmd + 4);
	} else if (strncmp(cmd, "swipe ", 6) == 0) {
		cmd_handle_swipe(cmd + 6);
	} else if (strcmp(cmd, "threads") == 0) {
		cmd_handle_threads();
	} else if (strcmp(cmd, "cpus") == 0) {
		cmd_handle_cpus();
	} else if (strcmp(cmd, "cpuperf") == 0) {
		char reply[320];

		send_str(pong_cpu_perf_status(reply, sizeof(reply)) > 0 ? reply : "cpuperf: no reply\n");
	} else if (strncmp(cmd, "cpuperf limit ", 14) == 0 || strncmp(cmd, "cpuperf park ", 13) == 0) {
		const bool limit = cmd[8] == 'l';
		const char *p = cmd + (limit ? 14 : 13);

		send_str(pong_cpu_perf_set(limit ? "limit" : "park", (int)parse_uint(&p)) == 0 ? "cpuperf: set\n" :
		    "cpuperf: refused (needs pong_cpu_perf=3 or 4; limit 30..110)\n");
	} else if (strncmp(cmd, "chgoff ", 7) == 0) {
		/* z132: battery only for N minutes (0 ends it) with the cable in; the battery thread applies it within 10 s */
		const char *p = cmd + 7;
		char reply[96];

		pong_chg_hold_min = (int)parse_uint(&p);
		snprintf(reply, sizeof(reply), "chgoff: %d min requested, state now %d (see `temp` hold)\n", pong_chg_hold_min,
		    pong_chg_hold_state);
		send_str(reply);
	} else if (strncmp(cmd, "prefer ", 7) == 0) {
		cmd_handle_prefer(cmd + 7);
	} else if (strcmp(cmd, "top") == 0) {
		cmd_handle_top();
	} else if (strcmp(cmd, "ipis") == 0) {
		cmd_handle_ipis();
	} else if (strcmp(cmd, "gic") == 0) {
		cmd_handle_gic();
	} else if (strncmp(cmd, "gicr ", 5) == 0) {
		cmd_handle_gic_rw(cmd + 5, false, false);
	} else if (strncmp(cmd, "gicw ", 5) == 0) {
		cmd_handle_gic_rw(cmd + 5, false, true);
	} else if (strncmp(cmd, "rdr ", 4) == 0) {
		cmd_handle_gic_rw(cmd + 4, true, false);
	} else if (strncmp(cmd, "rdw ", 4) == 0) {
		cmd_handle_gic_rw(cmd + 4, true, true);
	} else if (strncmp(cmd, "ipimode ", 8) == 0) {
		cmd_handle_ipimode(cmd + 8);
	} else if (strcmp(cmd, "tick") == 0) {
		cmd_handle_tick("", 0);
	} else if (strncmp(cmd, "idletick ", 9) == 0) {
		cmd_handle_tick(cmd + 9, 1);
	} else if (strncmp(cmd, "timeripi ", 9) == 0) {
		cmd_handle_tick(cmd + 9, 2);
	} else if (strcmp(cmd, "ipitrace") == 0) {
		cmd_handle_ipitrace();
	} else if (strcmp(cmd, "wifiup") == 0) {
		cmd_handle_wifi(true);
	} else if (strcmp(cmd, "wifidown") == 0) {
		cmd_handle_wifi(false);
	} else if (strcmp(cmd, "wifimhi") == 0) {
		cmd_handle_wifimhi();
	} else if (strcmp(cmd, "wifis3a") == 0) {
		cmd_handle_wifis3a(0);
	} else if (strcmp(cmd, "wifis3a bank") == 0) {
		cmd_handle_wifis3a(1);
	} else if (strcmp(cmd, "wifis3b") == 0) {
		cmd_handle_wifis3b(0);
	} else if (strcmp(cmd, "wifis3b sid") == 0) {
		cmd_handle_wifis3b(1);
	} else if (strcmp(cmd, "wifis3b bank") == 0) {
		cmd_handle_wifis3b(2);
	} else if (strcmp(cmd, "wifis3b smr") == 0) {
		cmd_handle_wifis3b(3);
	} else if (strcmp(cmd, "wifis3b undo") == 0) {
		cmd_handle_wifis3b(9);
	} else if (strcmp(cmd, "wifis3c") == 0) {
		cmd_handle_wifis3cd(3, 0);
	} else if (strcmp(cmd, "wifis3c msi") == 0) {
		cmd_handle_wifis3cd(3, 1);
	} else if (strcmp(cmd, "wifis3c bm") == 0) {
		cmd_handle_wifis3cd(3, 2);
	} else if (strcmp(cmd, "wifis3c undo") == 0) {
		cmd_handle_wifis3cd(3, 9);
	} else if (strcmp(cmd, "wifis3d") == 0) {
		cmd_handle_wifis3cd(4, 0);
	} else if (strcmp(cmd, "wifis3d copy") == 0) {
		cmd_handle_wifis3cd(4, 1);
	} else if (strcmp(cmd, "wifis3d go") == 0) {
		cmd_handle_wifis3cd(4, 2);
	} else if (strcmp(cmd, "wifis4") == 0) {
		cmd_handle_wifis3cd(5, 0);
	} else if (strcmp(cmd, "wifis4 ctx") == 0) {
		cmd_handle_wifis3cd(5, 2);
	} else if (strcmp(cmd, "wifis4 m0") == 0) {
		cmd_handle_wifis3cd(5, 3);
	} else if (strcmp(cmd, "wifis4 copy") == 0) {
		cmd_handle_wifis3cd(5, 4);
	} else if (strcmp(cmd, "wifis4 go") == 0) {
		cmd_handle_wifis3cd(5, 5);
	} else if (strcmp(cmd, "wifis4 poll") == 0) {
		cmd_handle_wifis3cd(5, 6);
	} else if (strncmp(cmd, "fwput ", 6) == 0) {
		cmd_handle_fwput(cmd + 6);
	} else if (strcmp(cmd, "fwlist") == 0) {
		cmd_handle_fwlist();
	} else if (strcmp(cmd, "spen") == 0 || strncmp(cmd, "spen ", 5) == 0) {
		/* the S Pen digitizer: `spen on` starts reading it, `spen`, `spen raw` (bsd/dev/pong_spen.c, z100) */
		extern int pong_spen_usb(char *reply, size_t cap, const char *args);
		static char sp_reply[640];

		sp_reply[0] = '\0';
		(void)pong_spen_usb(sp_reply, sizeof(sp_reply), cmd + 4);
		send_str(sp_reply[0] ? sp_reply : "spen: no reply\n");
	} else if (strcmp(cmd, "pogo") == 0 || strncmp(cmd, "pogo ", 5) == 0) {
		/* the Book Cover Keyboard: `pogo on` starts reading it, `pogo` shows lines, handshake, frames, last keys,
		 * `pogo off` powers it off (bsd/dev/pong_pogo.c, z102) */
		extern int pong_pogo_usb(char *reply, size_t cap, const char *args);
		static char pg_reply[1000];

		pg_reply[0] = '\0';
		(void)pong_pogo_usb(pg_reply, sizeof(pg_reply), cmd + 4);
		send_str(pg_reply[0] ? pg_reply : "pogo: no reply\n");
	} else if (strcmp(cmd, "buzz") == 0 || strncmp(cmd, "buzz ", 5) == 0) {
		/* the vibration motor: `buzz N` pulses it N ms (10..1000), `buzz` reports (bsd/dev/pong_haptic.c, z103) */
		extern int pong_haptic_usb(char *reply, size_t cap, const char *args);
		static char hp_reply[200];

		hp_reply[0] = '\0';
		(void)pong_haptic_usb(hp_reply, sizeof(hp_reply), cmd + 4);
		send_str(hp_reply[0] ? hp_reply : "buzz: no reply\n");
	} else if (strcmp(cmd, "usbnet") == 0) {
		cmd_handle_usbnet();
	} else if (strcmp(cmd, "usbmux") == 0) {
		/* pclink: the USB mux function and its streams (work/pclink_scope/PLAN.md) */
		char reply[640];
		int n;

		if (mux_init_rc != 0) {
			send_str("usbmux: off (boot-arg pong_usb_mux=1, or 3 for VID 05AC PID 12AB)\n");
		} else {
			n = snprintf(reply, sizeof(reply), "usbmux: mode %u on %d act rx %d tx %d zlp %d | usb rx %u tx %u rx_err %u "
			    "xfer_fail %u ends %u ms_reqs %u | txfifo5 %08x\n", usb_mux, mux_on, mux_rx_active, mux_tx_active,
			    mux_zlp, mux_st.rx, mux_st.tx, mux_st.rx_err, mux_st.xfer_fail, mux_st.ends, mux_st.ms_reqs,
			    core_base ? core_r(0xC314) : 0);
			if (n > 0 && (size_t)n < sizeof(reply)) pong_usbmux_stat(reply + n, sizeof(reply) - (size_t)n);
			send_str(reply);
		}
	} else if (strcmp(cmd, "usbhost") == 0 || strncmp(cmd, "usbhost ", 8) == 0) {
		cmd_handle_usbhost(cmd + 7);
	} else if (strcmp(cmd, "usbrole") == 0 || strncmp(cmd, "usbrole ", 8) == 0) {
		cmd_handle_usbrole(cmd + 7);
	} else if (strcmp(cmd, "touch") == 0) {
		/* touch controller reads and move-report intervals since the last `touch` (bsd/dev/pong_fts.c, z158) */
		extern int pong_fts_status(char *out, size_t cap);
		char tc_reply[256];

		(void)pong_fts_status(tc_reply, sizeof(tc_reply));
		send_str(tc_reply);
	} else if (strcmp(cmd, "dpu") == 0) {
		/* the display controller, read only: clocks, CTL, mixers, pipes, INTF1/2 tear check, frames a second, flipping
		 * (iokit/Kernel/MiniIOMobileFramebuffer.cpp, z109) */
		extern int pong_dpu_usb(char *reply, size_t cap);
		static char dp_reply[4096];

		dp_reply[0] = '\0';
		(void)pong_dpu_usb(dp_reply, sizeof(dp_reply));
		send_str(dp_reply[0] ? dp_reply : "dpu: no reply\n");
	} else if (strcmp(cmd, "temp") == 0) {
		cmd_handle_temp();
	} else if (strcmp(cmd, "bl") == 0) {
		cmd_handle_bl("");
	} else if (strncmp(cmd, "bl ", 3) == 0) {
		cmd_handle_bl(cmd + 3);
	} else if (strcmp(cmd, "gpuprobe") == 0) {
		cmd_handle_gpuprobe(1);
	} else if (strcmp(cmd, "gpuprobe cx") == 0) {
		cmd_handle_gpuprobe(3);
	} else if (strcmp(cmd, "gpuprobe gmuclk") == 0) {
		cmd_handle_gpuprobe(6);
	} else if (strcmp(cmd, "gpuprobe gmu") == 0) {
		cmd_handle_gpuprobe(7);
	} else if (strcmp(cmd, "gpuprobe gmufw") == 0) {
		cmd_handle_gpuprobe(8);
	} else if (strcmp(cmd, "gpuprobe rsc") == 0) {
		cmd_handle_gpuprobe(9);
	} else if (strcmp(cmd, "gpuprobe gsmmu") == 0) {
		cmd_handle_gpuprobe(10);
	} else if (strcmp(cmd, "gpuprobe gmustart") == 0) {
		cmd_handle_gpuprobe(11);
	} else if (strcmp(cmd, "gpuprobe gxon") == 0) {
		char gx_reply[320];

		gx_reply[0] = '\0';
		(void)pong_gpu_gmu_gx(1, gx_reply, sizeof(gx_reply));
		send_str(gx_reply[0] ? gx_reply : "gxon: no reply\n");
	} else if (strcmp(cmd, "gpuprobe cpinit") == 0) {
		static char cp_reply[896];

		cp_reply[0] = '\0';
		(void)pong_gpu_cp_init(cp_reply, sizeof(cp_reply));
		send_str(cp_reply[0] ? cp_reply : "cpinit: no reply\n");
	} else if (strcmp(cmd, "gpuprobe cpzap") == 0) {
		static char zap_reply[640];

		zap_reply[0] = '\0';
		(void)pong_gpu_cp_zap(zap_reply, sizeof(zap_reply));
		send_str(zap_reply[0] ? zap_reply : "cpzap: no reply\n");
	} else if (strcmp(cmd, "gpuprobe gpustart") == 0) {
		static char gs_reply[1024];

		gs_reply[0] = '\0';
		(void)pong_t970_gpu_start(gs_reply, sizeof(gs_reply));
		send_str(gs_reply[0] ? gs_reply : "gpustart: no reply\n");
	} else if (strcmp(cmd, "gpudiag") == 0) {
		static char gd_reply[1700];

		(void)pong_gpu_diag_usb(gd_reply, sizeof(gd_reply));
		send_str(gd_reply);
	} else if (strncmp(cmd, "wifijoin", 8) == 0) {
		char wj_reply[260];

		(void)pong_wifi_join_usb(wj_reply, sizeof(wj_reply), cmd);
		send_str(wj_reply);
	} else if (strncmp(cmd, "keybag", 6) == 0) {
		static char kb_reply[640];

		kb_reply[0] = '\0';
		(void)pong_keybag_usb(kb_reply, sizeof(kb_reply), cmd);
		send_str(kb_reply[0] ? kb_reply : "keybag: no reply\n");
	} else if (strcmp(cmd, "iobusy") == 0) {
		static char ib_reply[1500];

		(void)pong_iobusy_usb(ib_reply, sizeof(ib_reply));
		send_str(ib_reply);
	} else if (strcmp(cmd, "metaldiag") == 0) {
		static char md_reply[700];

		md_reply[0] = '\0';
		(void)pong_metal_diag_usb(md_reply, sizeof(md_reply));
		send_str(md_reply[0] ? md_reply : "metaldiag: not linked\n");
	} else if (strncmp(cmd, "fsput ", 6) == 0 || strncmp(cmd, "fsmkdir ", 8) == 0 || strncmp(cmd, "fsstat ", 7) == 0 ||
	    strncmp(cmd, "fssum ", 6) == 0) {
		static char fs_reply[320];

		fs_reply[0] = '\0';
		(void)pong_fs_usb(fs_reply, sizeof(fs_reply), cmd);
		send_str(fs_reply[0] ? fs_reply : "fs: no reply\n");
	} else if (strcmp(cmd, "gpuauto") == 0 || strcmp(cmd, "gpusave") == 0) {
		static char ga_reply[1500];

		ga_reply[0] = '\0';
		(void)pong_gpu_tools_usb(ga_reply, sizeof(ga_reply), strcmp(cmd, "gpusave") == 0);
		send_str(ga_reply[0] ? ga_reply : "gpuauto: no reply\n");
	} else if (strcmp(cmd, "gpuprobe perf") == 0 || strncmp(cmd, "gpuprobe perf ", 14) == 0) {
		char perf_reply[200];
		const char *p = cmd + 13;

		perf_reply[0] = '\0';
		(void)pong_gpu_gmu_perf(*p ? (int)parse_uint(&p) : 0, perf_reply, sizeof(perf_reply));
		send_str(perf_reply);
	} else if (strcmp(cmd, "gpuprobe selftest") == 0) {
		static char st_reply[512];

		st_reply[0] = '\0';
		(void)pong_t970_gpu_selftest(st_reply, sizeof(st_reply));
		send_str(st_reply[0] ? st_reply : "selftest: no reply\n");
	} else if (strcmp(cmd, "slpi") == 0 || strncmp(cmd, "slpi ", 5) == 0) {
		/* the sensor DSP: survey, `slpi boot` (PAS 12, GLINK, QRTR), `slpi stat` (bsd/dev/pong_slpi.c, z97) */
		extern int pong_slpi_usb(char *reply, size_t cap, const char *args);
		static char sl_reply[1000];

		sl_reply[0] = '\0';
		(void)pong_slpi_usb(sl_reply, sizeof(sl_reply), cmd + 4);
		send_str(sl_reply[0] ? sl_reply : "slpi: no reply\n");
	} else if (strcmp(cmd, "adsp") == 0 || strncmp(cmd, "adsp ", 5) == 0) {
		/* the audio DSP: check, `adsp boot` (PAS 1, GLINK, apr_audio_svc), `adsp stat` (bsd/dev/pong_adsp.c, z99) */
		extern int pong_adsp_boot_usb(char *reply, size_t cap, const char *args);
		static char ad_reply[1000];

		ad_reply[0] = '\0';
		(void)pong_adsp_boot_usb(ad_reply, sizeof(ad_reply), cmd + 4);
		send_str(ad_reply[0] ? ad_reply : "adsp: no reply\n");
	} else if (strcmp(cmd, "adspup") == 0) {
		/* the audio DSP's shared memory, read only (bsd/dev/pong_adsp.c) */
		char adsp_reply[896];

		adsp_reply[0] = '\0';
		(void)pong_adsp_usb(adsp_reply, sizeof(adsp_reply), 0);
		send_str(adsp_reply[0] ? adsp_reply : "adspup: no reply\n");
	} else if (strcmp(cmd, "btup") == 0) {
		/* the Bluetooth UART's pins, clocks and SMMU stream, read only (bsd/dev/pong_bt.c) */
		char bt_reply[640];

		bt_reply[0] = '\0';
		(void)pong_bt_usb(bt_reply, sizeof(bt_reply), 0);
		send_str(bt_reply[0] ? bt_reply : "btup: no reply\n");
	} else if (strcmp(cmd, "bthci") == 0 || strncmp(cmd, "bthci ", 6) == 0) {
		/* Bluetooth step 1: power the BT side, HCI_Reset + Read_Local_Version from ROM at 115200, power off
		 * (bsd/dev/pong_bt.c, z98); `bthci N` stops after step N, `nocts` ignores CTS */
		extern int pong_bt_hci_usb(char *reply, size_t reply_cap, const char *args);
		static char bh_reply[700];

		bh_reply[0] = '\0';
		(void)pong_bt_hci_usb(bh_reply, sizeof(bh_reply), cmd + 5);
		send_str(bh_reply[0] ? bh_reply : "bthci: no reply\n");
	} else if (strcmp(cmd, "btfw") == 0 || strncmp(cmd, "btfw ", 5) == 0) {
		/* Bluetooth step 2: rampatch + NVM download on a thread, result in `btstat` (bsd/dev/pong_bt.c, z101) */
		extern int pong_bt_fw_usb(char *reply, size_t reply_cap, const char *args);
		char bf_reply[160];

		bf_reply[0] = '\0';
		(void)pong_bt_fw_usb(bf_reply, sizeof(bf_reply), cmd + 4);
		send_str(bf_reply[0] ? bf_reply : "btfw: no reply\n");
	} else if (strcmp(cmd, "btstat") == 0) {
		extern int pong_bt_stat_usb(char *reply, size_t reply_cap);
		static char bs_reply[1200];

		bs_reply[0] = '\0';
		(void)pong_bt_stat_usb(bs_reply, sizeof(bs_reply));
		send_str(bs_reply[0] ? bs_reply : "btstat: no reply\n");
	} else if (strcmp(cmd, "cam") == 0 || strncmp(cmd, "cam ", 4) == 0) {
		/* cameras K1: `cam id|stream|rx|frame|thumb|save`, `cam` = last result (bsd/dev/pong_camera.c) */
		extern int pong_camera_usb(char *reply, size_t cap, const char *args);
		static char cam_reply[1400];

		cam_reply[0] = '\0';
		(void)pong_camera_usb(cam_reply, sizeof(cam_reply), cmd + 3);
		send_str(cam_reply[0] ? cam_reply : "cam: no reply\n");
	} else if (strcmp(cmd, "gps") == 0 || strncmp(cmd, "gps ", 4) == 0) {
		/* GNSS G2: `gps on [baud]|off|baud|tx <hex>`, `gps` = state + last bytes (bsd/dev/pong_gps.c) */
		extern int pong_gps_usb(char *reply, size_t cap, const char *args);
		static char gps_reply[700];

		gps_reply[0] = '\0';
		(void)pong_gps_usb(gps_reply, sizeof(gps_reply), cmd + 3);
		send_str(gps_reply[0] ? gps_reply : "gps: no reply\n");
	} else if (strcmp(cmd, "wifistack") == 0 || strcmp(cmd, "wifistack nwifi") == 0 || strcmp(cmd, "wifistat") == 0 ||
	    strncmp(cmd, "wifilog", 7) == 0) {
		/* the ath11k stack's worker: start it once per boot, or say where it is (bsd/dev/pong_wifi_stack.c) */
		static char ws_reply[1000];

		ws_reply[0] = '\0';
		int ws_what = strcmp(cmd, "wifistack") == 0 ? 1 : strcmp(cmd, "wifistack nwifi") == 0 ? 3 : strcmp(cmd, "wifistat") == 0 ? 0 : 2;

		if (ws_what == 2 && cmd[7] == ' ') {
			/* `wifilog N`: from line N on */
			int from = 0;

			for (const char *d = cmd + 8; *d >= '0' && *d <= '9' && from < 100000000; d++) {
				from = from * 10 + (*d - '0');
			}
			ws_what = 1000 + from;
		}
		(void)pong_wifi_stack_usb(ws_reply, sizeof(ws_reply), ws_what);
		send_str(ws_reply[0] ? ws_reply : "wifistack: no reply\n");
	} else if (strcmp(cmd, "fwsave") == 0 || strcmp(cmd, "fwstat") == 0 || strncmp(cmd, "nettest", 7) == 0) {
		/* save the uploaded Wi-Fi firmware to the Data volume, say whether it was loaded at boot, or test the
		 * connection from the kernel (bsd/dev/pong_wifi_tools.c) */
		static char wt_reply[400];

		wt_reply[0] = '\0';
		if (strncmp(cmd, "nettest", 7) == 0) {
			(void)pong_wifi_tools_nettest(wt_reply, sizeof(wt_reply), cmd + 7);
		} else {
			(void)pong_wifi_tools_usb(wt_reply, sizeof(wt_reply), strcmp(cmd, "fwstat") == 0 ? 0 : 1);
		}
		send_str(wt_reply[0] ? wt_reply : "fwsave: no reply\n");
	} else if (strncmp(cmd, "fileraw ", 8) == 0) {
		/* the same files as raw bytes: one header line, then n bytes (pong_wifi_tools.c, z152) */
		static char fr_reply[200];
		const uint8_t *fr_data = NULL;
		uint32_t fr_len = 0;

		fr_reply[0] = '\0';
		(void)pong_wifi_tools_fileraw(fr_reply, sizeof(fr_reply), cmd + 8, &fr_data, &fr_len);
		send_str(fr_reply[0] ? fr_reply : "fileraw: no reply\n");
		if (fr_data && fr_len) {
			send_response(fr_data, fr_len);
		}
	} else if (strncmp(cmd, "fileget ", 8) == 0) {
		/* a file from the Photos folder in base64 pieces (bsd/dev/pong_wifi_tools.c) */
		static char fg_reply[1500];

		fg_reply[0] = '\0';
		(void)pong_wifi_tools_fileget(fg_reply, sizeof(fg_reply), cmd + 8);
		send_str(fg_reply[0] ? fg_reply : "fileget: no reply\n");
	} else if (strcmp(cmd, "exits") == 0 || strncmp(cmd, "exits ", 6) == 0 || strcmp(cmd, "ps") == 0 ||
	    strncmp(cmd, "ps ", 3) == 0 || strncmp(cmd, "filels ", 7) == 0) {
		/* why processes ended, which run, and the crash report folder (bsd/dev/pong_wifi_tools.c) */
		static char pd_reply[1200];

		pd_reply[0] = '\0';
		(void)pong_proc_diag_usb(pd_reply, sizeof(pd_reply), cmd);
		send_str(pd_reply[0] ? pd_reply : "procdiag: no reply\n");
	} else if (strncmp(cmd, "surfstat", 8) == 0 || strncmp(cmd, "surflog", 7) == 0 || strncmp(cmd, "surftrace ", 10) == 0) {
		/* the surfaces other processes draw into for the window server (iokit/Kernel/MiniIOSurface.cpp) */
		static char sf_reply[1400];

		sf_reply[0] = '\0';
		(void)pong_surf_usb(sf_reply, sizeof(sf_reply), cmd);
		send_str(sf_reply[0] ? sf_reply : "surf: no reply\n");
	} else if (strcmp(cmd, "bareaccel") == 0) {
		/* an IOAcceleratorES with no Metal plugin: CoreAnimation stops waiting 30 s for one and draws in software */
		char reply[64];

		snprintf(reply, sizeof(reply), "bareaccel: %d\n", pong_publish_bare_accelerator());
		send_str(reply);
	} else if (strncmp(cmd, "stackshot", 9) == 0 || strncmp(cmd, "stackget ", 9) == 0) {
		/* the kernel's stackshot of one process, read in base64 pieces (pong_wifi_tools.c) */
		static char ss_reply[1500];

		ss_reply[0] = '\0';
		(void)pong_stackshot_usb(ss_reply, sizeof(ss_reply), cmd);
		send_str(ss_reply[0] ? ss_reply : "stackshot: no reply\n");
	} else if (strncmp(cmd, "launchpolicy", 12) == 0) {
		/* launchd overrides: daemons that cannot work here are disabled from the next boot (pong_wifi_tools.c) */
		static char lp_reply[200];

		lp_reply[0] = '\0';
		(void)pong_launch_policy_usb(lp_reply, sizeof(lp_reply), cmd + 12);
		send_str(lp_reply[0] ? lp_reply : "launchpolicy: no reply\n");
	} else if (strncmp(cmd, "tgprefer ", 9) == 0) {
		cmd_handle_tgprefer(cmd + 9);
	} else {
		send_str("ERROR: unknown command. Available: ping, status, log, reboot, reboot-recovery, screenshot, tap, swipe, threads, cpus, prefer, top, tgprefer, ipis, gic, gicr, gicw, rdr, rdw, ipimode, wifiup, wifidown, wifimhi, wifis3a, wifis3b, wifis3c, wifis3d, wifis4, adspup, btup, bthci, btfw, btstat, fwput, fwlist, temp, bl, gpuprobe, tick, idletick, timeripi, ipitrace\n");
	}
}

/* Feed Incoming Bulk OUT Characters into Line Buffer */
static void
feed_input(const uint8_t *data, unsigned len)
{
	if (pong_boot_rx_active()) {
		/* boot image bytes (bootput), copied out of the device buffer in packet-sized pieces */
		static char boot_reply[128];
		uint8_t piece[512];

		for (unsigned at = 0; at < len; ) {
			unsigned n = len - at < sizeof(piece) ? len - at : (unsigned)sizeof(piece);

			copy_from_device(piece, (const volatile uint8_t *)(data + at), n);
			at += n;
			if (pong_boot_feed(piece, n, boot_reply, sizeof(boot_reply))) {
				send_str(boot_reply);
				break;
			}
		}
		return;
	}
	if (fwput_rx_active) {
		fwput_feed(data, len);     /* firmware bytes, not a command line */
		return;
	}
	for (unsigned i = 0; i < len; i++) {
		char c = (char)data[i];
		if (c == '\r' || c == '\n') {
			if (cmd_len > 0) {
				while (cmd_len > 0 && (cmd_buf[cmd_len - 1] == ' ' || cmd_buf[cmd_len - 1] == '\t')) {
					cmd_len--;
				}
				cmd_buf[cmd_len] = '\0';
				if (cmd_len > 0) {
					if (diag_rx_line_count < 8) {
						pmsg_log("[PONG_USB] rx_line #%u: '%s'\n", ++diag_rx_line_count, cmd_buf);
					}
					diag_command_count++;
					dispatch_command(cmd_buf);
				}
				cmd_len = 0;
			}
		} else if (cmd_len + 1 < sizeof(cmd_buf)) {
			cmd_buf[cmd_len++] = c;
		} else {
			cmd_len = 0; /* Overflow: discard */
		}
	}
}

/* EP0 Setup Packet Dispatch */
static void
handle_setup(void)
{
	__asm__ volatile("dsb sy" ::: "memory");
	volatile const uint8_t *setup_pkt = (volatile const uint8_t *)(dma_wcomb + OFF_EP_DATA);
	uint8_t type = setup_pkt[0];
	uint8_t req = setup_pkt[1];
	uint16_t val = (uint16_t)setup_pkt[2] | ((uint16_t)setup_pkt[3] << 8);
	uint16_t idx = (uint16_t)setup_pkt[4] | ((uint16_t)setup_pkt[5] << 8);
	uint16_t len = (uint16_t)setup_pkt[6] | ((uint16_t)setup_pkt[7] << 8);

	if (diag_setup_count < 8) {
		pmsg_log("[PONG_USB] setup #%u: %02x %02x v=%04x i=%04x l=%u\n",
		    ++diag_setup_count, type, req, val, idx, len);
	}

	ctl_control_bytes = len;
	ctl_status_dep = (type & 0x80) ? 0 : 1;
	ctl_req_type = type;
	ctl_req_cmd = req;
	uint8_t *out = (uint8_t *)(dma_wcomb + OFF_EP_DATA + 0x100);
	unsigned resp_len = 0;

	if ((type & 0x60) == 0 && req == 6 && (type & 0x80)) {
		/* GET_DESCRIPTOR */
		switch (val >> 8) {
		case 1: /* Device */
			device_descriptor(out);
			resp_len = sizeof(dev_desc);
			break;
		case 2: /* Configuration */
			resp_len = config_descriptor(out);
			break;
		case 3: /* String */
			resp_len = string_descriptor(val & 0xff, out);
			break;
		case 6: { /* Device Qualifier */
			uint8_t d[18];
			device_descriptor(d);
			uint8_t q[10] = {10, 6, 0x00, 0x02, d[4], d[5], d[6], 64, 1, 0};
			memcpy(out, q, 10);
			resp_len = 10;
			break;
		}
		default:
			stall_control();
			return;
		}
	} else if (type == 0 && req == 5 && !len && val < 128) {
		/* SET_ADDRESS */
		core_w(DWC3_DCFG, (core_r(DWC3_DCFG) & ~(127u << 3)) | ((uint32_t)val << 3));
		status_stage(1);
		return;
	} else if (type == 0 && req == 9 && !len && val <= 1) {
		/* SET_CONFIGURATION */
		if (ctl_configured && val == 1) {
			status_stage(1);
			return;
		}
		ctl_configured = (val != 0);
		ncm_stop();
		mux_stop();
		if (ctl_configured) {
			if (!ep_config(2, 2, ctl_packet_size) ||
			    !ep_config(3, 2, ctl_packet_size) ||
			    !ep_config(5, 3, 16) ||
			    (usb_ncm && !ep_config(EP_NCM_INT, 3, 16)) ||
			    !mux_start()) {
				stall_control();
				return;
			}
			core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) | (1u << 2) | (1u << 3) | (1u << 5) |
			    (usb_ncm ? (1u << EP_NCM_INT) : 0));
			pmsg_log("[PONG_USB] configured: speed=%s packet=%u\n",
			    (ctl_packet_size == 512) ? "HS" : "FS", ctl_packet_size);
			if (!ctl_rx_active) {
				ctl_rx_active = ep_transfer(2, OFF_RX_TRB, OFF_RX_DATA, ctl_packet_size, DWC3_TRBCTL_NORMAL);
			}
			send_serial_state();
		} else {
			ctl_dtr = false;
			ctl_rts = false;
		}
		status_stage(1);
		return;
	} else if (type == 0x02 && req == 1 && !len) {
		/* CLEAR_FEATURE (ENDPOINT_HALT) */
		unsigned ep = ((idx & 15) << 1) | ((idx >> 7) & 1);
		if (ep == 2 || ep == 3 || ep == 5 || (usb_ncm && ep >= EP_NCM_INT && ep <= EP_NCM_IN) ||
		    (mux_init_rc == 0 && (ep == EP_MUX_OUT || ep == EP_MUX_IN))) {
			ep_cmd(ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0);
		}
		status_stage(1);
		return;
	} else if (type == 0x80 && req == 0 && len == 2) {
		/* GET_STATUS (DEVICE) */
		out[0] = 1; out[1] = 0; /* Self-powered */
		resp_len = 2;
	} else if (type == 0x81 && req == 0 && len == 2) {
		/* GET_STATUS (INTERFACE) */
		out[0] = 0; out[1] = 0;
		resp_len = 2;
	} else if (type == 0x82 && req == 0 && len == 2) {
		/* GET_STATUS (ENDPOINT) */
		out[0] = 0; out[1] = 0;
		resp_len = 2;
	} else if (usb_mux && (type == 0xc0 || type == 0xc1) && req == MS_VENDOR_CODE) {
		/* Microsoft OS 1.0: Windows binds WinUSB to the mux interface */
		resp_len = mux_ms_descriptor(idx, out);
		if (!resp_len) {
			stall_control();
			return;
		}
	} else if ((usb_mux & 2) && type == 0xc0 && req == 0x45 && len) {
		/* macOS's Apple-device configuration query (Pong services139): one configuration, which is current */
		out[0] = 1; out[1] = 1; out[2] = 1; out[3] = 0;
		resp_len = 4;
	} else if (usb_ncm && (type & 0x7f) == 0x21 && (idx & 0xff) == 2) {
		/* CDC-NCM class request to its communication interface */
		int r = ncm_class_request(type, req, val, len, out, &resp_len);
		if (r < 0) {
			stall_control();
			return;
		}
		if (r == 2) {
			control_data(0, len);
			return;
		}
		if (r == 0) {
			status_stage(1);
			return;
		}
	} else if (type == 0xa1 && req == 0x21 && len == 7) {
		/* CDC: GET_LINE_CODING */
		memcpy(out, ctl_line_coding, 7);
		resp_len = 7;
		if (diag_cdc_get_line_coding < 5) {
			pmsg_log("[PONG_USB] cdc: GET_LINE_CODING #%u\n", ++diag_cdc_get_line_coding);
		}
	} else if (type == 0x21 && req == 0x20 && len == 7) {
		/* CDC: SET_LINE_CODING */
		control_data(0, 7);
		return;
	} else if (type == 0x21 && req == 0x22 && !len) {
		/* CDC: SET_CONTROL_LINE_STATE */
		ctl_dtr = (val & 1) != 0;
		ctl_rts = (val & 2) != 0;
		cmd_len = 0;
		if (diag_cdc_set_ctrl_line < 5) {
			pmsg_log("[PONG_USB] cdc: SET_CONTROL_LINE_STATE #%u (dtr=%u rts=%u)\n",
			    ++diag_cdc_set_ctrl_line, ctl_dtr, ctl_rts);
		}
		status_stage(1);
		if (ctl_configured && !ctl_rx_active) {
			ctl_rx_active = ep_transfer(2, OFF_RX_TRB, OFF_RX_DATA, ctl_packet_size, DWC3_TRBCTL_NORMAL);
		}
		send_serial_state();
		return;
	} else if (type == 0x21 && req == 0x23 && !len) {
		/* CDC: SEND_BREAK */
		if (diag_cdc_send_break < 5) {
			pmsg_log("[PONG_USB] cdc: SEND_BREAK #%u (dur=%ums)\n", ++diag_cdc_send_break, val);
		}
		status_stage(1);
		return;
	} else if (type == 0x21 && req == 0x02 && len == 2) {
		/* CDC: SET_COMM_FEATURE */
		control_data(0, 2);
		return;
	} else if (type == 0xa1 && req == 0x03 && len == 2) {
		/* CDC: GET_COMM_FEATURE */
		out[0] = 0; out[1] = 0;
		resp_len = 2;
	} else if (type == 0x21 && req == 0x04 && !len) {
		/* CDC: CLEAR_COMM_FEATURE */
		status_stage(1);
		return;
	} else if (type == 0x01 && req == 0x0b && !len) {
		/* Standard: SET_INTERFACE (the NCM data interface 3 switches its bulk endpoints on alternate 1) */
		if (usb_ncm && (idx & 0xff) == 3) {
			if (val > 1) {
				stall_control();
				return;
			}
			ncm_set_alt(val);
		}
		status_stage(1);
		return;
	} else if (type == 0x81 && req == 0x0a && len == 1) {
		/* Standard: GET_INTERFACE */
		out[0] = (usb_ncm && (idx & 0xff) == 3) ? (uint8_t)ncm_alt : 0;
		resp_len = 1;
	} else {
		if (diag_cdc_other < 5) {
			pmsg_log("[PONG_USB] cdc/req: stall type=0x%02x req=0x%02x v=0x%04x i=0x%04x l=%u (#%u)\n",
			    type, req, val, idx, len, ++diag_cdc_other);
		}
		stall_control();
		return;
	}

	if (resp_len > len) resp_len = len;
	if (len > 0) control_data(1, resp_len);
	else status_stage(ctl_status_dep);
}

/* Endpoint Event Handler */
static void
handle_ep_event(uint32_t event)
{
	unsigned ep = (event >> 1) & 31;
	unsigned kind = (event >> 6) & 15;
	unsigned status = (event >> 12) & 15;

	if (ep <= 1 && diag_ep0_evt_count < 16) {
		pmsg_log("[PONG_USB] ep0_evt #%u: ep=%u kind=%u status=%u stage=%u\n",
		    ++diag_ep0_evt_count, ep, kind, status, ctl_stage);
	}

	if (usb_ncm && ep >= EP_NCM_INT && ep <= EP_NCM_IN) {
		ncm_ep_event(ep, kind, status);
		return;
	}
	if (mux_init_rc == 0 && (ep == EP_MUX_OUT || ep == EP_MUX_IN)) {
		mux_ep_event(ep, kind, status);
		return;
	}
	if (ep >= 2) {
		if (kind == DWC3_DEPEVT_XFERCOMPLETE) {
			if (ep == 3) {
				ctl_tx_active = false;
			}
			if (ep == 2 && ctl_rx_active) {
				__asm__ volatile("dsb sy" ::: "memory");
				uint32_t residual = *(volatile uint32_t *)(dma_wcomb + OFF_RX_TRB + 8) & 0xffffff;
				if (!(status & 1) && residual <= ctl_packet_size) {
					unsigned rcvd = ctl_packet_size - residual;
					if (rcvd > 0) {
						feed_input((const uint8_t *)(dma_wcomb + OFF_RX_DATA), rcvd);
					}
				}
				ctl_rx_active = false;
				if (ctl_configured) {
					ctl_rx_active = ep_transfer(2, OFF_RX_TRB, OFF_RX_DATA, ctl_packet_size, DWC3_TRBCTL_NORMAL);
				}
			}
		}
		return;
	}

	/* Control EP0/EP1 */
	if (kind == DWC3_DEPEVT_XFERNOTREADY) {
		unsigned phase = (status & 3);
		if (phase == DWC3_DEPEVT_STATUS_CONTROL_STATUS) {
			if (ctl_stage != 3) {
				status_stage(ep);
			}
			return;
		}
		return;
	}
	if (kind != DWC3_DEPEVT_XFERCOMPLETE) return;

	if (ctl_stage == 0) {
		handle_setup();
		return;
	}
	if (ctl_stage == 1) {
		if (ctl_status_dep == 1) {
			/* Control OUT data phase finished */
			__asm__ volatile("dsb sy" ::: "memory");
			if (usb_ncm && ctl_req_type == 0x21 && ctl_req_cmd == 0x86) {
				/* NCM SET_NTB_INPUT_SIZE: the largest NTB the host takes, kept within our 16 KiB buffer */
				volatile const uint8_t *d = (volatile const uint8_t *)(dma_wcomb + OFF_EP_DATA + 0x100);
				uint32_t want = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
				ncm_in_max = (want >= 2048 && want <= NCM_NTB_MAX) ? want : NCM_NTB_MAX;
				pmsg_log("[PONG_USB] ncm: host NTB input size %u -> %u\n", want, ncm_in_max);
			} else if (ctl_req_cmd == 0x20) {
				/* SET_LINE_CODING: latch 7-byte line coding */
				memcpy(ctl_line_coding, (const void *)(dma_wcomb + OFF_EP_DATA + 0x100), 7);
				if (diag_cdc_set_line_coding < 5) {
					uint32_t baud = (uint32_t)ctl_line_coding[0] | ((uint32_t)ctl_line_coding[1] << 8) |
					                ((uint32_t)ctl_line_coding[2] << 16) | ((uint32_t)ctl_line_coding[3] << 24);
					pmsg_log("[PONG_USB] cdc: SET_LINE_CODING #%u (baud=%u fmt=%u parity=%u data=%u)\n",
					    ++diag_cdc_set_line_coding, baud, ctl_line_coding[4], ctl_line_coding[5], ctl_line_coding[6]);
				}
			}
			status_stage(1);
		} else {
			/* Control IN data phase finished: prepare for host's OUT status */
			status_stage(0);
		}
		return;
	}
	if (ctl_stage == 3) {
		arm_setup();
		return;
	}
}

/* Event Ring Processing */
static void
process_events(void)
{
	for (unsigned budget = 0; budget < 1024; budget++) {
	__asm__ volatile("dsb sy" ::: "memory");
	/* GEVNTCOUNT bits 15:2 are byte count; bits 1:0 are reserved.
	 * Re-read it for every event: handlers send responses and poll again, so
	 * events get consumed underneath this loop and a cached count over-acks. */
	unsigned count = core_r(DWC3_GEVNTCOUNT(0)) & 0xfffcu;
	if (count == 0) return;
	if ((count & 3u) || count > 4096u) {
		if (diag_event_overflow < 8) {
			pmsg_log("[PONG_USB] ring resync #%u count=%u lpos=%u\n", ++diag_event_overflow, count, ctl_event_offset);
		}
		core_w(DWC3_GEVNTCOUNT(0), count);
		ctl_event_offset = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		if (ctl_configured) ctl_rx_active = ep_transfer(2, OFF_RX_TRB, OFF_RX_DATA, ctl_packet_size, DWC3_TRBCTL_NORMAL);
		if (ctl_stage != 0) arm_setup();
		return;
	}
	__asm__ volatile("dmb oshld" ::: "memory");
		uint32_t event = *(volatile uint32_t *)(dma_wcomb + OFF_EVT_RING + ctl_event_offset);
		ctl_event_offset = (ctl_event_offset + 4) % 4096;
		diag_event_count++;
		/* Acknowledge before dispatch: handlers can synchronously poll again. */
		core_w(DWC3_GEVNTCOUNT(0), 4);
		if (!(event & 1)) {
			handle_ep_event(event);
		} else {
			unsigned dev_evt = (event >> 8) & 15;
			switch (dev_evt) {
			case 0: /* Disconnect */
				ncm_stop();
				mux_stop();
				ctl_configured = false;
				ctl_dtr = false;
				ctl_rts = false;
				if (diag_dev_evt_count < 6) {
					pmsg_log("[PONG_USB] usb_disconnect\n");
					diag_dev_evt_count++;
				}
				break;
			case 1: /* USB Reset */
				if (diag_dev_evt_count < 6) {
					pmsg_log("[PONG_USB] usb_reset (#%u)\n", diag_dev_evt_count + 1);
					diag_dev_evt_count++;
				}
				core_w(DWC3_DCFG, core_r(DWC3_DCFG) & ~(127u << 3));
				ncm_stop();
				mux_stop();
				reset_endpoints();
				break;
			case 2: { /* Connection speed done */
				uint32_t spd = DWC3_DSTS_CONNECTSPD(core_r(DWC3_DSTS));
				ctl_packet_size = (spd == 0) ? 512 : 64;
				cfg_bulk_packet(cfg_desc, sizeof(cfg_desc), ctl_packet_size);
				cfg_bulk_packet(cfg_ncm, sizeof(cfg_ncm), ctl_packet_size);

				/* Restore GCTL (RAMCLKSEL=0 bus clock, PRTCAPDIR=device, DSBLCLKGTNG) */
				uint32_t gctl = core_r(DWC3_GCTL);
				core_w(DWC3_GCTL, (gctl & ~(3u << 12)) | (2u << 12) | DWC3_GCTL_DSBLCLKGTNG);

				/* Reconfigure EP0 with confirmed 64-byte max packet size */
				ep_config(0, 0, 64);
				ep_config(1, 0, 64);
				core_w(DWC3_DALEPENA, core_r(DWC3_DALEPENA) | 3);
				arm_setup();

				if (diag_conndone_count < 5) {
					pmsg_log("[PONG_USB] connect_done #%u: spd=%u (%s) ep0=64 bulk=%u\n",
					    ++diag_conndone_count, spd, (spd == 0) ? "HS" : "FS", ctl_packet_size);
				}
				break;
			}
			default:
				break;
			}
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
	if ((diag_event_count & 0x3ffu) == 0) {
		pmsg_log("[PONG_USB] summary events=%u overflow=%u commands=%u\n", diag_event_count, diag_event_overflow, diag_command_count);
	}
}

/* Steps 12-19 of the bring-up: the CDC-ACM device from a halted controller. Also run after a USB host session (z109). */
static void
device_start(void)
{
	pmsg_log("[PONG_USB] step 12: writing GUSB2PHYCFG0 (clearing SUSPHY/ENBLSLPM)...\n");
	core_w(DWC3_GUSB2PHYCFG(0), core_r(DWC3_GUSB2PHYCFG(0)) & ~(DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM));

	pmsg_log("[PONG_USB] step 13: writing DCFG (device speed=high/full)...\n");
	core_w(DWC3_DCFG, (core_r(DWC3_DCFG) & ~7u) | 0);

	pmsg_log("[PONG_USB] step 14: setting event ring (phys=0x%llx, size=4096)...\n", (uint64_t)dma_phys);
	core_w(DWC3_GEVNTADRLO(0), (uint32_t)dma_phys);
	core_w(DWC3_GEVNTADRHI(0), (uint32_t)(dma_phys >> 32));
	core_w(DWC3_GEVNTSIZ(0), 4096u | (1u << 31));
	core_w(DWC3_GEVNTCOUNT(0), 0);
	ctl_event_offset = 0;

	pmsg_log("[PONG_USB] step 15: writing GCTL (PRTCAPDIR=device, DSBLCLKGTNG)...\n");
	core_w(DWC3_GCTL, (core_r(DWC3_GCTL) & ~(3u << 12)) | (2u << 12) | DWC3_GCTL_DSBLCLKGTNG);

	pmsg_log("[PONG_USB] step 16: calling reset_endpoints (DEPSTARTCFG/SETEPCONFIG)...\n");
	reset_endpoints();

	pmsg_log("[PONG_USB] step 17: writing DEVTEN=0x0f...\n");
	core_w(DWC3_DEVTEN, 0x0f);

	pmsg_log("[PONG_USB] step 18: applying QSCRATCH VBUS override...\n");
	qs_w(0x30, qs_r(0x30) | (1u << 24));
	qs_w(0x10, qs_r(0x10) | (1u << 20) | (1u << 28));
	pmsg_log("[PONG_USB] qscratch: override latched (0x10=0x%08x 0x30=0x%08x)\n",
	    qs_r(0x10), qs_r(0x30));

	pmsg_log("[PONG_USB] step 19: starting controller (DCTL | RUN_STOP)...\n");
	core_w(DWC3_DCTL, core_r(DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
}

/* Steps 8-10: halt the device controller and mask its events. */
static void
device_stop(void)
{
	core_w(DWC3_DCTL, core_r(DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
	for (unsigned i = 0; i < 25000; i++) {
		if (core_r(DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) break;
		spin_us(10);
	}
	core_w(DWC3_DEVTEN, 0);
	core_w(DWC3_DALEPENA, 0);
}

/*
 * usbhost (z109, boot-arg pong_usb_host bit 0; device-untested): `usbhost on N` gives the controller to USB host mode
 * for N seconds (default 120, at most 300) after this reply; pong_usbhost.c says what it does. The CDC-ACM device is
 * off meanwhile: unplug the PC, plug the OTG adapter and the device, plug the PC back afterwards and `usbhost` shows
 * the report (also in ramoops as [usbhost] lines). pong_usb_host bit 1 skips the GCTL core soft reset around the role
 * change, bit 2 never boosts VBUS (a device with its own power).
 */
int pong_usbhost_session(vm_offset_t core, vm_offset_t qscratch, unsigned seconds, unsigned flags, char *reply, size_t cap);
static unsigned usbhost_flags, usbhost_pending;
static char usbhost_report[720];

static void
cmd_handle_usbhost(const char *args)
{
	const char *p;
	char reply[220];

	PE_parse_boot_argn("pong_usb_host", &usbhost_flags, sizeof(usbhost_flags));
	if (!(usbhost_flags & 1)) {
		send_str("usbhost: off (boot-arg pong_usb_host=1 turns it on)\n");
		return;
	}
	if (strncmp(args, " on", 3) != 0) {
		send_str(usbhost_report[0] ? usbhost_report : "usbhost: no session yet\n");
		return;
	}
	p = args + 3;
	usbhost_pending = parse_uint(&p);
	if (!usbhost_pending) usbhost_pending = 120;
	if (usbhost_pending > 300) usbhost_pending = 300;
	snprintf(reply, sizeof(reply), "usbhost: device off for %u s now: unplug the PC, plug the OTG adapter + device; "
	    "afterwards plug the PC back and send `usbhost`\n", usbhost_pending);
	send_str(reply);
}

static void
usbhost_run_pending(void)
{
	unsigned seconds = usbhost_pending;

	usbhost_pending = 0;
	pmsg_log("[PONG_USB] usbhost session %u s\n", seconds);
	ncm_stop();
	device_stop();
	(void)pong_usbhost_session(core_base, qscratch_base, seconds, usbhost_flags, usbhost_report, sizeof(usbhost_report));
	core_w(DWC3_GEVNTCOUNT(0), core_r(DWC3_GEVNTCOUNT(0)) & 0xfffcu);   /* ack leftovers; step 14 resets the ring */
	device_start();
	pmsg_log("[PONG_USB] usbhost back in device mode\n");
}

/* Deferred USB Control Thread */
static void
pong_usb_ctl_thread(void *param, __unused wait_result_t result)
{
	uint32_t delay_sec = (uint32_t)(uintptr_t)param;
	if (delay_sec > 0) {
		pmsg_log("[PONG_USB] delaying USB init by %u sec...\n", delay_sec);
		printf("Pong USB: delaying init by %u sec\n", delay_sec);
		for (uint32_t s = 0; s < delay_sec; s++) {
			delay_for_interval(1, NSEC_PER_SEC);
		}
	}

	pmsg_log("[PONG_USB] step 1: checking GCC clocks and GDSC...\n");
	if (!pong_usb_check_clocks_and_power()) {
		pmsg_log("[PONG_USB] fail: clock/power check failed; aborting\n");
		thread_terminate(current_thread());
		return;
	}

	pmsg_log("[PONG_USB] step 2: mapping TLMM North 0x%lx...\n", (unsigned long)TLMM_NORTH_PHYS);
	tlmm_base = ml_io_map(TLMM_NORTH_PHYS, TLMM_SIZE);
	if (!tlmm_base) {
		pmsg_log("[PONG_USB] fail: ml_io_map(TLMM_NORTH)\n");
		thread_terminate(current_thread());
		return;
	}
	cfg_sda = rd(GPIO_CFG(tlmm_base, PIN_SDA)) & ~(CFG_FUNCTION | CFG_OUTPUT_ENABLE);
	cfg_scl = rd(GPIO_CFG(tlmm_base, PIN_SCL)) & ~(CFG_FUNCTION | CFG_OUTPUT_ENABLE);
	wr(GPIO_CFG(tlmm_base, PIN_SDA), cfg_sda);
	wr(GPIO_CFG(tlmm_base, PIN_SCL), cfg_scl);
	spin_us(100);

	pmsg_log("[PONG_USB] step 2b: routing MAX77705 MUIC...\n");
	if (pong_muic_route()) {
		pmsg_log("[PONG_USB] muic: i2c slave 0x25 route ok\n");
	} else {
		pmsg_log("[PONG_USB] muic: warning route no ack\n");
	}

	pmsg_log("[PONG_USB] step 3: checking Apps SMMU 0x%lx (read-only)...\n", (unsigned long)APPS_SMMU_PHYS);
	smmu_base = ml_io_map(APPS_SMMU_PHYS, APPS_SMMU_SIZE);
	if (smmu_base) {
		pong_smmu_check_sid0_bypass(smmu_base);
	}

	PE_parse_boot_argn("pong_usb_ncm", &usb_ncm, sizeof(usb_ncm));
	usb_ncm &= 1;
	if (usb_ncm) usb_dma_bytes = USB_DMA_NCM_BYTES;
	PE_parse_boot_argn("pong_usb_mux", &usb_mux, sizeof(usb_mux));
	usb_mux = (usb_mux & 1) ? (usb_mux & 3) : 0;
	if (usb_mux) usb_dma_bytes = USB_DMA_MUX_BYTES;
	pmsg_log("[PONG_USB] step 4: allocating DMA contiguous buffer (%u KiB, ncm %u)...\n", usb_dma_bytes / 1024, usb_ncm);
	dma_phys = 0;
	dma_virt = IOMallocContiguous(usb_dma_bytes, 4096, &dma_phys);
	if (!dma_virt || !dma_phys) {
		pmsg_log("[PONG_USB] fail: IOMallocContiguous 32K\n");
		thread_terminate(current_thread());
		return;
	}
	dma_wcomb = ml_io_map_wcomb((vm_offset_t)dma_phys, usb_dma_bytes);
	if (!dma_wcomb) {
		pmsg_log("[PONG_USB] fail: ml_io_map_wcomb DMA\n");
		thread_terminate(current_thread());
		return;
	}
	memset((void *)dma_wcomb, 0, usb_dma_bytes);
	__asm__ volatile("dsb sy" ::: "memory");
	pmsg_log("[PONG_USB] dma: allocated phys=0x%llx\n", (uint64_t)dma_phys);

	pmsg_log("[PONG_USB] step 5: mapping DWC3 core 0x%lx and QSCRATCH 0x%lx...\n",
	    (unsigned long)DWC3_CORE_PHYS, (unsigned long)QSCRATCH_PHYS);
	core_base = ml_io_map(DWC3_CORE_PHYS, DWC3_CORE_SIZE);
	qscratch_base = ml_io_map(QSCRATCH_PHYS, QSCRATCH_SIZE);
	if (!core_base || !qscratch_base) {
		pmsg_log("[PONG_USB] fail: ml_io_map core/qscratch\n");
		thread_terminate(current_thread());
		return;
	}

	pmsg_log("[PONG_USB] step 6: reading DWC3 core ID...\n");
	uint32_t gsnpsid = core_r(DWC3_GSNPSID);
	pmsg_log("[PONG_USB] dwc3: core id=0x%08x\n", gsnpsid);
	uint32_t id = gsnpsid & 0xffff0000;
	if (id != 0x55330000 && id != 0x55340000 && id != 0x33310000) {
		pmsg_log("[PONG_USB] fail: unexpected core id 0x%08x\n", gsnpsid);
		thread_terminate(current_thread());
		return;
	}

	pmsg_log("[PONG_USB] step 7: reading GCTL, DCTL, DSTS...\n");
	uint32_t gctl = core_r(DWC3_GCTL);
	uint32_t dctl = core_r(DWC3_DCTL);
	uint32_t dsts = core_r(DWC3_DSTS);
	pmsg_log("[PONG_USB] dwc3: initial GCTL=0x%08x DCTL=0x%08x DSTS=0x%08x\n", gctl, dctl, dsts);

	pmsg_log("[PONG_USB] step 8: stopping controller (DCTL & ~RUN_STOP)...\n");
	core_w(DWC3_DCTL, dctl & ~DWC3_DCTL_RUN_STOP);

	pmsg_log("[PONG_USB] step 9: polling DSTS.DEVCTRLHLT...\n");
	for (unsigned i = 0; i < 25000; i++) {
		if (core_r(DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) break;
		spin_us(10);
	}
	pmsg_log("[PONG_USB] dwc3: halt poll done (DSTS=0x%08x)\n", core_r(DWC3_DSTS));

	pmsg_log("[PONG_USB] step 10: clearing DEVTEN and DALEPENA...\n");
	core_w(DWC3_DEVTEN, 0);
	core_w(DWC3_DALEPENA, 0);

	/* Soft reset is SKIPPED to preserve UEFI PHY clocks and state */
	pmsg_log("[PONG_USB] step 11: skipping CSFTRST (preserving UEFI PHY/core state)\n");

	if (usb_ncm) {
		int rc = pong_usbnet_attach();
		pmsg_log("[PONG_USB] ncm: en1 attach %d (0 = ok); composite device PID 316e\n", rc);
	}
	if (usb_mux) {
		mux_init_rc = pong_usbmux_init();
		if (mux_init_rc != 0) usb_mux = 0;     /* no buffers: the device stays as without the argument */
		pmsg_log("[PONG_USB] mux: init %d, mode %u\n", mux_init_rc, usb_mux);
	}

	device_start();

	pmsg_log("[PONG_USB] step 20: ready: listening on CDC-ACM\n");
	printf("Pong USB: ready, listening on CDC-ACM\n");

	while (1) {
		process_events();
		if (usbhost_pending) {
			usbhost_run_pending();
		}
		fwput_check_timeout();
		ncm_pump_tx();
		if (mux_init_rc == 0) {
			if (pong_usbmux_poll()) ncm_activity++;
			mux_pump_tx();
		}
		{
			static char boot_timeout_reply[96];

			if (pong_boot_check_timeout(boot_timeout_reply, sizeof(boot_timeout_reply))) {
				send_str(boot_timeout_reply);
			}
		}
		if (ctl_configured && !ctl_rx_active) {
			ctl_rx_active = ep_transfer(2, OFF_RX_TRB, OFF_RX_DATA, ctl_packet_size, DWC3_TRBCTL_NORMAL);
		}
		{
			/* NCM traffic: poll every 100 us until 50 ms pass without an NCM event, then back to 2 ms */
			static unsigned seen, quiet;

			if (ncm_activity != seen) {
				seen = ncm_activity;
				quiet = 0;
			}
			/* a boot image upload (bootput / bootpatch) takes one 512-byte packet per pass: 2 ms passes cap it at ~220 KB/s */
			/* no host and no controller event for 2 s (unplugged): 20 ms passes, the first event of a plug-in brings
			 * back 2 ms (power analysis 11-17: 500 wake-ups a second for an empty socket) */
			static unsigned events_seen, idle_passes;

			if (diag_event_count != events_seen || ctl_configured) {
				events_seen = diag_event_count;
				idle_passes = 0;
			} else if (idle_passes < 1000) {
				idle_passes++;
			}
			if (((ncm_alt == 1 || mux_on) && quiet < 500) || pong_boot_rx_active()) {
				quiet++;
				delay_for_interval(100, NSEC_PER_USEC);
			} else {
				delay_for_interval(idle_passes >= 1000 ? 20 : 2, NSEC_PER_MSEC);
			}
		}
	}
}

/*
 * IPIs are switched on only here, after the root volume is mounted (bsd_init calls pong_ipi_late_init).
 * ArmCpu reads its IPI boot arguments after the cores have started, so until now every IPI was pended on an
 * SPI nobody set up and never arrived. With IPIs live from the start the three SHNGROOT APFS containers open
 * in parallel and the root volume never appears (11-10, images half14s and half14k; reason unknown), so the
 * late switch is deliberate until that is understood.
 *   armcpu-ipi-late=N   N seconds after this point (default 1; 0 = never, the kernel behaves as before)
 *   pong_prefer_late=C  once IPIs are on, every thread group prefers cluster C (as the USB command `prefer C`).
 *                       Not before: threads queued for an idle Gold core would wait for an IPI that never comes.
 */
extern void armcpu_ipi_enable(void);
static uint32_t pong_ipi_late_seconds = 1;
static int pong_prefer_late = 1;          /* Gold; every image since half22 passed 1 (another value turns it off) */

static void
pong_ipi_late_thread(__unused void *param, __unused wait_result_t wr)
{
	delay_for_interval(pong_ipi_late_seconds, NSEC_PER_SEC);
	armcpu_ipi_enable();
	if (pong_prefer_late >= 0 && pong_prefer_late <= 2) {
		pong_prefer_cluster = pong_prefer_late;
	}
	pmsg_log("[PONG_IPI] on after %u s (SGI), prefer=%d\n", pong_ipi_late_seconds, pong_prefer_cluster);
	printf("Pong IPI: on after %u s (SGI), prefer=%d\n", pong_ipi_late_seconds, pong_prefer_cluster);
	thread_terminate(current_thread());
}

void pong_ipi_late_init(void);
void
pong_ipi_late_init(void)
{
	thread_t th = THREAD_NULL;

	(void)PE_parse_boot_argn("armcpu-ipi-late", &pong_ipi_late_seconds, sizeof(pong_ipi_late_seconds));
	(void)PE_parse_boot_argn("pong_prefer_late", &pong_prefer_late, sizeof(pong_prefer_late));
	if (pong_ipi_late_seconds == 0 || pong_ipi_late_seconds > 600) {
		pmsg_log("[PONG_IPI] off (armcpu-ipi-late=%u)\n", pong_ipi_late_seconds);
		return;
	}
	if (kernel_thread_start(pong_ipi_late_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		pmsg_log("[PONG_IPI] fail: kernel_thread_start\n");
	}
}

/* Public Initialization Routine (Called from bsd_init) */
void
pong_usb_ctl_init(void)
{
	uint32_t enabled = 0;

	pong_wifi_tools_init();         /* independent of the USB channel: off only with pong_wifi_auto=0 */
	{
		extern void pong_bt_init(void);

		pong_bt_init();             /* the Bluetooth UART.SK worker: only with boot argument pong_bt bit 0 (pong_bt.c) */
	}
	{
		extern void pong_gps_init(void);

		pong_gps_init();            /* GNSS UART: nothing unless boot argument pong_gps=<baud> (pong_gps.c) */
	}
	{
		extern void pong_adsp_init(void);

		pong_adsp_init();       /* sound: nothing unless t970-audio or pong_adsp_auto=1 (bsd/dev/pong_adsp.c) */
	}
	if (!PE_parse_boot_argn("pong_usb_ctl", &enabled, sizeof(enabled)) || enabled != 1) {
		return;
	}
	ctl_enabled = true;

	uint32_t delay_sec = 45;
	PE_parse_boot_argn("pong_usb_delay", &delay_sec, sizeof(delay_sec));

	pmsg_log("[PONG_USB] init: queued SM-T970 USB CDC-ACM control channel (delay=%u sec)\n", delay_sec);
	printf("Pong USB: queued CDC-ACM control channel init (delay=%u sec)\n", delay_sec);

	thread_t th = THREAD_NULL;
	if (kernel_thread_start(pong_usb_ctl_thread, (void *)(uintptr_t)delay_sec, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	} else {
		pmsg_log("[PONG_USB] fail: kernel_thread_start\n");
		printf("Pong USB: fail: kernel_thread_start\n");
	}
}
