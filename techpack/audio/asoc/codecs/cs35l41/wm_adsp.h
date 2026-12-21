/*
 * wm_adsp.h  --  Wolfson ADSP support
 *
 * Copyright 2012 Wolfson Microelectronics plc
 *
 * Author: Mark Brown <broonie@opensource.wolfsonmicro.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __WM_ADSP_H
#define __WM_ADSP_H

#include <linux/ktime.h>
#include <linux/workqueue.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/compress_driver.h>

#include "wmfw.h"

/* Return values for wm_adsp_compr_handle_irq */
#define WM_ADSP_COMPR_OK 0
#define WM_ADSP_COMPR_VOICE_TRIGGER 1

#define WM_ADSP2_REGION_0 BIT(0)
#define WM_ADSP2_REGION_1 BIT(1)
#define WM_ADSP2_REGION_2 BIT(2)
#define WM_ADSP2_REGION_3 BIT(3)
#define WM_ADSP2_REGION_4 BIT(4)
#define WM_ADSP2_REGION_5 BIT(5)
#define WM_ADSP2_REGION_6 BIT(6)
#define WM_ADSP2_REGION_7 BIT(7)
#define WM_ADSP2_REGION_8 BIT(8)
#define WM_ADSP2_REGION_9 BIT(9)
#define WM_ADSP2_REGION_1_9                                                    \
	(WM_ADSP2_REGION_1 | WM_ADSP2_REGION_2 | WM_ADSP2_REGION_3 |           \
	 WM_ADSP2_REGION_4 | WM_ADSP2_REGION_5 | WM_ADSP2_REGION_6 |           \
	 WM_ADSP2_REGION_7 | WM_ADSP2_REGION_8 | WM_ADSP2_REGION_9)
#define WM_ADSP2_REGION_ALL (WM_ADSP2_REGION_0 | WM_ADSP2_REGION_1_9)

struct wm_adsp_region {
	int type;
	unsigned int base;
};

struct wm_adsp_alg_region {
	struct list_head list;
	unsigned int alg;
	int type;
	unsigned int base;
};

struct wm_adsp_compr;
struct wm_adsp_compr_buf;

struct wm_adsp_buffer_region_def {
	unsigned int mem_type;
	unsigned int base_offset;
	unsigned int size_offset;
};

struct wm_adsp_fw_caps {
	u32 id;
	struct snd_codec_desc desc;
	int num_regions;
	struct wm_adsp_buffer_region_def *region_defs;
};

struct wm_adsp_fw_defs {
	const char *file;
	const char *binfile;
	bool fullname;
	int compr_direction;
	int num_caps;
	struct wm_adsp_fw_caps *caps;
	bool voice_trigger;
};

/* R4.6 state_poll diagnostics, R4.10-P1 early anchoring: event
 * samples (pre/post CORE_EN, pre/post RESUME) are captured
 * synchronously in the load path and RESUME-offset samples are
 * taken by the delayed worker anchored to the actual RESUME
 * command timestamp (not to load_ev entry, so an inserted
 * HALO ready-wait between CORE_EN and RESUME shifts the offsets
 * with the RESUME itself).  All samples are cached and summarised
 * once at the end of the window (or on cancel).  All reads are
 * read-only; the IRQ1_STATUS2 ACK sticky is never cleared and no
 * mailbox ACK is consumed by the poller.
 * Per-sample registers: HALO_STATE, HALO_HEARTBEAT (virt2_read),
 * CSPL_STATE, CSPL_ERRORNO, CSPL_MBOX_STS (=DSP_MBOX_2, 0x13004),
 * IRQ1_STATUS2, PWR_CTRL1 GLOBAL_EN bit, PLL_CLK_CTRL and
 * CLOCK_DETECT_1, each with its own return code. */
#define WM_ADSP_STATE_POLL_MAX_SAMPLES 64
#define WM_ADSP_STATE_POLL_INTERVAL_MS 5
#define WM_ADSP_STATE_POLL_WINDOW_MS 250
/* RESUME-relative worker offsets (ms); see wm_adsp.c.  Together
 * with the 4 synchronous event anchors this bounds a cycle at
 * ~15 samples. */
#define WM_ADSP_STATE_POLL_NRESUME_OFFSETS 11
/* R4.11-P4 runtime extension: after the unchanged early window,
 * the same worker keeps sampling into a per-amp ring while the
 * DSP/stream is active.  Runtime-1 covers 300ms..3s at 50ms
 * cadence, runtime-2 covers 3s..30s at 500ms cadence (last
 * nominal sample at 29500ms).  The per-amp stagger slot derived
 * from the I2C address spreads the four amps' bursts inside
 * each cadence window. */
#define WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE 64
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE1_START_MS 300
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE1_END_MS 3000
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE1_STEP_MS 50
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE1_STAGGER_MS 12
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE2_START_MS 3000
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE2_END_MS 30000
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE2_STEP_MS 500
#define WM_ADSP_STATE_POLL_RUNTIME_PHASE2_STAGGER_MS 125
/* R4.11-P4 first-ERROR snapshot window (ring entries). */
#define WM_ADSP_STATE_POLL_SNAPSHOT_PRE_SAMPLES 12
#define WM_ADSP_STATE_POLL_SNAPSHOT_POST_SAMPLES 5

struct wm_adsp_state_poll_sample {
	ktime_t ts;		/* actual sample-start time */
	ktime_t sched_ts;	/* scheduled time (offset samples) */
	int sched_offset_ms;	/* -1 = event anchor, >=0 = resume+Ns */
	char anchor[24];
	int state;
	int errorno;
	/* CSPL_MBOX_STS register value (DSP_MBOX_2, 0x13004). */
	unsigned int sts;
	unsigned int irq1_status2;
	unsigned int global_en;
	int state_ret;
	int errorno_ret;
	int sts_ret;
	int irq_ret;
	int pwr_ret;
	/* R4.7 virt2_read per-sample firmware-liveness reads
	 * (HALO_HEARTBEAT / HALO_STATE coeff controls); untouched
	 * (zero) unless virt2_read is on. */
	int halo_heartbeat;
	int halo_state;
	int halo_heartbeat_ret;
	int halo_state_ret;
	/* R4.10-P1 per-sample PLL_CLK_CTRL / CLOCK_DETECT_1. */
	unsigned int pll_clk_ctrl;
	int pll_ret;
	unsigned int clock_detect1;
	int clock_detect1_ret;
	/* R4.10-P1 async late-ACK observation: filled only on the
	 * first sample of a cycle that sees IRQ1_STATUS2 bit21 with
	 * virt2_read on (-ENODATA on every other sample).  Pure
	 * reads of DSP_VIRT2_MBOX_1 (0x13040) and DSP_MBOX_1
	 * (0x13000); never writes/clears any STATUS register. */
	unsigned int virt2_mbox1;
	unsigned int dsp_mbox1;
	int virt2_mbox1_ret;
	int dsp_mbox1_ret;
	/* R4.11-P4 runtime-ring fields (runtime samples only; the
	 * early window never reads these and they stay zero /
	 * -ENODATA there).  seq is the monotonic per-cycle runtime
	 * ring sequence (ring_pos = seq % RING_SIZE). */
	unsigned long long seq;
	int cal_set_status;
	int cal_set_status_ret;
	int cspl_temperature;
	int cspl_temperature_ret;
	/* BDLOG_VMON_LOW_FLAG coeff (the vmon_low source already
	 * used by cs35l41_diag_vpbr in cs35l41.c). */
	int vmon_low;
	int vmon_low_ret;
	unsigned int vpbr_status;
	int vpbr_status_ret;
	unsigned int irq1_status1;
	int irq1_status1_ret;
	unsigned int dsp_wdt_status;
	int dsp_wdt_ret;
};

struct wm_adsp {
	const char *part;
	const char *name;
	const char *fwf_name;
	int rev;
	int num;
	int type;
	bool ao_dsp;
	const char *suffix;
	struct device *dev;
	struct regmap *regmap;
	struct snd_soc_component *component;

	struct wm_adsp_ops *ops;

	unsigned int base;
	int cal_z;
	int ambient;
	int cal_status;
	int cal_chksum;
	/*
	 * One-time staging flags: set only when the matching legacy
	 * "DSP Set ..." control was explicitly written, and cleared
	 * by wm_halo_apply_calibration() after a successful push
	 * (kept on failure so the next power-up retries).  They must
	 * never push zero-initialised (or any seeded default) values
	 * to the DSP: per-speaker factory calibration arrives through
	 * the coeff controls (stock HAL) and firmware defaults
	 * otherwise.
	 */
	bool cal_z_valid;
	bool ambient_valid;
	bool cal_status_valid;
	bool cal_chksum_valid;
	/* Set once any staged calibration value has been pushed. */
	bool cal_pushed;
	/* R4.5 H1 debug switch: 1 = legacy rate prewrite (default),
	 * 0 = skip RX/TX rate prewrite in wm_halo_event. */
	bool rate_prewrite;
	/* R4.6 debug switch: 1 = pre-RESUME DSP_VIRT1_MBOX_8 write in
	 * cs35l41_dsp_load_ev (default, R4.5 behaviour), 0 = skip it
	 * (stock writes that mailbox only after the handshake). */
	bool w1_prewrite;
	/* R4.6 debug switch: 1 = send one stock-style CSPL_MBOX_CMD_NONE
	 * handshake when cs35l41_cspl_wait_ready times out with a pure
	 * timeout (no bus error during the waits); 0 = R4.5 (send
	 * nothing, return the error). */
	bool none_handshake;
	/* R4.6 debug switch: 1 = fast-switch Enable edge downloads only
	 * while dsp.running (default, R4.5/LOS24 behaviour); 0 = stock
	 * (no running gate, download on the 0->1 edge even before
	 * running, provided the firmware coeff controls exist). */
	bool fs_running_gate;
	/* R4.6 diagnostics switch, R4.9 default ON: 1 = run the
	 * post-RESUME state poll described above (auto-capture on
	 * the first boot with no userspace push); 0 = poll off. */
	bool state_poll;
	/* R4.12-P5 diagnostics switch, default ON: 1 = enter the
	 * runtime phase after the early window (runtime active iff
	 * state_poll == 1 && this == 1, i.e. "DSP Debug Runtime
	 * Poll"); 0 = early window only, exactly as pre-R4.11.
	 * Enables A/B diagnosis of runtime-sampler interference. */
	bool state_poll_runtime_poll;
	/* R4.7 alignment switch: 1 = skip the legacy IRQ DC branch
	 * actions for IRQ1_STATUS2 bit21 in cs35l41_irq (no
	 * IRQ1_MASK2 write, no bit21 clear, no "DC current detected"
	 * log; stock has no DC branch); 0 (default) = R4.6 behaviour. */
	bool dc_fix;
	/* R4.7 alignment switch, R4.8 build-default semantics:
	 * 1 = include PLL_FORCE_EN (bit16) in the
	 * component_set_sysclk PLL_CLK_CTRL writes; 0 = set_sysclk
	 * never writes bit16.  Initial value is taken from the
	 * build config CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT
	 * (default y) in wm_halo_init(), and the probe/set_pdata
	 * write is gated by that same build config -- so with a
	 * default-y build bit16 is set from probe onward (R4.6
	 * timing, incl. before a preload RESUME), while a
	 * default-n build never writes bit16 at probe.  The
	 * read-only "DSP Debug Pll Force Build" kcontrol exports
	 * the build value. */
	bool pll_force;
	/* R4.10 P4: true once "DSP Debug Pll Force" has been
	 * pushed; effective force = pll_force if pushed, else
	 * the build default above.  See cs35l41_pll_force_apply()
	 * in cs35l41.c. */
	bool pll_force_pushed;
	/* R4.7 diagnostics switch, R4.9 default ON: 1 = enable the
	 * VIRT2 payload read at ACK in cs35l41_set_csplmboxcmd, the
	 * async first-bit21 VIRT2 observation and the extra HALO
	 * liveness reads in the state poll; 0 = no extra reads. */
	bool virt2_read;
	/* R4.10-P2 ready_mode: 1 = poll HALO_STATE==RUN (2) for up to
	 * 15ms after CORE_EN and before RESUME; 0 (default) = R4.9
	 * behaviour, no extra reads.  Controlled via DSP Debug
	 * Ready Mode.
	 */
	bool ready_mode;
	/* R4.7 safety gate, R4.8 completeness + final hardening:
	 * 1 (default, gate CLOSED) = hold both hardware mute fields
	 * muted whenever the amp PCM source is DSP -- enforced in
	 * cs35l41_digital_mute, MainAMP POST_PMU, the Digital PCM
	 * Volume put, the hibernate-exit restore tail and the
	 * amp-reset regcache sync scrub (cs35l41.c mute-gate
	 * helpers).  ASP source is never gated.  In this build the
	 * gate is permanently closed: the "DSP Debug Mute Gate"
	 * kcontrol put rejects 0 with -EPERM (logged once via
	 * mute_gate_release_logged), writing 1 is idempotent, and
	 * the field can never become false, so readback is always
	 * 1 and no userspace path can open the gate. */
	bool mute_gate;
	/* Set while the gate is actively blocking an unmute, so the
	 * block is logged once per transition into blocked state. */
	bool mute_gate_blocked;
	/* Set after the first rejected gate-open (0) write, so the
	 * "release disabled" warning is logged only once. */
	bool mute_gate_release_logged;
	bool state_poll_work_init;
	bool state_poll_active;
	bool state_poll_summary_done;
	/* R4.10-P1: buffer begun for a cycle (synchronous event
	 * anchors may be appended) before the worker is scheduled
	 * by wm_adsp_state_poll_start(). */
	bool state_poll_early;
	unsigned int state_poll_next_offset;
	struct delayed_work state_poll_work;
	unsigned int state_poll_nsamples;
	unsigned int state_poll_cycle;
	int state_poll_extclk_freq;
	ktime_t state_poll_start_ts;
	ktime_t state_poll_core_en_ts;
	ktime_t state_poll_resume_cmd_ts;
	ktime_t state_poll_ack_start_ts;
	ktime_t state_poll_ack_end_ts;
	struct wm_adsp_state_poll_sample
		state_poll_samples[WM_ADSP_STATE_POLL_MAX_SAMPLES];
	/* R4.11-P4 runtime extension state (same worker/lifecycle
	 * as the early window; reset by begin/start, flushed by
	 * cancel exactly like the early summary). */
	bool state_poll_runtime_started;
	bool state_poll_runtime_done;
	bool state_poll_snapshot_done;
	bool state_poll_error_pending;
	unsigned int state_poll_runtime_phase;	/* 1 or 2, 0 = none */
	int state_poll_runtime_next_ms;	/* next nominal offset */
	unsigned int state_poll_runtime_stagger_slot;	/* 0..3 */
	unsigned long long state_poll_runtime_total;	/* taken */
	unsigned long long state_poll_runtime_skipped;	/* missed */
	unsigned long long state_poll_error_seq;
	unsigned int state_poll_error_post_count;
	int state_poll_prev_state;
	bool state_poll_prev_state_valid;
	/* R4.12-P5: CORE_EN sequence rank for this cycle (module-
	 * static counter in wm_adsp.c incremented at the HALO_CORE_EN
	 * write in wm_halo_event(); 0 = no CORE_EN this cycle, e.g.
	 * a warm retained cycle).  Reset by state_poll_begin(), which
	 * runs before wm_halo_event() in the load path. */
	unsigned long long state_poll_core_en_seq;
	/* R4.12-P5: first ERROR was detected in the early window
	 * (state_poll_error_early_idx indexes state_poll_samples[]);
	 * the snapshot then prints early pre/error entries plus any
	 * runtime post entries collected after the transition. */
	bool state_poll_error_is_early;
	unsigned int state_poll_error_early_idx;
	/* R4.12-P5: how the early window handed over to runtime
	 * (last_offset / safety_bound / buffer_full / none), printed
	 * in the CSPLRT/CSPLSNAP headers. */
	char state_poll_early_exit[24];
	struct wm_adsp_state_poll_sample
		state_poll_runtime[WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE];
	int block_bypass;
	unsigned int base_sysinfo;
	unsigned int sysclk_reg;
	unsigned int sysclk_mask;
	unsigned int sysclk_shift;

	struct list_head alg_regions;

	unsigned int fw_id;
	unsigned int fw_id_version;
	unsigned int fw_vendor_id;

	const struct wm_adsp_region *mem;
	int num_mems;

	int fw;
	int fw_ver;

	bool no_preloader;
	bool preloaded;
	bool booted;
	bool running;

	int num_firmwares;
	struct wm_adsp_fw_defs *firmwares;
	struct snd_kcontrol_new fw_ctrl;
	struct soc_enum fw_enum;
	struct list_head ctl_list;

	struct work_struct boot_work;

	struct wm_adsp_compr *compr;
	struct wm_adsp_compr_buf *buffer;

	struct mutex pwr_lock;

	unsigned int lock_regions;
	bool unlock_all;

	unsigned int n_rx_channels;
	unsigned int n_tx_channels;
	unsigned int chip_revid;

	struct mutex *rate_lock;
	u8 *rx_rate_cache;
	u8 *tx_rate_cache;

#ifdef CONFIG_DEBUG_FS
	struct dentry *debugfs_root;
	char *wmfw_file_name;
	char *bin_file_name;
#endif
};

#define WM_ADSP1(wname, num)                                                   \
	SND_SOC_DAPM_PGA_E(wname, SND_SOC_NOPM, num, 0, NULL, 0,               \
			   wm_adsp1_event,                                     \
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD)

#define WM_ADSP2_PRELOAD_SWITCH(wname, num)                                    \
	SOC_SINGLE_EXT(wname " Preload Switch", SND_SOC_NOPM, num, 1, 0,       \
		       wm_adsp2_preloader_get, wm_adsp2_preloader_put)

#define WM_ADSP2(wname, num, event_fn)                                         \
	SND_SOC_DAPM_SPK(wname " Preload", NULL),                              \
		{ .id = snd_soc_dapm_supply,                                   \
		  .name = wname " Preloader",                                  \
		  .reg = SND_SOC_NOPM,                                         \
		  .shift = num,                                                \
		  .event = event_fn,                                           \
		  .event_flags = SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD,  \
		  .subseq = 100,                                               \
		  /* Ensure we run after SYSCLK supply widget */ },            \
	{                                                                      \
		.id = snd_soc_dapm_out_drv, .name = wname,                     \
		.reg = SND_SOC_NOPM, .shift = num, .event = wm_adsp2_event,    \
		.event_flags = SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD    \
	}

#define WM_HALO(wname, num, event_fn)                                          \
	SND_SOC_DAPM_SPK(wname " Preload", NULL),                              \
		{ .id = snd_soc_dapm_supply,                                   \
		  .name = wname " Preloader",                                  \
		  .reg = SND_SOC_NOPM,                                         \
		  .shift = num,                                                \
		  .event = event_fn,                                           \
		  .event_flags = SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD,  \
		  .subseq = 100,                                               \
		  /* Ensure we run after SYSCLK supply widget */ },            \
	{                                                                      \
		.id = snd_soc_dapm_out_drv, .name = wname,                     \
		.reg = SND_SOC_NOPM, .shift = num, .event = wm_halo_event,     \
		.event_flags = SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD    \
	}

extern const struct snd_kcontrol_new wm_adsp_fw_controls[];

int wm_adsp1_init(struct wm_adsp *dsp);
int wm_adsp2_init(struct wm_adsp *dsp);
void wm_adsp2_remove(struct wm_adsp *dsp);
int wm_adsp2_component_probe(struct wm_adsp *dsp,
			     struct snd_soc_component *component);
int wm_adsp2_component_remove(struct wm_adsp *dsp,
			      struct snd_soc_component *component);
void wm_adsp_queue_boot_work(struct wm_adsp *dsp);
int wm_vpu_setup_algs(struct wm_adsp *vpu);
int wm_vpu_init(struct wm_adsp *vpu);
int wm_halo_init(struct wm_adsp *dsp, struct mutex *rate_lock);
int wm_adsp1_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		   int event);

int wm_adsp2_early_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event,
			 unsigned int freq);

int wm_adsp2_lock(struct wm_adsp *adsp, unsigned int regions);
irqreturn_t wm_adsp2_bus_error(struct wm_adsp *adsp);
irqreturn_t wm_halo_bus_error(struct wm_adsp *dsp);

int wm_adsp2_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		   int event);

int wm_halo_early_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event);
int wm_halo_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		  int event);

int wm_adsp2_preloader_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol);
int wm_adsp2_preloader_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol);
int wm_adsp_fw_get(struct snd_kcontrol *kcontrol,
		   struct snd_ctl_elem_value *ucontrol);
int wm_adsp_fw_put(struct snd_kcontrol *kcontrol,
		   struct snd_ctl_elem_value *ucontrol);

int wm_adsp_compr_open(struct wm_adsp *dsp, struct snd_compr_stream *stream);
int wm_adsp_compr_free(struct snd_compr_stream *stream);
int wm_adsp_compr_set_params(struct snd_compr_stream *stream,
			     struct snd_compr_params *params);
int wm_adsp_compr_get_caps(struct snd_compr_stream *stream,
			   struct snd_compr_caps *caps);
int wm_adsp_compr_trigger(struct snd_compr_stream *stream, int cmd);
int wm_adsp_compr_handle_irq(struct wm_adsp *dsp);
int wm_adsp_compr_pointer(struct snd_compr_stream *stream,
			  struct snd_compr_tstamp *tstamp);
int wm_adsp_compr_copy(struct snd_compr_stream *stream, char __user *buf,
		       size_t count);
int wm_adsp_write_ctl(struct wm_adsp *dsp, const char *name, const void *buf,
		      size_t len);
int wm_adsp_read_ctl(struct wm_adsp *dsp, const char *name, void *buf,
		     size_t len);
void wm_adsp_state_poll_begin(struct wm_adsp *dsp, unsigned int cycle);
void wm_adsp_state_poll_capture(struct wm_adsp *dsp, const char *anchor);
void wm_adsp_state_poll_start(struct wm_adsp *dsp, unsigned int cycle,
			      int extclk_freq);
void wm_adsp_state_poll_cancel(struct wm_adsp *dsp);

#endif
