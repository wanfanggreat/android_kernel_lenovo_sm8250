/*
 * linux/sound/cs35l41.h -- Platform data for CS35L41
 *
 * Copyright (c) 2018 Cirrus Logic Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef __CS35L41_H
#define __CS35L41_H

#include <linux/workqueue.h>

#define CS35L41_CTRL_CACHE_SIZE 14

struct classh_cfg {
	bool classh_bst_override;
	bool classh_algo_enable;
	int classh_bst_max_limit;
	int classh_mem_depth;
	int classh_release_rate;
	int classh_headroom;
	int classh_wk_fet_delay;
	int classh_wk_fet_thld;
};

struct irq_cfg {
	bool is_present;
	bool irq_pol_inv;
	bool irq_out_en;
	int irq_src_sel;
};

struct cs35l41_platform_data {
	bool sclk_frc;
	bool lrclk_frc;
	bool right_channel;
	bool amp_gain_zc;
	bool ng_enable;
	bool runtime_channel_switch;
	bool disable_wake_ctrl;
	bool tuning_has_prefix;
	bool fwname_use_revid;
	bool hibernate_enable;
	int bst_ind;
	int bst_vctrl;
	int bst_ipk;
	int bst_cap;
	int temp_warn_thld;
	int ng_pcm_thld;
	int ng_delay;
	int dout_hiz;
	struct irq_cfg irq_config1;
	struct irq_cfg irq_config2;
	struct classh_cfg classh_config;
	int mnSpkType;
	struct device_node *spk_id_gpio_p;
};

struct cs35l41_private {
	struct wm_adsp dsp; /* needs to be first member */
	struct snd_soc_codec *codec;
	struct cs35l41_platform_data pdata;
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[2];
	int num_supplies;
	int irq;
	int clksrc;
	int extclk_freq;
	int extclk_cfg;
	int sclk;
	bool reload_tuning;
	bool dspa_mode;
	bool i2s_mode;
	bool swire_mode;
	bool halo_booted;
	bool pcm_source_dsp;
	/* Hibernate state (stock hibernate_work/exit_hibernate). */
	int hibernate_state;
	bool hibernate_force_wake;
	struct delayed_work hibernate_work;
	struct workqueue_struct *hibernate_wq;
	struct mutex hb_lock;
	unsigned int ctl_cache[CS35L41_CTRL_CACHE_SIZE];
	/* Last CSPL mailbox status read (0..3, -1 = unknown). */
	int cspl_sts_last;
	/*
	 * Stream/clock parameters cached by hw_params/set_dai_fmt/
	 * set_sysclk so cs35l41_restore() can re-apply them after a
	 * reset or hibernate exit (stock reset_cache).  -1 = unset.
	 */
	struct {
		bool extclk_cfg;
		int asp_width;
		int asp_wl;
		int asp_fmt;
		int lrclk_fmt;
		int sclk_fmt;
		int slave_mode;
		int fs_cfg;
	} reset_cache;
	/* Amp fault accounting for the read-only status controls. */
	unsigned int fault_count;
	unsigned int fault_last_mask;
	unsigned int fault_last_code;
	struct work_struct restart_work;
	bool bus_spi;
	bool fast_switch_en;
	bool amp_enable;
	/* GPIO for /RST */
	struct gpio_desc *reset_gpio;
	//int reset_gpio;
	/* Run-time mixer */
	unsigned int fast_switch_file_idx;
	struct soc_enum fast_switch_enum;
	const char **fast_switch_names;
	struct mutex rate_lock;
	/* DSP1 power-cycle counter (POST_PMU count) for mailbox
	 * diagnostics; incremented in cs35l41_dsp_load_ev. */
	unsigned int dsp_power_cycle;
	/* R4.5 H2 debug switch: RESUME ACK budget in ms (5 or 20,
	 * default 5); only cold-start RESUME may use 20. */
	unsigned int dsp_resume_ack_ms;
	/* R4.10-P3 startup_mode: 0 = stock (cold RESUME in the same
	 * DSP1 POST_PMU, default), 1 = defer cold RESUME to the next
	 * stream start, 2 = PAUSE-first on cold (PROTOCOL-
	 * UNCONFIRMED for Lenovo CSPL firmware, see cs35l41.c).
	 * Set via the "DSP Debug Startup Mode" kcontrol. */
	unsigned int dsp_startup_mode;
	/* R4.10-P3: a cold load completed under mode 1/2 and the
	 * playback-stage RESUME is still owed on a later stream
	 * start.  Per cs35l41_private (= per amp/chip instance).
	 * Cleared by a successful RESUME/REINIT send, a mode
	 * change, amp reset, hibernate entry, a fresh cold load,
	 * or the full PRE_PMD teardown; survives a warm
	 * Main AMP POST_PMD (PAUSE) by design. */
	bool cold_pending_resume;
	/* R4.12-P4 startup_order: 0 = auto/natural (default,
	 * inline stock load path), 1 = SPK1->2->3->4,
	 * 2 = SPK4->3->2->1, 3 = SPK2->4->1->3.  Set via the
	 * "DSP Debug Startup Order" kcontrol.  The sequencer
	 * state itself is shared across the four instances
	 * (file-static in cs35l41.c); these per-instance fields
	 * are that instance's ticket.  order_slot is 0..3 for
	 * SPK1..SPK4 from the DT reg (0x40..0x43 on this
	 * platform), -1 = unknown (sequencer bypassed).
	 * order_state/order_gen/order_work_active/
	 * order_deferred_again/order_worker_task and the
	 * widget/kcontrol snapshot are guarded by the
	 * sequencer mutex in cs35l41.c. */
	unsigned int dsp_startup_order;
	int order_slot;
	unsigned int order_gen;
	int order_state;
	bool order_work_active;
	bool order_deferred_again;
	bool order_gone;
	struct task_struct *order_worker_task;
	struct work_struct order_work;
	struct snd_soc_dapm_widget *order_widget;
	struct snd_kcontrol *order_kcontrol;
};

int cs35l41_probe(struct cs35l41_private *cs35l41,
		  struct cs35l41_platform_data *pdata);
void cs35l41_reset_unregister(struct cs35l41_private *cs35l41);
int spk_id_get(struct device_node *np);
#endif /* __CS35L41_H */
