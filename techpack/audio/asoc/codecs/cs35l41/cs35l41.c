/*
 * cs35l41.c -- CS35l41 ALSA SoC audio driver
 *
 * Copyright 2018 Cirrus Logic, Inc.
 *
 * Author:	David Rhodes	<david.rhodes@cirrus.com>
 *		Brian Austin	<brian.austin@cirrus.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 */
#define DEBUG
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/version.h>
#include <linux/kernel.h>
#include <linux/kconfig.h>
#include <linux/limits.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/regmap.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <linux/gpio.h>
#include <sound/initval.h>
#include <sound/tlv.h>
#include <linux/of_irq.h>
#include <linux/completion.h>
#include <linux/spi/spi.h>
#include <linux/err.h>
#include <linux/firmware.h>

#include "wm_adsp.h"
#include "cs35l41.h"
#include <sound/cs35l41.h>
static const char *const cs35l41_supplies[] = {
	"VA",
	"VP",
};

struct cs35l41_pll_sysclk_config {
	int freq;
	int clk_cfg;
};

static const struct cs35l41_pll_sysclk_config cs35l41_pll_sysclk[] = {
	{ 32768, 0x00 },    { 8000, 0x01 },	{ 11025, 0x02 },
	{ 12000, 0x03 },    { 16000, 0x04 },	{ 22050, 0x05 },
	{ 24000, 0x06 },    { 32000, 0x07 },	{ 44100, 0x08 },
	{ 48000, 0x09 },    { 88200, 0x0A },	{ 96000, 0x0B },
	{ 128000, 0x0C },   { 176400, 0x0D },	{ 192000, 0x0E },
	{ 256000, 0x0F },   { 352800, 0x10 },	{ 384000, 0x11 },
	{ 512000, 0x12 },   { 705600, 0x13 },	{ 750000, 0x14 },
	{ 768000, 0x15 },   { 1000000, 0x16 },	{ 1024000, 0x17 },
	{ 1200000, 0x18 },  { 1411200, 0x19 },	{ 1500000, 0x1A },
	{ 1536000, 0x1B },  { 2000000, 0x1C },	{ 2048000, 0x1D },
	{ 2400000, 0x1E },  { 2822400, 0x1F },	{ 3000000, 0x20 },
	{ 3072000, 0x21 },  { 3200000, 0x22 },	{ 4000000, 0x23 },
	{ 4096000, 0x24 },  { 4800000, 0x25 },	{ 5644800, 0x26 },
	{ 6000000, 0x27 },  { 6144000, 0x28 },	{ 6250000, 0x29 },
	{ 6400000, 0x2A },  { 6500000, 0x2B },	{ 6750000, 0x2C },
	{ 7526400, 0x2D },  { 8000000, 0x2E },	{ 8192000, 0x2F },
	{ 9600000, 0x30 },  { 11289600, 0x31 }, { 12000000, 0x32 },
	{ 12288000, 0x33 }, { 12500000, 0x34 }, { 12800000, 0x35 },
	{ 13000000, 0x36 }, { 13500000, 0x37 }, { 19200000, 0x38 },
	{ 22579200, 0x39 }, { 24000000, 0x3A }, { 24576000, 0x3B },
	{ 25000000, 0x3C }, { 25600000, 0x3D }, { 26000000, 0x3E },
	{ 27000000, 0x3F },
};

static const unsigned char cs35l41_bst_k1_table[4][5] = {
	{ 0x24, 0x32, 0x32, 0x4F, 0x57 },
	{ 0x24, 0x32, 0x32, 0x4F, 0x57 },
	{ 0x40, 0x32, 0x32, 0x4F, 0x57 },
	{ 0x40, 0x32, 0x32, 0x4F, 0x57 }
};

static const unsigned char cs35l41_bst_k2_table[4][5] = {
	{ 0x24, 0x49, 0x66, 0xA3, 0xEA },
	{ 0x24, 0x49, 0x66, 0xA3, 0xEA },
	{ 0x48, 0x49, 0x66, 0xA3, 0xEA },
	{ 0x48, 0x49, 0x66, 0xA3, 0xEA }
};

static const unsigned char cs35l41_bst_slope_table[4] = { 0x75, 0x6B, 0x3B,
							  0x28 };

static int cs35l41_component_set_sysclk(struct snd_soc_component *component,
					int clk_id, int source,
					unsigned int freq, int dir);
static int cs35l41_dai_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				  unsigned int freq, int dir);
static int cs35l41_set_csplmboxcmd(struct cs35l41_private *cs35l41,
				   enum cs35l41_cspl_mboxcmd cmd, bool cold_start,
				   bool allow_none);
static int cs35l41_restore(struct cs35l41_private *cs35l41);
static int cs35l41_exit_hibernate(struct cs35l41_private *cs35l41);
static int cs35l41_enter_hibernate(struct cs35l41_private *cs35l41);
/* R4.8 mute-gate helpers (defined after cs35l41_pcm_source_event). */
static bool cs35l41_mute_gate_blocking(struct cs35l41_private *cs35l41);
static void cs35l41_mute_gate_force_muted(struct cs35l41_private *cs35l41);
/* R4.12-P4 startup-order sequencer (defined after
 * cs35l41_dsp_load_ev below). */
static void cs35l41_order_register(struct cs35l41_private *cs35l41);
static void cs35l41_order_unregister(struct cs35l41_private *cs35l41);
static void cs35l41_order_flush(struct cs35l41_private *cs35l41,
				const char *reason);
static bool cs35l41_order_should_defer(struct cs35l41_private *cs35l41);
static void cs35l41_order_arrive(struct cs35l41_private *cs35l41,
				 struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol);
static bool cs35l41_order_worker_context(struct cs35l41_private *cs35l41,
					 unsigned int *gen_out);
static bool cs35l41_order_ticket_valid(struct cs35l41_private *cs35l41,
				       unsigned int gen);

/* R4.10 P4 PLL_FORCE_EN guarantee.  Effective force = runtime
 * kcontrol override when one has been pushed (DSP Debug Pll
 * Force put sets dsp.pll_force_pushed), otherwise the build
 * default CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT.  Every
 * site that can affect PLL_CLK_CTRL bit16 funnels through
 * cs35l41_pll_force_apply(), which masks bit16 to the
 * effective value (read-modify-write, other bits preserved)
 * in both hardware and regcache.  With effective 0 no site
 * ever sets bit16 (probe/set_pdata, set_sysclk, hw_params,
 * restore and the amp-reset regcache_sync replay all apply
 * or scrub to 0); with effective 1 the writes are identical
 * to the R4.9 baseline (update_bits set).  Stock/K81/Pixel/
 * upstream never write bit16 (stock final PLL_CLK_CTRL
 * 0x370 vs R4.9 0x10370 at 1.536 MHz/48 kHz). */
static bool cs35l41_pll_force_effective(struct cs35l41_private *cs35l41)
{
	if (cs35l41->dsp.pll_force_pushed)
		return cs35l41->dsp.pll_force;
	return IS_ENABLED(CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT);
}

static const char *cs35l41_pll_force_source(struct cs35l41_private *cs35l41)
{
	return cs35l41->dsp.pll_force_pushed ? "runtime" : "build";
}

static int cs35l41_pll_force_apply(struct cs35l41_private *cs35l41)
{
	bool eff = cs35l41_pll_force_effective(cs35l41);

	return regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
				  CS35L41_PLL_FORCE_EN_MASK,
				  eff ? CS35L41_PLL_FORCE_EN_MASK : 0);
}

/* DSPINITDIAG-gated hardware readback (the same virt2_read gate
 * as every other DSPINITDIAG line): bypasses the regcache
 * (PLL_CLK_CTRL is non-volatile), so bit16 shown is the chip
 * state, not the cache.  Read-only; no ordering change. */
static void cs35l41_pll_diag_log(struct cs35l41_private *cs35l41,
				 const char *where)
{
	unsigned int pll = 0;
	int ret;

	if (!cs35l41->dsp.virt2_read)
		return;
	regcache_cache_bypass(cs35l41->regmap, true);
	ret = regmap_read(cs35l41->regmap, CS35L41_PLL_CLK_CTRL, &pll);
	regcache_cache_bypass(cs35l41->regmap, false);
	dev_info(cs35l41->dev,
		 "DSPINITDIAG pll where=%s PLL_CLK_CTRL=0x%x(%d) bit16=%d effective=%d source=%s build=%d runtime=%d pushed=%d\n",
		 where, pll, ret,
		 (pll & CS35L41_PLL_FORCE_EN_MASK) ? 1 : 0,
		 cs35l41_pll_force_effective(cs35l41) ? 1 : 0,
		 cs35l41_pll_force_source(cs35l41),
		 IS_ENABLED(CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT) ? 1 : 0,
		 cs35l41->dsp.pll_force ? 1 : 0,
		 cs35l41->dsp.pll_force_pushed ? 1 : 0);
}

static int cs35l41_dsp_power_ev(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (!cs35l41->halo_booted || !cs35l41->dsp.booted) {
			if (cs35l41->halo_booted && !cs35l41->dsp.booted)
				dev_warn(cs35l41->dev,
					"DSP1 PRE_PMU: halo_booted set but dsp.booted clear; reloading firmware\n");
			wm_halo_early_event(w, kcontrol, event);
		} else
			cs35l41->dsp.booted = true;

		/* R4.10-P3 startup_mode: event-order diagnostic
		 * (DSPINITDIAG-style tag, always on like the existing
		 * DSPINITDIAG lines; return code unchanged, always 0
		 * here as before). */
		dev_info(cs35l41->dev,
			 "DAPMORDER widget=DSP1 Preloader event=PRE_PMU halo_booted=%d booted=%d running=%d startup_mode=%u pending_resume=%d cycle=%u ret=0\n",
			 cs35l41->halo_booted, cs35l41->dsp.booted,
			 cs35l41->dsp.running, cs35l41->dsp_startup_mode,
			 cs35l41->cold_pending_resume ? 1 : 0,
			 cs35l41->dsp_power_cycle);
		return 0;
	case SND_SOC_DAPM_PRE_PMD:
		/* R4.12-P4: a pending/queued deferred load belongs
		 * to the dying stream; invalidate its ticket here
		 * (earliest teardown hook for this amp).  The
		 * ordered worker re-checks ticket validity at
		 * entry and again before any mailbox send, so a
		 * flushed ticket never executes a stale sequence.
		 * Brief mutex only; no work is waited on here. */
		cs35l41_order_flush(cs35l41, "pre_pmd");
		if (cs35l41->halo_booted == false) {
			/* Stock cs35l41_dsp_power_ev (0x103ac8) event 4:
			 * cancel pending hibernate entry, wake the part if
			 * it is hibernating, then mark the hibernate state
			 * NOT_LOADED (unless INCOMPATIBLE) before the HALO
			 * early/event teardown below.  exit_hibernate() is a
			 * no-op unless the state is STANDBY, so this is inert
			 * when hibernate is gated off (INCOMPATIBLE).
			 */
			cancel_delayed_work(&cs35l41->hibernate_work);
			mutex_lock(&cs35l41->hb_lock);
			cs35l41_exit_hibernate(cs35l41);
			mutex_unlock(&cs35l41->hb_lock);
			if (cs35l41->hibernate_state !=
			    CS35L41_HIBERNATE_INCOMPATIBLE)
				cs35l41->hibernate_state =
					CS35L41_HIBERNATE_NOT_LOADED;
			/* early_event clears dsp.booted, wm_halo_event
			 * PRE_PMD clears dsp.running */
			wm_halo_early_event(w, kcontrol, event);
			wm_halo_event(w, kcontrol, event);
			/* R4.10-P3 startup_mode: this is the full
			 * PRE_PMD teardown (core stopped, booted/
			 * running cleared by the calls above), so
			 * any deferred cold RESUME is abandoned. */
			cs35l41->cold_pending_resume = false;
		} else {
			dev_info(cs35l41->dev,
				"DSP1 PRE_PMD: halo_booted, keeping firmware loaded\n");
		}
		/* R4.10-P3 startup_mode: event-order diagnostic
		 * (see PRE_PMU note; return code unchanged).  In
		 * the keep-loaded branch pending_resume survives
		 * by design (warm retention). */
		dev_info(cs35l41->dev,
			 "DAPMORDER widget=DSP1 Preloader event=PRE_PMD halo_booted=%d booted=%d running=%d startup_mode=%u pending_resume=%d cycle=%u ret=0\n",
			 cs35l41->halo_booted, cs35l41->dsp.booted,
			 cs35l41->dsp.running, cs35l41->dsp_startup_mode,
			 cs35l41->cold_pending_resume ? 1 : 0,
			 cs35l41->dsp_power_cycle);
	default:
		return 0;
	}
}

/*
 * CSPL status -> mailbox command table, recovered from the stock
 * audio_cirrus_cs35l41.ko (DAT_0010b160, .rodata+0x5558: {2, 2, 3}):
 * RUNNING(0)->RESUME, PAUSED(1)->RESUME, RDY_FOR_REINIT(2)->REINIT.
 * Any other status is an error; we do not guess a command for it.
 */
static const enum cs35l41_cspl_mboxcmd
cs35l41_cspl_cmd_for_status[CSPL_MBOX_STS_RDY_FOR_REINIT + 1] = {
	[CSPL_MBOX_STS_RUNNING] = CSPL_MBOX_CMD_RESUME,
	[CSPL_MBOX_STS_PAUSED] = CSPL_MBOX_CMD_RESUME,
	[CSPL_MBOX_STS_RDY_FOR_REINIT] = CSPL_MBOX_CMD_REINIT,
};

/*
 * Wait for CS35L41_CSPL_MBOX_STS to reach a start-legal value
 * (0..CSPL_MBOX_STS_RDY_FOR_REINIT).  The firmware only writes
 * the mailbox status register once it has booted, so a single
 * read right after core start typically returns 0xFFFFFFFF.
 * First read is immediate; subsequent reads are 1ms apart for
 * at most 100 attempts (~100ms; DAPM event context may sleep).
 * Bus errors do not abort the wait, but the last real error is
 * returned; a status that stays illegal returns -ETIMEDOUT.
 * *sts_out always receives the last raw value read (stays
 * 0xFFFFFFFF when no read ever succeeded).  Illegal values are
 * never cached into cspl_sts_last here.  Callers: DAPM event
 * context only (never IRQ or mixer-get paths).
 */
static int cs35l41_cspl_wait_ready(struct cs35l41_private *cs35l41,
				unsigned int *sts_out, unsigned int *polls_out,
				int *first_ret_out)
{
	unsigned int sts;
	int ret = 0;
	int first_ret = 0;
	int i;

	*sts_out = 0xFFFFFFFF;
	for (i = 0; i < 100; i++) {
		ret = regmap_read(cs35l41->regmap, CS35L41_CSPL_MBOX_STS,
					&sts);
		if (ret < 0 && !first_ret)
			first_ret = ret;
		if (ret == 0) {
			*sts_out = sts;
			if (sts <= CSPL_MBOX_STS_RDY_FOR_REINIT) {
				if (polls_out)
					*polls_out = i + 1;
				if (first_ret_out)
					*first_ret_out = first_ret;
				if (i > 0)
					dev_info(cs35l41->dev,
						"CSPL STS ready after %u polls (cycle %u): dsp_mbox_2_cspl_mbox_sts_0x13004=0x%x\n",
						i + 1, cs35l41->dsp_power_cycle, sts);
				return 0;
			}
		}
		if (i < 99)
			usleep_range(1000, 1100);
	}
	{
		s32 cspl_state = 0, cspl_errorno = 0;
		unsigned int pwr = 0, pll = 0;
		int state_ret, errorno_ret, pwr_ret, pll_ret;

		state_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_STATE",
					&cspl_state, sizeof(s32));
		errorno_ret = wm_adsp_read_ctl(&cs35l41->dsp,
					"CSPL_ERRORNO", &cspl_errorno,
					sizeof(s32));
		pwr_ret = regmap_read(cs35l41->regmap, CS35L41_PWR_CTRL1,
					&pwr);
		pll_ret = regmap_read(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
					&pll);
		dev_err(cs35l41->dev,
			"CSPL STS diag (cycle %u): dsp_mbox_2_cspl_mbox_sts_0x13004_last=0x%x bus_ret=%d "
			"first_ret=%d polls=%u "
			"halo_booted=%d dsp_booted=%d dsp_running=%d "
			"pwr_ctrl1_global_en=%u(%d) pll_clk_ctrl_force_bit16=%u(%d) "
			"cspl_state=0x%x(%d) cspl_errorno=0x%x(%d)\n",
			cs35l41->dsp_power_cycle, *sts_out, ret, first_ret, 100,
			cs35l41->halo_booted, cs35l41->dsp.booted,
			cs35l41->dsp.running,
			(pwr & CS35L41_GLOBAL_EN_MASK) ? 1 : 0, pwr_ret,
			(pll & CS35L41_PLL_FORCE_EN_MASK) ? 1 : 0, pll_ret,
			be32_to_cpu(cspl_state), state_ret,
			be32_to_cpu(cspl_errorno), errorno_ret);
	}
	if (polls_out)
		*polls_out = 100;
	if (first_ret_out)
		*first_ret_out = first_ret;
	return ret ? ret : -ETIMEDOUT;
}

/* R4.5 P4/P5 diagnostics: direct DSP RAM readback of CSPL_STATE /
 * CSPL_ERRORNO plus a VPBR snapshot.  wm_adsp_read_ctl reads
 * the firmware RAM image over the bus (both controls are
 * VOLATILE; the coeff cache is never populated for them), so
 * values are hardware truth when the printed ret is 0.  All
 * callers are DAPM event contexts; never call from IRQ. */
static void cs35l41_diag_cspl(struct cs35l41_private *cs35l41,
				const char *node)
{
	s32 state = 0, errorno = 0;
	int state_ret, errorno_ret;

	state_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_STATE",
			&state, sizeof(s32));
	errorno_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_ERRORNO",
			&errorno, sizeof(s32));
	dev_info(cs35l41->dev,
		"CSPLDIAG node=%s cycle=%u state=0x%x(%d) errorno=0x%x(%d) "
		"running=%d booted=%d fw=%d\n",
		node, cs35l41->dsp_power_cycle,
		be32_to_cpu(state), state_ret,
		be32_to_cpu(errorno), errorno_ret,
		cs35l41->dsp.running, cs35l41->dsp.booted, cs35l41->dsp.fw);
}

static void cs35l41_diag_vpbr(struct cs35l41_private *cs35l41,
				const char *phase)
{
	unsigned int status1 = 0, raw1 = 0, vpbr_status = 0;
	unsigned int vpbr_cfg = 0, pwr1 = 0, pwr3 = 0;
	s32 state = 0, errorno = 0, vmon_low = 0, atten = 0;
	int ret_status1, ret_raw1, ret_vs, ret_cfg, ret_pwr1, ret_pwr3;
	int state_ret, errorno_ret, vmon_ret, atten_ret;

	regcache_cache_bypass(cs35l41->regmap, true);
	ret_vs = regmap_read(cs35l41->regmap, CS35L41_VPBR_STATUS,
			&vpbr_status);
	ret_cfg = regmap_read(cs35l41->regmap, CS35L41_VPBR_CFG,
			&vpbr_cfg);
	ret_pwr1 = regmap_read(cs35l41->regmap, CS35L41_PWR_CTRL1,
			&pwr1);
	regcache_cache_bypass(cs35l41->regmap, false);
	ret_status1 = regmap_read(cs35l41->regmap,
			CS35L41_IRQ1_STATUS1, &status1);
	ret_raw1 = regmap_read(cs35l41->regmap,
			CS35L41_IRQ1_RAW_STATUS1, &raw1);
	ret_pwr3 = regmap_read(cs35l41->regmap, CS35L41_PWR_CTRL3, &pwr3);
	state_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_STATE",
			&state, sizeof(s32));
	errorno_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_ERRORNO",
			&errorno, sizeof(s32));
	vmon_ret = wm_adsp_read_ctl(&cs35l41->dsp,
			"BDLOG_VMON_LOW_FLAG", &vmon_low, sizeof(s32));
	atten_ret = wm_adsp_read_ctl(&cs35l41->dsp, "ATTENUATION",
			&atten, sizeof(s32));
	dev_info(cs35l41->dev,
		"VPBRDIAG cycle=%u phase=%s status1=0x%x(%d) raw1=0x%x(%d) "
		"vpbr_status=0x%x(%d) vpbr_cfg=0x%x(%d) pwr1=0x%x(%d) "
		"pwr3_vpbr_en=%u(%d) state=0x%x(%d) errorno=0x%x(%d) "
		"vmon_low=0x%x(%d) atten=0x%x(%d) fault=%u/%u\n",
		cs35l41->dsp_power_cycle, phase, status1, ret_status1,
		raw1, ret_raw1, vpbr_status, ret_vs, vpbr_cfg, ret_cfg,
		pwr1, ret_pwr1,
		(pwr3 & (1 << CS35L41_VPBR_EN_SHIFT)) ? 1 : 0, ret_pwr3,
		be32_to_cpu(state), state_ret,
		be32_to_cpu(errorno), errorno_ret,
		be32_to_cpu(vmon_low), vmon_ret,
		be32_to_cpu(atten), atten_ret,
		cs35l41->fault_count, cs35l41->fault_last_code);
}

/* R4.10-P2 ready_mode */
/*
 * HALO firmware-ready judgement (R4.10-P2), modelled on the
 * upstream HDA path (cs35l41_hda.c: cs_dsp_run() then
 * read_poll_timeout on HALO_STATE == HALO_STATE_CODE_RUN,
 * 1ms interval / 15ms timeout, be32 value).  Polls the real
 * HALO_STATE coeff control through wm_adsp_read_ctl() (direct
 * bus read via wm_coeff_read_control(), never the coeff
 * cache and never the dsp->running software flag) until it
 * reads RUN (2).  A read error aborts immediately with the
 * real error; a timeout returns -ETIMEDOUT.  Callers must
 * not send RESUME on either failure.  DAPM event context
 * only (may sleep); called from cs35l41_dsp_load_ev after
 * wm_halo_event() has set HALO_CORE_EN / dsp.running and
 * before cs35l41_set_csplmboxcmd(RESUME/REINIT).  This is
 * not equivalent to cs35l41_cspl_wait_ready() (which polls
 * CSPL_MBOX_STS/DSP_MBOX_2 for a start-legal 0..2) nor to
 * the post-RESUME state_poll worker, so no wait is duplicated.
 */
#define CS35L41_READY_HALO_STATE_RUN	2
#define CS35L41_READY_POLL_INTERVAL_US	1000
#define CS35L41_READY_POLL_TIMEOUT_MS	15

static int cs35l41_halo_ready_wait(struct cs35l41_private *cs35l41)
{
	s32 halo_state_be = 0;
	unsigned int first_state = 0xFFFFFFFF;
	unsigned int last_state = 0xFFFFFFFF;
	unsigned int polls = 0;
	bool have_sample = false;
	ktime_t start_ts = ktime_get();
	int ret = 0;

	for (;;) {
		long long elapsed_ms;

		ret = wm_adsp_read_ctl(&cs35l41->dsp, "HALO_STATE",
				&halo_state_be, sizeof(halo_state_be));
		polls++;
		if (ret) {
			dev_err(cs35l41->dev,
				"R4.10-P2 ready_mode=1 HALO_STATE read failed: ret=%d polls=%u first=%u last=%u have_sample=%d running=%d halo_booted=%d cycle=%u\n",
				ret, polls, first_state, last_state,
				have_sample ? 1 : 0,
				cs35l41->dsp.running ? 1 : 0,
				cs35l41->halo_booted ? 1 : 0,
				cs35l41->dsp_power_cycle);
			return ret;
		}
		if (!have_sample) {
			first_state = be32_to_cpu(halo_state_be);
			have_sample = true;
		}
		last_state = be32_to_cpu(halo_state_be);
		elapsed_ms = (long long)ktime_to_ms(
			ktime_sub(ktime_get(), start_ts));
		if (last_state == CS35L41_READY_HALO_STATE_RUN) {
			dev_info(cs35l41->dev,
				"R4.10-P2 ready_mode=1 HALO_STATE RUN: first=%u last=%u elapsed_ms=%lld polls=%u running=%d halo_booted=%d cycle=%u\n",
				first_state, last_state, elapsed_ms, polls,
				cs35l41->dsp.running ? 1 : 0,
				cs35l41->halo_booted ? 1 : 0,
				cs35l41->dsp_power_cycle);
			return 0;
		}
		if (elapsed_ms >= CS35L41_READY_POLL_TIMEOUT_MS) {
			dev_err(cs35l41->dev,
				"R4.10-P2 ready_mode=1 HALO_STATE timeout: first=%u last=%u elapsed_ms=%lld polls=%u running=%d halo_booted=%d cycle=%u ret=-ETIMEDOUT\n",
				first_state, last_state, elapsed_ms, polls,
				cs35l41->dsp.running ? 1 : 0,
				cs35l41->halo_booted ? 1 : 0,
				cs35l41->dsp_power_cycle);
			return -ETIMEDOUT;
		}
		usleep_range(CS35L41_READY_POLL_INTERVAL_US,
			     CS35L41_READY_POLL_INTERVAL_US + 100);
	}
}

static int cs35l41_dsp_load_ev(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	unsigned int fw_status = 0xFFFFFFFF;
	unsigned int sts_polls = 0;
	int wait_first_ret = 0;
	bool cold_start = false;
	enum cs35l41_cspl_mboxcmd mboxcmd;
	int ret = 0;
	/* R4.12-P4: true only when this call runs on the ordered
	 * sequencer worker for a queued ticket (gen = its batch
	 * generation); false on the DAPM thread. */
	bool order_ticketed = false;
	unsigned int order_gen = 0;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		/* R4.12-P4 startup_order: in permuted modes the
		 * DAPM callback only records this amp's arrival
		 * (brief sequencer mutex, no waiting, no register
		 * access) and returns; the whole load sequence
		 * below (CORE_EN -> ready wait -> wait_ready ->
		 * RESUME) then executes on the shared ordered
		 * workqueue in the selected amp order.  Mode 0
		 * (auto) and unknown-slot instances keep the
		 * exact stock inline path.  The worker re-enters
		 * this function with order_worker_task == current,
		 * which cs35l41_order_worker_context() identifies. */
		order_ticketed = cs35l41_order_worker_context(cs35l41,
							      &order_gen);
		if (order_ticketed &&
		    !cs35l41_order_ticket_valid(cs35l41, order_gen)) {
			dev_info(cs35l41->dev,
				 "R4.12-P4 ORDEREXEC abort stale at entry amp=%d gen=%u cycle=%u ret=-ECANCELED\n",
				 cs35l41->order_slot + 1, order_gen,
				 cs35l41->dsp_power_cycle);
			return -ECANCELED;
		}
		if (!order_ticketed &&
		    cs35l41_order_should_defer(cs35l41)) {
			cs35l41_order_arrive(cs35l41, w, kcontrol);
			return 0;
		}
		cs35l41->dsp_power_cycle++;
		cs35l41_pll_diag_log(cs35l41, "pre_core_en");
		/* R4.6 state_poll: fresh timestamp set for this cycle so a
		 * retained (non-cold) cycle cannot inherit a stale
		 * CORE_EN time from a previous cold start. */
		if (cs35l41->dsp.state_poll) {
			cs35l41->dsp.state_poll_core_en_ts = ktime_set(0, 0);
			cs35l41->dsp.state_poll_resume_cmd_ts = ktime_set(0, 0);
			cs35l41->dsp.state_poll_ack_start_ts = ktime_set(0, 0);
			cs35l41->dsp.state_poll_ack_end_ts = ktime_set(0, 0);
		}
		/* R4.10-P1: begin the early state_poll cycle before
		 * wm_halo_event so its synchronous pre/post CORE_EN
		 * anchors land in the same buffer the RESUME-offset
		 * worker later extends (the R4.9 worker started only
		 * after set_csplmboxcmd returned, missing the first
		 * ~101ms).  No-op when state_poll=0. */
		wm_adsp_state_poll_begin(&cs35l41->dsp,
					 cs35l41->dsp_power_cycle);
		/* R4.10-P3 startup_mode: event-order diagnostic
		 * entry snapshot (return codes unchanged below). */
		dev_info(cs35l41->dev,
			 "DAPMORDER widget=DSP1 event=POST_PMU entry halo_booted=%d booted=%d running=%d startup_mode=%u pending_resume=%d cycle=%u\n",
			 cs35l41->halo_booted, cs35l41->dsp.booted,
			 cs35l41->dsp.running, cs35l41->dsp_startup_mode,
			 cs35l41->cold_pending_resume ? 1 : 0,
			 cs35l41->dsp_power_cycle);
		if (!cs35l41->halo_booted || !cs35l41->dsp.booted) {
			ret = wm_halo_event(w, kcontrol, event);
			if (ret) {
				dev_err(cs35l41->dev,
					"wm_halo_event POST_PMU failed: %d (fw=%d)\n",
					ret, cs35l41->dsp.fw);
				cs35l41->halo_booted = false;
				/* R4.10-P1: flush any early anchors
				 * (e.g. pre_core_en) instead of dropping
				 * them; no-op when state_poll=0. */
				wm_adsp_state_poll_cancel(&cs35l41->dsp);
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU cold=1 wm_halo_event failed cycle=%u ret=%d\n",
					 cs35l41->dsp_power_cycle, ret);
				return ret;
			}
			cs35l41->halo_booted = true;
			cold_start = true;
			/* R4.10-P3 startup_mode: a fresh cold load
			 * abandons any stale pending RESUME from a
			 * previous life; mode 1/2 sets it again at
			 * the send site below if applicable. */
			cs35l41->cold_pending_resume = false;
			dev_info(cs35l41->dev,
				 "HALO booted (fw=%d, running=%d)\n",
				 cs35l41->dsp.fw, cs35l41->dsp.running);
			/* mixer_paths 在 PCM 打开前就写了 AMP Enable Switch，
			 * 那时 DSP 还没起来，put 只缓存没写寄存器，这里补写。
			 * R4.6: w1_prewrite=0 skips this pre-RESUME write
			 * (stock writes MBOX_8 only in MainAMP POST_PMU,
			 * after the mailbox handshake).  The MainAMP
			 * POST_PMU write itself is untouched. */
			if (cs35l41->amp_enable) {
				if (cs35l41->dsp.w1_prewrite)
					regmap_write(cs35l41->regmap,
						     CS35L41_DSP_VIRT1_MBOX_8,
						     cs35l41->amp_enable);
				else
					dev_info(cs35l41->dev,
						"DSP debug w1_prewrite=0: skip pre-RESUME DSP_VIRT1_MBOX_8 write (amp_enable=%d)\n",
						cs35l41->amp_enable);
			}
		}

		/*
		 * Stock cs35l41_dsp_load_ev: after wm_halo_event(2),
		 * if the DSP reports running, read CSPL_MBOX_STS and
		 * send the mailbox command selected by the status
		 * table above.  Wait (bounded) for a start-legal status:
		 * the firmware writes it only after boot, so the first
		 * read after core start typically returns 0xFFFFFFFF.
		 * On failure do not clear halo_booted: the firmware is
		 * loaded and the core may be running, and clearing the
		 * flag only forced a full stop+reload next cycle while
		 * dsp.booted/running stayed set (contradictory status
		 * that kept the HAL gate closed permanently in R4.3).
		 * The error still propagates to DAPM, and recovery is
		 * the next power cycle or the fault-IRQ amp reset path.
		 */
		if (cs35l41->dsp.running) {
			/* R4.10-P2 ready_mode */
			if (cs35l41->dsp.ready_mode) {
				ret = cs35l41_halo_ready_wait(cs35l41);
				if (ret) {
					wm_adsp_state_poll_cancel(&cs35l41->dsp);
					return ret;
				}
			}
			cs35l41_diag_cspl(cs35l41, "N7_resume_pre");
			ret = cs35l41_cspl_wait_ready(cs35l41, &fw_status,
						      &sts_polls, &wait_first_ret);
			if (ret) {
				/*
				 * R4.6 stock-faithful NONE probe: only a pure
				 * timeout (ret == -ETIMEDOUT, i.e. the last bus
				 * read succeeded, AND no bus error was recorded
				 * at any point during the waits) earns exactly
				 * one CSPL_MBOX_CMD_NONE handshake, after which
				 * this cycle ends -- no same-cycle RESUME, and
				 * the helper's return is never treated as
				 * "ready" (stock passes any STS value for NONE).
				 * halo_booted is not cleared.  Any recorded bus
				 * error keeps the R4.5 behaviour: send nothing,
				 * return the wait error.
				 */
				if (cs35l41->dsp.none_handshake &&
				    ret == -ETIMEDOUT && wait_first_ret == 0) {
					unsigned int raw_sts = 0xFFFFFFFF;
					int raw_sts_ret;

					/* R4.12-P4: never send a mailbox
					 * command for a ticket flushed
					 * (PMD/reset/remove) while the
					 * ordered worker was waiting. */
					if (order_ticketed &&
					    !cs35l41_order_ticket_valid(
						    cs35l41, order_gen)) {
						wm_adsp_state_poll_cancel(
							&cs35l41->dsp);
						dev_info(cs35l41->dev,
							 "R4.12-P4 ORDEREXEC abort stale before NONE amp=%d gen=%u cycle=%u ret=-ECANCELED\n",
							 cs35l41->order_slot + 1,
							 order_gen,
							 cs35l41->dsp_power_cycle);
						return -ECANCELED;
					}

					ret = cs35l41_set_csplmboxcmd(cs35l41,
						CSPL_MBOX_CMD_NONE, false, true);
					raw_sts_ret = regmap_read(cs35l41->regmap,
						CS35L41_CSPL_MBOX_STS, &raw_sts);
					dev_info(cs35l41->dev,
						"DSP debug none_handshake: wait timeout dsp_mbox_2_cspl_mbox_sts_0x13004=0x%x polls=%u first_ret=%d -> sent CSPL_MBOX_CMD_NONE ret=%d dsp_mbox_2_cspl_mbox_sts_0x13004_after=0x%x(%d) cycle=%u\n",
						fw_status, sts_polls,
						wait_first_ret, ret, raw_sts,
						raw_sts_ret,
						cs35l41->dsp_power_cycle);
					wm_adsp_state_poll_cancel(&cs35l41->dsp);
					/* R4.10-P3 startup_mode: event-order
					 * diagnostic; ret unchanged.  Note
					 * pending_resume is untouched here:
					 * a wait_ready timeout means no
					 * RESUME was sent this cycle. */
					dev_info(cs35l41->dev,
						 "DAPMORDER widget=DSP1 event=POST_PMU cold=%d wait_ready timeout none_handshake cycle=%u ret=%d pending_resume=%d\n",
						 cold_start ? 1 : 0,
						 cs35l41->dsp_power_cycle, ret,
						 cs35l41->cold_pending_resume ? 1 : 0);
					return ret;
				}
				dev_err(cs35l41->dev,
					"CSPL status not ready (dsp_mbox_2_cspl_mbox_sts_0x13004_last=0x%x): %d\n",
					fw_status, ret);
				wm_adsp_state_poll_cancel(&cs35l41->dsp);
				/* R4.10-P3 startup_mode: event-order
				 * diagnostic; ret unchanged (see the
				 * none_handshake note above). */
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU cold=%d wait_ready failed sts=0x%x polls=%u cycle=%u ret=%d pending_resume=%d\n",
					 cold_start ? 1 : 0, fw_status, sts_polls,
					 cs35l41->dsp_power_cycle, ret,
					 cs35l41->cold_pending_resume ? 1 : 0);
				return ret;
			}
			cs35l41->cspl_sts_last = fw_status;
			mboxcmd = cs35l41_cspl_cmd_for_status[fw_status];
			/* R4.10-P1: pre-RESUME event anchor (after the
			 * wait_ready poll above, immediately before the
			 * mailbox command write).  If a HALO ready-wait
			 * is inserted between CORE_EN and RESUME this
			 * sample timestamps its end. */
			wm_adsp_state_poll_capture(&cs35l41->dsp,
						   "pre_resume");
			cs35l41_pll_diag_log(cs35l41, "pre_resume");
			/* R4.10-P3 startup_mode */
			if (cold_start &&
			    cs35l41->dsp_startup_mode == 1 &&
			    mboxcmd == CSPL_MBOX_CMD_RESUME) {
				/*
				 * Mode 1 (defer cold RESUME; upstream
				 * ASoC cs35l41_dsp_audio_ev shape: the
				 * !running-at-entry cycle only runs
				 * the core, RESUME belongs to a later
				 * running-at-entry cycle): firmware
				 * load + CORE_EN are already done
				 * above; send nothing this cycle.
				 * Main AMP POST_PMU still runs next
				 * in DAPM order.  No state_poll: it
				 * is anchored to a RESUME cmd that
				 * was not sent.
				 */
				cs35l41->cold_pending_resume = true;
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU startup_mode=1 cold=1 defer RESUME sts=%u cmd=%d pending_resume=1 cycle=%u ret=0\n",
					 fw_status, mboxcmd,
					 cs35l41->dsp_power_cycle);
				/* R4.10 merge: flush the begun
				 * early-anchor buffer. */
				wm_adsp_state_poll_cancel(&cs35l41->dsp);
				return 0;
			}
			/* R4.10-P3 startup_mode */
			if (cold_start &&
			    cs35l41->dsp_startup_mode == 2 &&
			    mboxcmd == CSPL_MBOX_CMD_RESUME) {
				/*
				 * Mode 2 (PAUSE-first, Linux HDA
				 * cs35l41_hda init pattern: run core,
				 * wait HALO_RUN, check MBOX_STS, send
				 * PAUSE; RESUME only at playback):
				 * PROTOCOL-UNCONFIRMED for the Lenovo
				 * CSPL firmware -- stock Lenovo sends
				 * a single RESUME at load and never
				 * PAUSE-first; R4.9 evidence only
				 * shows PAUSE acked (bit21, STS still
				 * 0xFFFFFFFF) after ERROR.  Behind
				 * mode 2 only; default 0 is stock.
				 * The PAUSE result below is
				 * propagated unchanged; pending
				 * stays set either way so the next
				 * stream start retries the RESUME
				 * under the CSPL_STATE gate.
				 */
				mboxcmd = CSPL_MBOX_CMD_PAUSE;
				cs35l41->cold_pending_resume = true;
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU startup_mode=2 cold=1 PAUSE-first sts=%u cmd=%d pending_resume=1 cycle=%u\n",
					 fw_status, mboxcmd,
					 cs35l41->dsp_power_cycle);
			} else if (!cold_start &&
				   cs35l41->cold_pending_resume &&
				   (cs35l41->dsp_startup_mode == 1 ||
				    cs35l41->dsp_startup_mode == 2) &&
				   mboxcmd == CSPL_MBOX_CMD_RESUME) {
				/*
				 * Playback-stage RESUME owed from a
				 * mode 1/2 cold start: send it only
				 * when CSPL_STATE reads RUNNING(0)
				 * (CSPL_ST_RUNNING, the stock
				 * fast-switch verify value).  A bus
				 * error here is returned as-is; any
				 * other state (ERROR=1 in R4.9) is
				 * logged and not forced.  Pending
				 * stays set on both failures so a
				 * later cycle can retry after a
				 * reset/recovery; it is cleared
				 * below only on a successful send.
				 */
				s32 cspl_state = 0, cspl_errorno = 0;
				int state_ret, errorno_ret;

				state_ret = wm_adsp_read_ctl(&cs35l41->dsp,
					"CSPL_STATE", &cspl_state,
					sizeof(s32));
				errorno_ret = wm_adsp_read_ctl(&cs35l41->dsp,
					"CSPL_ERRORNO", &cspl_errorno,
					sizeof(s32));
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU startup_mode=%u pending RESUME gate cspl_state=0x%x(%d) cspl_errorno=0x%x(%d) sts=%u cycle=%u\n",
					 cs35l41->dsp_startup_mode,
					 be32_to_cpu(cspl_state), state_ret,
					 be32_to_cpu(cspl_errorno), errorno_ret,
					 fw_status,
					 cs35l41->dsp_power_cycle);
				if (state_ret) {
					wm_adsp_state_poll_cancel(&cs35l41->dsp);
					return state_ret;
				}
				if (be32_to_cpu(cspl_state) !=
				    CSPL_ST_RUNNING) {
					dev_err(cs35l41->dev,
						"DAPMORDER widget=DSP1 event=POST_PMU startup_mode=%u pending RESUME blocked cspl_state=0x%x errorno=0x%x cycle=%u ret=-ENOMSG\n",
						cs35l41->dsp_startup_mode,
						be32_to_cpu(cspl_state),
						be32_to_cpu(cspl_errorno),
						cs35l41->dsp_power_cycle);
					wm_adsp_state_poll_cancel(&cs35l41->dsp);
					return -ENOMSG;
				}
			}
			/* R4.10-P3 startup_mode (end) */
			/* R4.12-P4: last stale-ticket check before
			 * the mailbox write.  Covers RESUME/REINIT and
			 * the startup_mode=2 PAUSE-first send (same
			 * site).  startup_mode=1 cold defer returned
			 * above and never reaches here this cycle. */
			if (order_ticketed &&
			    !cs35l41_order_ticket_valid(cs35l41, order_gen)) {
				wm_adsp_state_poll_cancel(&cs35l41->dsp);
				dev_info(cs35l41->dev,
					 "R4.12-P4 ORDEREXEC abort stale before RESUME amp=%d gen=%u cmd=%d cycle=%u ret=-ECANCELED\n",
					 cs35l41->order_slot + 1, order_gen,
					 mboxcmd, cs35l41->dsp_power_cycle);
				return -ECANCELED;
			}
			ret = cs35l41_set_csplmboxcmd(cs35l41, mboxcmd, cold_start,
						      false);
			/* R4.10-P1: post-RESUME-return event anchor.
			 * With the synchronous late wait removed this
			 * is ~5ms after the command on ACK timeout
			 * (~1-2ms on ACK), not ~100ms. */
			wm_adsp_state_poll_capture(&cs35l41->dsp,
						   "post_resume_return");
			dev_info(cs35l41->dev,
				"CSPL mailbox start: dsp_mbox_2_cspl_mbox_sts_0x13004=%u cmd=%d ret=%d cycle=%u\n",
				fw_status, mboxcmd, ret,
					cs35l41->dsp_power_cycle);
			/* R4.6 state_poll, R4.10-P1 anchoring: extend
			 * the already-begun early buffer with
			 * RESUME-relative offset samples (+5..+150ms
			 * rel. the actual RESUME command timestamp),
			 * on both success and failure (a timed-out
			 * RESUME is exactly what must be timed).
			 * No-op when state_poll=0. */
			wm_adsp_state_poll_start(&cs35l41->dsp,
						 cs35l41->dsp_power_cycle,
						 cs35l41->extclk_freq);
			if (ret) {
				dev_err(cs35l41->dev,
					"CSPL mailbox start failed (dsp_mbox_2_cspl_mbox_sts_0x13004=%u cmd=%d): %d\n",
					fw_status, mboxcmd, ret);
				/* R4.10-P3 startup_mode: event-order
				 * diagnostic; ret unchanged.  Pending
				 * stays set on failure (mode 1 warm
				 * RESUME / mode 2 cold PAUSE retry
				 * next cycle under the gate). */
				dev_info(cs35l41->dev,
					 "DAPMORDER widget=DSP1 event=POST_PMU cold=%d mailbox start failed sts=%u cmd=%d startup_mode=%u pending_resume=%d cycle=%u ret=%d\n",
					 cold_start ? 1 : 0, fw_status, mboxcmd,
					 cs35l41->dsp_startup_mode,
					 cs35l41->cold_pending_resume ? 1 : 0,
					 cs35l41->dsp_power_cycle, ret);
				return ret;
			}
			/* R4.10-P3 startup_mode: a successful
			 * RESUME/REINIT send discharges the pending
			 * playback-stage RESUME.  PAUSE (mode 2 cold
			 * only in this function) deliberately does
			 * not: the RESUME is still owed. */
			if (mboxcmd != CSPL_MBOX_CMD_PAUSE)
				cs35l41->cold_pending_resume = false;
		}
		if (!cs35l41->dsp.running)
			wm_adsp_state_poll_cancel(&cs35l41->dsp);
		/* R4.10-P3 startup_mode: event-order diagnostic;
		 * ret unchanged (0 on this path). */
		dev_info(cs35l41->dev,
			 "DAPMORDER widget=DSP1 event=POST_PMU exit cold=%d running=%d startup_mode=%u pending_resume=%d cycle=%u ret=%d\n",
			 cold_start ? 1 : 0, cs35l41->dsp.running,
			 cs35l41->dsp_startup_mode,
			 cs35l41->cold_pending_resume ? 1 : 0,
			 cs35l41->dsp_power_cycle, ret);
		return ret;
	default:
		return 0;
	}
}

/*
 * R4.12-P4 startup-order sequencer (experiment only, default
 * mode 0 = exact stock inline path above).
 *
 * Problem: DAPM runs the four amps' DSP1 POST_PMU callbacks
 * sequentially in natural order on one thread, so nothing may
 * wait inside a DAPM callback for a later amp's callback.
 * Design: in modes 1..3 the DSP1 POST_PMU callback only
 * records its amp's arrival (per-amp ticket under the
 * sequencer mutex, which is a leaf lock: never held while
 * taking pwr_lock/regmap/DAPM locks, and the load path never
 * holds those while taking it, except the brief flush calls
 * noted at the amp-reset/hibernate sites where it is nested
 * for a flag update only) and returns 0 promptly.  When all
 * four amps arrived, or 300 ms after the first arrival
 * (partial-stream timeout), the arrived tickets are queued
 * on one ordered (single-threaded) workqueue in the selected
 * permutation.  Each ticket's work then re-enters
 * cs35l41_dsp_load_ev as the POST_PMU handler, so the actual
 * CORE_EN -> ready_mode wait -> wait_ready -> RESUME mailbox
 * sequence (not just its log lines) executes in that order,
 * one amp at a time.  Ticket validity (state + generation)
 * is re-checked at worker entry, at load entry, and again
 * immediately before each mailbox send (NONE probe and
 * RESUME/REINIT/PAUSE), so a ticket flushed by PMD/amp-reset/
 * hibernate/remove can never execute a stale send; a flush
 * landing mid-load aborts before the send (see report for
 * the residual CORE_EN-only window).  Re-entry for an amp
 * whose previous ticket is still queued/running is deferred
 * and re-registered by the worker on completion; duplicate
 * arrivals within one batch are counted once.
 *
 * Composition: the sequencer wraps the existing load path
 * unchanged, so ready_mode (1) waits inside the ordered
 * execution for that amp, and startup_mode=1 cold-defer
 * still defers that amp's RESUME to its next stream cycle
 * (which then forms a new ordered batch); startup_mode=2
 * PAUSE-first sends through the same checked site.
 * state_poll anchors are taken inside the worker execution
 * (begin/pre_core_en/post_core_en/pre_resume/resume_cmd), so
 * they timestamp actual CORE_EN/RESUME writes, not DAPM
 * arrival times.  Known deviation: Main AMP POST_PMU
 * (GLOBAL_EN/unmute attempt) still runs in natural DAPM
 * order after each amp's (now returning) callback, i.e.
 * before deferred CORE_EN/RESUME in permuted modes; the
 * mute gate stays closed throughout these experiments.
 *
 * Lifetime: this driver is built as DLKM modules
 * (audio_cirrus_cs35l41.ko, insmod at boot).  File-static
 * sequencer state is therefore tied to probe/remove, not
 * module init/exit: the shared ordered workqueue is created
 * by the first registered instance and destroyed by the
 * last unregister (via the shared-reset registry hooks in
 * cs35l41_reset_register/unregister, called from probe
 * end / both transport remove paths), after that instance's
 * own work is cancelled synchronously without holding the
 * sequencer lock.  Generation counters are never reset, so
 * a recreated workqueue after a full remove cannot collide
 * with a stale ticket generation.
 */
#define CS35L41_ORDER_AMPS 4
#define CS35L41_ORDER_TIMEOUT_MS 300
#define CS35L41_ORDER_NONE 0
#define CS35L41_ORDER_PENDING 1
#define CS35L41_ORDER_QUEUED 2
#define CS35L41_ORDER_EXECUTING 3
#define CS35L41_ORDER_CANCELLED 4

/* Permutation rows indexed by startup_order mode (0-based amp
 * slots); mode 0 never dispatches (inline path). */
static const int cs35l41_order_permutation[4][CS35L41_ORDER_AMPS] = {
	{0, 1, 2, 3}, /* 0: unused */
	{0, 1, 2, 3}, /* 1: SPK1->2->3->4 */
	{3, 2, 1, 0}, /* 2: SPK4->3->2->1 */
	{1, 3, 0, 2}, /* 3: SPK2->4->1->3 */
};

struct cs35l41_order_seq_state {
	struct workqueue_struct *wq;
	struct delayed_work timeout_work;
	bool timeout_inited;
	int refcount;
	int global_mode;
	unsigned int generation;
	bool batch_active;
	int batch_mode;
	unsigned int batch_gen;
	ktime_t batch_start;
	struct cs35l41_private *tickets[CS35L41_ORDER_AMPS];
	int arrival_order[CS35L41_ORDER_AMPS];
	int n_arrived;
};

static DEFINE_MUTEX(cs35l41_order_lock);
static struct cs35l41_order_seq_state cs35l41_order_seq;

static void cs35l41_order_remove_from_arrival_locked(int slot)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	int i;

	for (i = 0; i < seq->n_arrived; i++) {
		if (seq->arrival_order[i] != slot)
			continue;
		memmove(&seq->arrival_order[i], &seq->arrival_order[i + 1],
			(seq->n_arrived - i - 1) * sizeof(int));
		seq->n_arrived--;
		break;
	}
}

/* Sequencer lock held.  Queue arrived tickets in the latched
 * batch permutation (arrival order for mode 0, unreachable in
 * practice), filtered to arrived amps so a partial timeout
 * batch keeps the relative permuted order of its subset. */
static void cs35l41_order_dispatch_locked(const char *trigger)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	int slots[CS35L41_ORDER_AMPS];
	int n_slots = 0;
	int i, pos;

	if (!seq->batch_active || !seq->wq)
		return;

	if (seq->batch_mode >= 1 && seq->batch_mode <= 3) {
		for (i = 0; i < CS35L41_ORDER_AMPS; i++) {
			int slot = cs35l41_order_permutation[seq->batch_mode][i];

			if (seq->tickets[slot])
				slots[n_slots++] = slot;
		}
	} else {
		for (i = 0; i < seq->n_arrived; i++)
			slots[n_slots++] = seq->arrival_order[i];
	}

	for (pos = 0; pos < n_slots; pos++) {
		int slot = slots[pos];
		struct cs35l41_private *inst = seq->tickets[slot];

		if (!inst)
			continue;
		seq->tickets[slot] = NULL;
		inst->order_state = CS35L41_ORDER_QUEUED;
		inst->order_work_active = true;
		queue_work(seq->wq, &inst->order_work);
		dev_info(inst->dev,
			 "R4.12-P4 ORDEREXEC queued amp=%d gen=%u mode=%u pos=%d/%d trigger=%s\n",
			 slot + 1, inst->order_gen, seq->batch_mode,
			 pos + 1, n_slots, trigger);
	}
	seq->batch_active = false;
	seq->n_arrived = 0;
	memset(seq->tickets, 0, sizeof(seq->tickets));
	memset(seq->arrival_order, 0, sizeof(seq->arrival_order));
	cancel_delayed_work(&seq->timeout_work);
}

static void cs35l41_order_timeout_fn(struct work_struct *work)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	s64 elapsed_ms;

	mutex_lock(&cs35l41_order_lock);
	if (seq->batch_active && seq->n_arrived > 0) {
		/* cancel_delayed_work() (non-sync, used under this
		 * lock) cannot stop a handler that is already
		 * running and blocked on this mutex; such a stale
		 * handler must not dispatch a just-started next
		 * batch early.  Re-arm for the remainder instead:
		 * only a handler firing >= timeout after its batch
		 * start dispatches. */
		elapsed_ms = (s64)ktime_to_ms(
			ktime_sub(ktime_get(), seq->batch_start));
		if (elapsed_ms < CS35L41_ORDER_TIMEOUT_MS) {
			mod_delayed_work(seq->wq, &seq->timeout_work,
					 msecs_to_jiffies(
						 CS35L41_ORDER_TIMEOUT_MS -
						 elapsed_ms));
		} else {
			cs35l41_order_dispatch_locked("timeout300ms");
		}
	}
	mutex_unlock(&cs35l41_order_lock);
}

/* True only on the ordered worker thread executing this
 * instance's queued ticket (EXECUTING, or CANCELLED after the
 * worker snapshot; the strict validity check below then
 * aborts before any send). */
static bool cs35l41_order_worker_context(struct cs35l41_private *cs35l41,
					 unsigned int *gen_out)
{
	bool ret = false;

	mutex_lock(&cs35l41_order_lock);
	if (cs35l41->order_worker_task == current &&
	    (cs35l41->order_state == CS35L41_ORDER_EXECUTING ||
	     cs35l41->order_state == CS35L41_ORDER_CANCELLED)) {
		*gen_out = cs35l41->order_gen;
		ret = true;
	}
	mutex_unlock(&cs35l41_order_lock);
	return ret;
}

static bool cs35l41_order_ticket_valid(struct cs35l41_private *cs35l41,
				       unsigned int gen)
{
	bool ret = false;

	mutex_lock(&cs35l41_order_lock);
	if (cs35l41->order_worker_task == current &&
	    cs35l41->order_state == CS35L41_ORDER_EXECUTING &&
	    cs35l41->order_gen == gen)
		ret = true;
	mutex_unlock(&cs35l41_order_lock);
	return ret;
}

static bool cs35l41_order_should_defer(struct cs35l41_private *cs35l41)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	bool ret = false;

	mutex_lock(&cs35l41_order_lock);
	if (!cs35l41->order_gone && cs35l41->order_slot >= 0 &&
	    cs35l41->order_slot < CS35L41_ORDER_AMPS && seq->wq &&
	    (seq->global_mode != 0 || seq->batch_active))
		ret = true;
	mutex_unlock(&cs35l41_order_lock);
	return ret;
}

/* Sequencer lock held.  Ticket-minting core shared by the DAPM
 * arrival path (cs35l41_order_arrive below) and the worker
 * completion path: the latter must re-register a deferred
 * re-entry in the same critical section that ends the finished
 * ticket, so a concurrent flush either runs first (completion
 * then sees CANCELLED / no deferred flag and drops it) or runs
 * after (and cancels the fresh ticket) — never in between
 * (R4.12-P4 MF-1). */
static void cs35l41_order_arrive_locked(struct cs35l41_private *cs35l41,
					struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kcontrol)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	int slot = cs35l41->order_slot;

	if (cs35l41->order_gone || slot < 0 ||
	    slot >= CS35L41_ORDER_AMPS || !seq->wq)
		return;
	if (cs35l41->order_state == CS35L41_ORDER_PENDING) {
		dev_info(cs35l41->dev,
			 "R4.12-P4 ORDERARRIVE duplicate ignored amp=%d gen=%u cycle=%u\n",
			 slot + 1, cs35l41->order_gen,
			 cs35l41->dsp_power_cycle);
		return;
	}
	if (cs35l41->order_work_active) {
		cs35l41->order_deferred_again = true;
		cs35l41->order_widget = w;
		cs35l41->order_kcontrol = kcontrol;
		dev_info(cs35l41->dev,
			 "R4.12-P4 ORDERARRIVE re-entry deferred amp=%d prev_gen=%u cycle=%u\n",
			 slot + 1, cs35l41->order_gen,
			 cs35l41->dsp_power_cycle);
		return;
	}
	if (!seq->batch_active) {
		seq->batch_active = true;
		seq->batch_mode = seq->global_mode;
		seq->generation++;
		seq->batch_gen = seq->generation;
		seq->batch_start = ktime_get();
		seq->n_arrived = 0;
		memset(seq->tickets, 0, sizeof(seq->tickets));
		memset(seq->arrival_order, 0, sizeof(seq->arrival_order));
		mod_delayed_work(seq->wq, &seq->timeout_work,
				 msecs_to_jiffies(CS35L41_ORDER_TIMEOUT_MS));
	}
	cs35l41->order_gen = seq->batch_gen;
	cs35l41->order_state = CS35L41_ORDER_PENDING;
	cs35l41->order_widget = w;
	cs35l41->order_kcontrol = kcontrol;
	seq->tickets[slot] = cs35l41;
	seq->arrival_order[seq->n_arrived++] = slot;
	dev_info(cs35l41->dev,
		 "R4.12-P4 ORDERARRIVE amp=%d gen=%u mode=%u arrived=%d/%d cycle=%u\n",
		 slot + 1, cs35l41->order_gen, seq->batch_mode,
		 seq->n_arrived, CS35L41_ORDER_AMPS,
		 cs35l41->dsp_power_cycle);
	if (seq->n_arrived == CS35L41_ORDER_AMPS)
		cs35l41_order_dispatch_locked("all4");
}

static void cs35l41_order_arrive(struct cs35l41_private *cs35l41,
				 struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol)
{
	mutex_lock(&cs35l41_order_lock);
	cs35l41_order_arrive_locked(cs35l41, w, kcontrol);
	mutex_unlock(&cs35l41_order_lock);
}

static void cs35l41_order_work_fn(struct work_struct *work)
{
	struct cs35l41_private *cs35l41 =
		container_of(work, struct cs35l41_private, order_work);
	struct snd_soc_dapm_widget *w = NULL;
	struct snd_kcontrol *kcontrol = NULL;
	struct snd_soc_dapm_widget *again_w = NULL;
	struct snd_kcontrol *again_kcontrol = NULL;
	unsigned int gen = 0;
	bool again = false;
	bool was_executing = false;
	bool stale = false;
	int ret = 0;

	mutex_lock(&cs35l41_order_lock);
	gen = cs35l41->order_gen;
	if (cs35l41->order_state != CS35L41_ORDER_QUEUED) {
		stale = true;
	} else {
		cs35l41->order_state = CS35L41_ORDER_EXECUTING;
		cs35l41->order_worker_task = current;
		w = cs35l41->order_widget;
		kcontrol = cs35l41->order_kcontrol;
	}
	mutex_unlock(&cs35l41_order_lock);

	if (stale) {
		dev_info(cs35l41->dev,
			 "R4.12-P4 ORDEREXEC skip stale amp=%d gen=%u\n",
			 cs35l41->order_slot + 1, gen);
	} else {
		ret = cs35l41_dsp_load_ev(w, kcontrol,
					  SND_SOC_DAPM_POST_PMU);
		dev_info(cs35l41->dev,
			 "R4.12-P4 ORDEREXEC done amp=%d gen=%u ret=%d cycle=%u\n",
			 cs35l41->order_slot + 1, gen, ret,
			 cs35l41->dsp_power_cycle);
	}

	/* R4.12-P4 MF-1: completion and deferred re-registration
	 * are one critical section.  The deferred ticket is
	 * re-minted (arrive_locked) here, still under the lock,
	 * only when the just-finished ticket was EXECUTING and a
	 * re-entry was deferred during it.  A flush racing this
	 * section either ran first (state CANCELLED, deferred
	 * flag cleared by flush: no mint) or runs after the mint
	 * (cancels the fresh ticket).  Dropping the flag in all
	 * other cases prevents a stale deferred cycle from being
	 * consumed by a later ticket's completion. */
	mutex_lock(&cs35l41_order_lock);
	if (cs35l41->order_gen == gen &&
	    cs35l41->order_state != CS35L41_ORDER_PENDING) {
		was_executing =
			cs35l41->order_state == CS35L41_ORDER_EXECUTING;
		cs35l41->order_state = CS35L41_ORDER_NONE;
		cs35l41->order_worker_task = NULL;
		again = was_executing && cs35l41->order_deferred_again;
	}
	cs35l41->order_deferred_again = false;
	cs35l41->order_work_active = false;
	if (again) {
		again_w = cs35l41->order_widget;
		again_kcontrol = cs35l41->order_kcontrol;
		cs35l41_order_arrive_locked(cs35l41, again_w,
					    again_kcontrol);
	} else {
		cs35l41->order_widget = NULL;
		cs35l41->order_kcontrol = NULL;
	}
	mutex_unlock(&cs35l41_order_lock);
}

static void cs35l41_order_flush(struct cs35l41_private *cs35l41,
				const char *reason)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	int slot = cs35l41->order_slot;
	int was_state;
	int arrived_after;
	unsigned int gen;

	mutex_lock(&cs35l41_order_lock);
	was_state = cs35l41->order_state;
	gen = cs35l41->order_gen;
	if (slot >= 0 && slot < CS35L41_ORDER_AMPS &&
	    seq->tickets[slot] == cs35l41) {
		seq->tickets[slot] = NULL;
		cs35l41_order_remove_from_arrival_locked(slot);
	}
	if (was_state == CS35L41_ORDER_PENDING ||
	    was_state == CS35L41_ORDER_QUEUED ||
	    was_state == CS35L41_ORDER_EXECUTING) {
		cs35l41->order_state = CS35L41_ORDER_CANCELLED;
		/* R4.12-P4 MF-1: cancel any re-entry deferred
		 * during this ticket in the same critical section,
		 * so worker completion cannot resurrect it after
		 * teardown (completion also only re-registers
		 * from EXECUTING, see cs35l41_order_work_fn). */
		cs35l41->order_deferred_again = false;
	}
	if (seq->batch_active && seq->n_arrived == 0) {
		seq->batch_active = false;
		cancel_delayed_work(&seq->timeout_work);
	}
	arrived_after = seq->n_arrived;
	mutex_unlock(&cs35l41_order_lock);

	if (was_state != CS35L41_ORDER_NONE)
		dev_info(cs35l41->dev,
			 "R4.12-P4 ORDERFLUSH amp=%d gen=%u was_state=%d reason=%s arrived_after=%d\n",
			 slot + 1, gen, was_state, reason, arrived_after);
}

static void cs35l41_order_register(struct cs35l41_private *cs35l41)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	struct workqueue_struct *wq = NULL;
	bool have_wq;
	int refcount, mode;

	mutex_lock(&cs35l41_order_lock);
	have_wq = seq->wq != NULL;
	mutex_unlock(&cs35l41_order_lock);
	if (!have_wq) {
		wq = alloc_ordered_workqueue("cs35l41_order",
					     WQ_FREEZABLE | WQ_MEM_RECLAIM);
		if (!wq)
			dev_warn(cs35l41->dev,
				 "R4.12-P4 startup-order workqueue allocation failed; order modes fall back to inline\n");
	}
	mutex_lock(&cs35l41_order_lock);
	if (wq && !seq->wq) {
		seq->wq = wq;
		INIT_DELAYED_WORK(&seq->timeout_work,
				  cs35l41_order_timeout_fn);
		seq->timeout_inited = true;
	} else if (wq) {
		destroy_workqueue(wq);
	}
	seq->refcount++;
	have_wq = seq->wq != NULL;
	refcount = seq->refcount;
	mode = seq->global_mode;
	mutex_unlock(&cs35l41_order_lock);

	dev_info(cs35l41->dev,
		 "R4.12-P4 ORDER register amp=%d slot=%d refcount=%d wq=%d global_mode=%d\n",
		 cs35l41->order_slot + 1, cs35l41->order_slot, refcount,
		 have_wq ? 1 : 0, mode);
}

static void cs35l41_order_unregister(struct cs35l41_private *cs35l41)
{
	struct cs35l41_order_seq_state *seq = &cs35l41_order_seq;
	struct workqueue_struct *wq = NULL;
	bool was_timeout = false;
	bool last = false;
	int slot = cs35l41->order_slot;

	mutex_lock(&cs35l41_order_lock);
	if (slot >= 0 && slot < CS35L41_ORDER_AMPS &&
	    seq->tickets[slot] == cs35l41) {
		seq->tickets[slot] = NULL;
		cs35l41_order_remove_from_arrival_locked(slot);
	}
	if (cs35l41->order_state == CS35L41_ORDER_PENDING ||
	    cs35l41->order_state == CS35L41_ORDER_QUEUED ||
	    cs35l41->order_state == CS35L41_ORDER_EXECUTING)
		cs35l41->order_state = CS35L41_ORDER_CANCELLED;
	cs35l41->order_gone = true;
	if (seq->refcount > 0)
		seq->refcount--;
	if (seq->refcount == 0) {
		last = true;
		was_timeout = seq->timeout_inited;
		wq = seq->wq;
		seq->wq = NULL;
		seq->batch_active = false;
		seq->n_arrived = 0;
		memset(seq->tickets, 0, sizeof(seq->tickets));
		memset(seq->arrival_order, 0, sizeof(seq->arrival_order));
	}
	mutex_unlock(&cs35l41_order_lock);

	/* No sequencer lock held here: a running worker may need
	 * it for its validity checks/completion.  Waits for this
	 * instance's running ordered load (bounded by the load
	 * path waits) or dequeues its queued work unrun. */
	cancel_work_sync(&cs35l41->order_work);

	if (last && wq) {
		if (was_timeout)
			cancel_delayed_work_sync(&seq->timeout_work);
		destroy_workqueue(wq);
		mutex_lock(&cs35l41_order_lock);
		if (!seq->wq)
			seq->timeout_inited = false;
		mutex_unlock(&cs35l41_order_lock);
	}
	dev_info(cs35l41->dev,
		 "R4.12-P4 ORDER unregister amp=%d slot=%d last=%d\n",
		 slot + 1, slot, last ? 1 : 0);
}

/*
 * Control registers cached on hibernate entry and rewritten on
 * exit (stock cs35l41_ctl_cache_regs, .rodata 0x10c1b8:
 * 0x4c00,0x4c40,0x4c44,0x4c20,0x4c24,0x4c28,0x4c2c,0x4810,0x6c04,
 * 0x6000,0x2014,0x2018,0x3800,0x3804).
 */
static const unsigned int cs35l41_ctl_cache_regs[CS35L41_CTRL_CACHE_SIZE] = {
	CS35L41_DAC_PCM1_SRC,
	CS35L41_DSP1_RX1_SRC,
	CS35L41_DSP1_RX2_SRC,
	CS35L41_ASP_TX1_SRC,
	CS35L41_ASP_TX2_SRC,
	CS35L41_ASP_TX3_SRC,
	CS35L41_ASP_TX4_SRC,
	CS35L41_SP_FRAME_TX_SLOT,
	CS35L41_AMP_GAIN_CTRL,
	CS35L41_AMP_DIG_VOL_CTRL,
	CS35L41_PWR_CTRL1,
	CS35L41_PWR_CTRL2,
	CS35L41_BSTCVRT_VCTRL1,
	CS35L41_BSTCVRT_VCTRL2,
};

/*
 * Enter hibernate (stock cs35l41_hibernate_work, 0x101bd0):
 * cache the control registers, mask all IRQs, clear the DSP/AP
 * mailbox sticky bits, kick WAKESRC, send CSPL mailbox cmd 5
 * (HIBERNATE) and freeze the regmap cache.  Caller holds hb_lock.
 */
static int cs35l41_enter_hibernate(struct cs35l41_private *cs35l41)
{
	int i;

	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_STANDBY)
		return 0;

	/* R4.12-P4: hibernate freezes this core; a deferred
	 * ordered load for the pre-hibernate stream must not
	 * execute against the frozen part.  Sequencer lock is a
	 * leaf here (caller holds hb_lock). */
	cs35l41_order_flush(cs35l41, "hibernate_enter");

	for (i = 0; i < CS35L41_CTRL_CACHE_SIZE; i++)
		regmap_read(cs35l41->regmap, cs35l41_ctl_cache_regs[i],
			   &cs35l41->ctl_cache[i]);

	regmap_write(cs35l41->regmap, CS35L41_IRQ1_MASK1, 0xFFFFFFFF);
	if (cs35l41->irq > 0)
		disable_irq(cs35l41->irq);

	/* Reset DSP sticky bit */
	regmap_write(cs35l41->regmap, CS35L41_IRQ2_STATUS2,
	     1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT);

	/* Reset AP sticky bit */
	regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS2,
	     1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT);

	regmap_write(cs35l41->regmap, CS35L41_WAKESRC_CTL, 0x88);
	regmap_write(cs35l41->regmap, CS35L41_WAKESRC_CTL, 0x188);
	regmap_write(cs35l41->regmap, CS35L41_CSPL_MBOX_CMD_DRV,
	     CSPL_MBOX_CMD_HIBERNATE);

	regcache_cache_only(cs35l41->regmap, true);
	cs35l41->hibernate_state = CS35L41_HIBERNATE_STANDBY;
	/* R4.10-P3 startup_mode: hibernate entry is a full core
	 * power-down (cache-only, HIBERNATE mailbox cmd above),
	 * so a deferred cold RESUME does not survive it.  The
	 * next POST_PMU after hibernate exit takes the stock
	 * warm path.  (Hibernate is INCOMPATIBLE/disabled on
	 * the TB-J716F DT; this is lifecycle hygiene only.) */
	cs35l41->cold_pending_resume = false;

	return 0;
}

static void cs35l41_wait_for_pwrmgt_sts(struct cs35l41_private *cs35l41)
{
	unsigned int val = CS35L41_WR_PEND_STS_MASK;
	int i;

	/* Stock polls PWRMGT_STS up to 10 times with no sleep while
	 * the write-pending bit is set (exit_hibernate retry path).
	 */
	for (i = 0; i < 10; i++) {
		regmap_read(cs35l41->regmap, CS35L41_PWRMGT_STS, &val);
		if (!(val & CS35L41_WR_PEND_STS_MASK))
			break;
	}
}

/*
 * Exit hibernate (stock cs35l41_exit_hibernate, 0x103600):
 * refresh the ctl cache, go live, poll mailbox cmd 6
 * (OUT_OF_HIBERNATE) until CSPL status reads PAUSED (5 outer
 * retries of 10 polls, with the WAKESRC/PWRMGT_CTL kick between
 * retries), then drop the regcache region, rewrite the ctl
 * cache, run the full cs35l41_restore() (up to 5 attempts) and
 * re-enable the IRQ.  Caller holds hb_lock.  Does not touch
 * halo_booted, dsp.running/booted or calibration staging: the
 * hibernate state is the only state owned here.
 */
static int cs35l41_exit_hibernate(struct cs35l41_private *cs35l41)
{
	int i, ret = 0, retries;
	unsigned int status = 0;
	bool woke = false;
	unsigned int rx_slot = 0;
	bool rx_slot_valid = false;

	if (cs35l41->hibernate_state != CS35L41_HIBERNATE_STANDBY)
		return 0;

	for (i = 0; i < CS35L41_CTRL_CACHE_SIZE; i++)
		regmap_read(cs35l41->regmap, cs35l41_ctl_cache_regs[i],
			   &cs35l41->ctl_cache[i]);

	/* SP_FRAME_RX_SLOT is not in the ctl cache and the
	 * drop_region below invalidates its regcache entry, so
	 * with runtime-channel-switch capture the effective
	 * mixer-owned value from the cache now (still
	 * cache-only here, so no bus access to the hibernated
	 * part) and rewrite it after the drop below.
	 * cs35l41_restore() deliberately leaves RX slots alone
	 * in that mode.
	 */
	if (cs35l41->pdata.runtime_channel_switch &&
	    !regmap_read(cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
			 &rx_slot))
		rx_slot_valid = true;

	regcache_cache_only(cs35l41->regmap, false);

	for (retries = 5; retries > 0 && !woke; retries--) {
		int timeout;

		for (timeout = 10; timeout > 0 && !woke; timeout--) {
			regmap_write(cs35l41->regmap, CS35L41_CSPL_MBOX_CMD_DRV,
			     CSPL_MBOX_CMD_OUT_OF_HIBERNATE);
			usleep_range(1000, 1100);
			ret = regmap_read(cs35l41->regmap,
				CS35L41_CSPL_MBOX_STS, &status);
			if (ret < 0)
				dev_err(cs35l41->dev,
					"%s: dsp_mbox_2_cspl_mbox_sts_0x13004 read fail: %d\n",
					"cs35l41_exit_hibernate", ret);
			else if (status == CSPL_MBOX_STS_PAUSED)
				woke = true;
		}
		if (woke)
			break;

		dev_err(cs35l41->dev, "hibernate wake failed\n");
		cs35l41_wait_for_pwrmgt_sts(cs35l41);
		regmap_write(cs35l41->regmap, CS35L41_WAKESRC_CTL, 0x88);
		cs35l41_wait_for_pwrmgt_sts(cs35l41);
		regmap_write(cs35l41->regmap, CS35L41_WAKESRC_CTL, 0x188);
		cs35l41_wait_for_pwrmgt_sts(cs35l41);
		regmap_write(cs35l41->regmap, CS35L41_PWRMGT_CTL, 3);
	}

	/* Reset DSP sticky bit */
	regmap_write(cs35l41->regmap, CS35L41_IRQ2_STATUS2,
	     1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT);

	/* Reset AP sticky bit */
	regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS2,
	     1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT);

	cs35l41->hibernate_state = CS35L41_HIBERNATE_AWAKE;

	/* Invalidate cached values (the part reset them in hibernate)
	 * and rewrite the cached control registers.  Stock drops
	 * region 0..0x12008 here.
	 */
	regcache_drop_region(cs35l41->regmap, CS35L41_DEVID,
	     CS35L41_MIXER_NGATE_CH2_CFG);
	for (i = 0; i < CS35L41_CTRL_CACHE_SIZE; i++)
		regmap_write(cs35l41->regmap, cs35l41_ctl_cache_regs[i],
			   cs35l41->ctl_cache[i]);

	if (rx_slot_valid)
		regmap_write(cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
			     rx_slot);

	for (retries = 1; retries <= 5; retries++) {
		ret = cs35l41_restore(cs35l41);
		usleep_range(4000, 5000);
		if (!ret)
			break;
	}

	if (cs35l41->irq > 0)
		enable_irq(cs35l41->irq);

	return ret;
}

static void cs35l41_hibernate_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct cs35l41_private *cs35l41 =
		container_of(dwork, struct cs35l41_private, hibernate_work);

	mutex_lock(&cs35l41->hb_lock);
	cs35l41_enter_hibernate(cs35l41);
	mutex_unlock(&cs35l41->hb_lock);
}

/*
 * Hibernate DAPM event (stock cs35l41_hibernate, 0x103ec0):
 * POST_PMD queues the delayed hibernate entry, PRE_PMU wakes
 * the part again.  Gated on a running DSP, a non-INCOMPATIBLE
 * hibernate state and !hibernate_force_wake, so this is a
 * no-op in ASP mode and whenever DT does not enable hibernate.
 */
static int cs35l41_hibernate(struct snd_soc_dapm_widget *w,
	     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	int ret = 0;

	if (!cs35l41->dsp.running ||
	    cs35l41->hibernate_state == CS35L41_HIBERNATE_INCOMPATIBLE ||
	    cs35l41->hibernate_force_wake)
		return 0;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		cancel_delayed_work(&cs35l41->hibernate_work);
		mutex_lock(&cs35l41->hb_lock);
		ret = cs35l41_exit_hibernate(cs35l41);
		mutex_unlock(&cs35l41->hb_lock);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* Stock queues with a raw 500-jiffy delay via
		 * queue_delayed_work_on(8, wq, work, 500); keep the
		 * 500-tick delay, drop the _on(cpu=8) (no cpu8 here).
		 */
		if (cs35l41->hibernate_wq)
			queue_delayed_work(cs35l41->hibernate_wq,
			    &cs35l41->hibernate_work, 500);
		break;
	default:
		dev_err(cs35l41->dev, "Invalid event = 0x%x\n", event);
		ret = -EINVAL;
	}

	return ret;
}

static int cs35l41_hibernate_force_wake_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->hibernate_force_wake;

	return 0;
}

/*
 * Hibernate Force Wake (stock cs35l41_hibernate_force_wake_put,
 * 0x1023c0): turning it on while STANDBY wakes the part now;
 * turning it off while AWAKE (or NOT_LOADED with a running DSP)
 * and the amp is globally disabled re-queues hibernate entry
 * (stock raw 25-jiffy delay).  In INCOMPATIBLE state (or
 * NOT_LOADED without a running DSP) stock leaves the flag alone.
 */
static int cs35l41_hibernate_force_wake_put(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	bool old = cs35l41->hibernate_force_wake;
	bool new_val = ucontrol->value.integer.value[0] != 0;
	unsigned int pwr_ctrl1 = 0;

	regmap_read(cs35l41->regmap, CS35L41_PWR_CTRL1, &pwr_ctrl1);

	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_STANDBY) {
		cs35l41->hibernate_force_wake = new_val;
		if (new_val && new_val != old) {
			cancel_delayed_work(&cs35l41->hibernate_work);
			mutex_lock(&cs35l41->hb_lock);
			cs35l41_exit_hibernate(cs35l41);
			mutex_unlock(&cs35l41->hb_lock);
		}
	} else if (cs35l41->hibernate_state == CS35L41_HIBERNATE_AWAKE ||
	    (cs35l41->hibernate_state == CS35L41_HIBERNATE_NOT_LOADED &&
	     cs35l41->dsp.running)) {
		cs35l41->hibernate_force_wake = new_val;
		if (!new_val && new_val != old &&
		    !(pwr_ctrl1 & CS35L41_GLOBAL_EN_MASK) &&
		    cs35l41->hibernate_wq)
			queue_delayed_work(cs35l41->hibernate_wq,
			    &cs35l41->hibernate_work, 25);
	}

	return 0;
}

/*
 * System suspend/resume for the I2C and SPI bus drivers (both
 * mirror these helpers).  Stock Lenovo has no bus PM callbacks
 * (hibernate is DAPM-driven there); these callbacks only enter/
 * exit hibernate when hibernate is enabled (state !=
 * INCOMPATIBLE) and the DSP is running, so they are no-ops in
 * ASP mode and whenever DT does not set cirrus,hibernate-enable.
 * Both are idempotent against the DAPM Hibernate widget events
 * via the hibernate_state checks in enter/exit.
 */
int cs35l41_suspend(struct cs35l41_private *cs35l41)
{
	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_INCOMPATIBLE ||
	    !cs35l41->dsp.running)
		return 0;

	cancel_delayed_work(&cs35l41->hibernate_work);
	mutex_lock(&cs35l41->hb_lock);
	cs35l41_enter_hibernate(cs35l41);
	mutex_unlock(&cs35l41->hb_lock);

	return 0;
}

int cs35l41_resume(struct cs35l41_private *cs35l41)
{
	int ret = 0;

	if (cs35l41->hibernate_state != CS35L41_HIBERNATE_STANDBY)
		return 0;

	cancel_delayed_work(&cs35l41->hibernate_work);
	mutex_lock(&cs35l41->hb_lock);
	ret = cs35l41_exit_hibernate(cs35l41);
	mutex_unlock(&cs35l41->hb_lock);

	return ret;
}

static int cs35l41_halo_booted_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->halo_booted;

	return 0;
}

static int cs35l41_halo_booted_put(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	cs35l41->halo_booted = ucontrol->value.integer.value[0];

	return 0;
}

static int cs35l41_dsp_rate_prewrite_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.rate_prewrite ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_rate_prewrite_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.rate_prewrite = v;
	dev_info(cs35l41->dev,
		"DSP debug rate_prewrite=%ld (applies next DSP power-up)\n", v);
	return 0;
}

static int cs35l41_dsp_resume_ack_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp_resume_ack_ms;

	return 0;
}

static int cs35l41_dsp_resume_ack_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 5 && v != 20)
		return -EINVAL;
	cs35l41->dsp_resume_ack_ms = v;
	dev_info(cs35l41->dev,
		"DSP debug resume_ack_ms=%ld (applies next DSP power-up)\n", v);
	return 0;
}

/* R4.10-P3 startup_mode */
static int cs35l41_dsp_startup_mode_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp_startup_mode;

	return 0;
}

/*
 * R4.10-P3 startup_mode: 0 = stock (exact pre-R4.10 Lenovo
 * flow, default), 1 = defer cold RESUME to the next stream
 * start, 2 = PAUSE-first on cold (PROTOCOL-UNCONFIRMED for
 * Lenovo CSPL firmware, see the send-site comment in
 * cs35l41_dsp_load_ev).  Changing the mode abandons any
 * pending deferred RESUME (cleared + logged below) so a
 * stale pending flag can never gate a later stock cycle;
 * the next cold load under the new mode re-arms it.
 */
static int cs35l41_dsp_startup_mode_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];
	bool was_pending = cs35l41->cold_pending_resume;

	if (v < 0 || v > 2)
		return -EINVAL;
	cs35l41->dsp_startup_mode = v;
	cs35l41->cold_pending_resume = false;
	dev_info(cs35l41->dev,
		 "DSP debug startup_mode=%ld (applies next DSP power-up) pending_resume_cleared=%d\n",
		 v, was_pending ? 1 : 0);
	return 0;
}

static int cs35l41_dsp_w1_prewrite_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.w1_prewrite ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_w1_prewrite_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.w1_prewrite = v;
	dev_info(cs35l41->dev,
		"DSP debug w1_prewrite=%ld (applies next DSP power-up)\n", v);
	return 0;
}

static int cs35l41_dsp_none_handshake_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.none_handshake ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_none_handshake_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.none_handshake = v;
	dev_info(cs35l41->dev,
		"DSP debug none_handshake=%ld (applies next DSP power-up)\n", v);
	return 0;
}

static int cs35l41_dsp_fs_running_gate_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.fs_running_gate ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_fs_running_gate_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.fs_running_gate = v;
	dev_info(cs35l41->dev,
		"DSP debug fs_running_gate=%ld (applies next DSP power-up)\n", v);
	return 0;
}

static int cs35l41_dsp_state_poll_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.state_poll ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_state_poll_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.state_poll = v;
	dev_info(cs35l41->dev,
		"DSP debug state_poll=%ld (applies next DSP power-up)\n", v);
	return 0;
}

/* R4.12-P5: runtime-phase gate only.  0 = early window only
 * (stops at window end as pre-R4.11); 1 (default) = runtime
 * active iff state_poll==1 && runtime_poll==1.  Never touches
 * the early window or the cancel pairing in dsp_load_ev. */
static int cs35l41_dsp_runtime_poll_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] =
		cs35l41->dsp.state_poll_runtime_poll ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_runtime_poll_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.state_poll_runtime_poll = v;
	dev_info(cs35l41->dev,
		"DSP debug runtime_poll=%ld (applies next DSP power-up; early window unchanged)\n",
		v);
	return 0;
}

static int cs35l41_dsp_dc_fix_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.dc_fix ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_dc_fix_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.dc_fix = v;
	dev_info(cs35l41->dev,
		"DSP debug dc_fix=%ld (applies next IRQ1_STATUS2 bit21)\n", v);
	return 0;
}

static int cs35l41_dsp_pll_force_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.pll_force ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_pll_force_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];
	int ret;

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.pll_force = v;
	cs35l41->dsp.pll_force_pushed = true;
	/* Apply immediately (not only at the next set_sysclk):
	 * machine-init set_sysclk already ran at bind and its
	 * extclk_freq!=0 early-return makes hw_params a no-op in
	 * cycle 1, and the HAL-init preload RESUME runs before
	 * any hw_params at all.  Immediate apply (cache+HW via
	 * the helper; cache-only while hibernating, re-applied
	 * by restore on wake) makes the pushed value effective
	 * before the first stream/preload.  Push while idle. */
	ret = cs35l41_pll_force_apply(cs35l41);
	dev_info(cs35l41->dev,
		"DSP debug pll_force=%ld source=runtime applied=%d (immediate + every PLL programming site)\n",
		v, ret);
	return ret;
}

/* R4.8: read-only build-variant export.  Returns the
 * compile-time CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT value
 * (independent of the writable DSP Debug Pll Force kcontrol;
 * this entry's put is the read-only cs35l41_status_put,
 * -EPERM), so experiment tooling can report which
 * PLL_FORCE_EN variant a build is without inferring it from
 * register state. */
static int cs35l41_dsp_pll_force_build_get(struct snd_kcontrol *kcontrol,
					   struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] =
		IS_ENABLED(CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT) ? 1 : 0;
	return 0;
}

static int cs35l41_dsp_virt2_read_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.virt2_read ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_virt2_read_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.virt2_read = v;
	dev_info(cs35l41->dev,
		"DSP debug virt2_read=%ld (VIRT2 payload + late observation + HALO liveness reads)\n", v);
	return 0;
}

/* R4.10-P2 ready_mode */
static int cs35l41_dsp_ready_mode_get(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.ready_mode ? 1 : 0;

	return 0;
}

static int cs35l41_dsp_ready_mode_put(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	cs35l41->dsp.ready_mode = v;
	dev_info(cs35l41->dev,
		"DSP debug ready_mode=%ld (applies next DSP power-up)\n", v);
	return 0;
}

/* R4.12-P4 startup_order */
static int cs35l41_dsp_startup_order_get(struct snd_kcontrol *kcontrol,
					 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp_startup_order;

	return 0;
}

/*
 * R4.12-P4 startup_order: 0 = auto (R4.11 natural inline
 * order, default), 1 = SPK1->2->3->4, 2 = SPK4->3->2->1,
 * 3 = SPK2->4->1->3.  The per-instance value is what this
 * control reads back; any instance's put also updates the
 * shared sequencer mode (the exp tool pushes the same value
 * to all four amps), which is latched as batch_mode by the
 * first arrival of each batch, so a change mid-batch applies
 * to the next batch only.  Instances with unknown DT slot
 * (order_slot < 0, not this platform) never defer.
 */
static int cs35l41_dsp_startup_order_put(struct snd_kcontrol *kcontrol,
					 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];
	bool batch_active;

	if (v < 0 || v > 3)
		return -EINVAL;
	cs35l41->dsp_startup_order = v;
	mutex_lock(&cs35l41_order_lock);
	cs35l41_order_seq.global_mode = v;
	batch_active = cs35l41_order_seq.batch_active;
	mutex_unlock(&cs35l41_order_lock);
	dev_info(cs35l41->dev,
		 "DSP debug startup_order=%ld amp=%d (applies next batch) batch_active=%d\n",
		 v, cs35l41->order_slot + 1, batch_active ? 1 : 0);
	return 0;
}

static int cs35l41_dsp_mute_gate_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.mute_gate ? 1 : 0;

	return 0;
}

/*
 * R4.8 final: writing 0 (open) is FORBIDDEN in this build.  The
 * gate is permanently closed -- this put is the single userspace
 * entry point for the gate, so rejecting here means no userspace
 * path (tinymix, mixer ctl, exp tool copies) can open it.  A 0
 * write is rejected with -EPERM, logged once per device, and
 * the gate stays closed (readback always 1: the field is set
 * true at init and can never become false).  Writing 1 remains
 * OK and idempotent.  Enforcement itself (blocking/force-muted
 * funnel, ASP unaffected) is unchanged. */
static int cs35l41_dsp_mute_gate_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	long v = ucontrol->value.integer.value[0];

	if (v != 0 && v != 1)
		return -EINVAL;
	if (v == 0) {
		if (!cs35l41->dsp.mute_gate_release_logged) {
			cs35l41->dsp.mute_gate_release_logged = true;
			dev_warn(cs35l41->dev,
				 "mute gate release disabled in this build: gate held closed\n");
		}
		return -EPERM;
	}
	cs35l41->dsp.mute_gate = true;
	cs35l41->dsp.mute_gate_blocked = false;
	dev_info(cs35l41->dev,
		"DSP debug mute_gate=1 (CLOSED: DSP-path unmute blocked)\n");
	return 0;
}

/*
 * Read-only DSP/amp status controls.  These exist so a DSP
 * bring-up test can read state with tinymix without writing any
 * mixer control first (writing e.g. DSP Booted or a coeff
 * control can itself disturb the state under test).  All puts
 * return -EPERM via cs35l41_status_put().  Gets are lock-free
 * reads of already-published state, like cs35l41_halo_booted_get();
 * the CSPL status get is the only one that touches the bus, and
 * only while the DSP is running and not hibernating (otherwise
 * it returns the last cached status, 255 = unknown).
 */
static int cs35l41_status_put(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	return -EPERM;
}

static int cs35l41_dsp_booted_status_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.booted;

	return 0;
}

static int cs35l41_dsp_running_status_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.running;

	return 0;
}

static int cs35l41_dsp_fw_index_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	/* Index into the existing DSP1 Firmware enum (0 = protection,
	 * 1 = calibration on this DT); the enum control itself and
	 * debugfs wmfw_file_name give the firmware names.
	 */
	ucontrol->value.integer.value[0] = cs35l41->dsp.fw;

	return 0;
}

static int cs35l41_cspl_status_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	unsigned int sts;
	int ret = 0;

	if (cs35l41->dsp.running &&
	    cs35l41->hibernate_state != CS35L41_HIBERNATE_STANDBY) {
		ret = regmap_read(cs35l41->regmap, CS35L41_CSPL_MBOX_STS, &sts);
		if (!ret && sts <= CSPL_MBOX_STS_HIBERNATE)
			cs35l41->cspl_sts_last = sts;
	}

	/* 0=RUNNING, 1=PAUSED, 2=RDY_FOR_REINIT, 3=HIBERNATE, 255=unknown */
	if (cs35l41->cspl_sts_last >= 0 &&
	    cs35l41->cspl_sts_last <= CSPL_MBOX_STS_HIBERNATE)
		ucontrol->value.integer.value[0] = cs35l41->cspl_sts_last;
	else
		ucontrol->value.integer.value[0] = 255;

	return 0;
}

static int cs35l41_cal_staging_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &cs35l41->dsp;
	int mask = 0;

	/* Staging bitmask: bit0 CAL_R, bit1 CAL_STATUS,
	 * bit2 CAL_CHECKSUM, bit3 CAL_AMBIENT pending a push.
	 */
	if (dsp->cal_z_valid)
		mask |= 0x01;
	if (dsp->cal_status_valid)
		mask |= 0x02;
	if (dsp->cal_chksum_valid)
		mask |= 0x04;
	if (dsp->ambient_valid)
		mask |= 0x08;

	ucontrol->value.integer.value[0] = mask;

	return 0;
}

static int cs35l41_cal_pushed_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->dsp.cal_pushed;

	return 0;
}

static int cs35l41_amp_fault_count_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->fault_count;

	return 0;
}

static int cs35l41_amp_last_fault_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	/* See the CS35L41_FAULT_* codes above cs35l41_irq(). */
	ucontrol->value.integer.value[0] = cs35l41->fault_last_code;

	return 0;
}

static int cs35l41_hibernate_state_get(struct snd_kcontrol *kcontrol,
	     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->hibernate_state;

	return 0;
}

/*
 * Registry of probed CS35L41 instances, used to handle a reset
 * GPIO shared by several amps.  On this platform all four amps
 * share one reset line (DT reset-gpios, GPIO131), so pulsing it
 * for one amp resets every chip.  Instances register at the end
 * of a successful probe and unregister on remove.
 *
 * Stock behaviour, for contrast: stock probe takes the GPIO with
 * devm_gpiod_get_optional() (-EBUSY, "shared reset", for every amp
 * but the first) and stock cs35l41_amp_reset() then only acts on
 * the requesting instance: a non-owner does nothing at all
 * ("Reset GPIO is not configured"), and the owner pulses the line
 * and clears only its own halo_booted, leaving the other chips
 * reset in hardware but still marked booted in software.  That
 * stale state is the batch49 permanent-mute failure mode.
 *
 * This group handling is a deliberate local deviation for the
 * four-amp shared-reset layout.  Sharing is detected from DT
 * (instances whose reset-gpios resolves to the same GPIO number),
 * never from a hard-coded GPIO number, so devices with private
 * reset GPIOs keep the single-instance behaviour below.
 */
#define CS35L41_MAX_RESET_INSTANCES 16

static struct cs35l41_private *
cs35l41_reset_registry[CS35L41_MAX_RESET_INSTANCES];
static DEFINE_MUTEX(cs35l41_reset_lock);

static int cs35l41_reset_gpio_number(struct cs35l41_private *cs35l41)
{
	if (!cs35l41->dev || !cs35l41->dev->of_node)
		return -ENOENT;

	return of_get_named_gpio(cs35l41->dev->of_node,
				 "reset-gpios", 0);
}

static void cs35l41_reset_register(struct cs35l41_private *cs35l41)
{
	int i;

	mutex_lock(&cs35l41_reset_lock);
	for (i = 0; i < CS35L41_MAX_RESET_INSTANCES; i++) {
		if (cs35l41_reset_registry[i] == cs35l41)
			break;
		if (!cs35l41_reset_registry[i]) {
			cs35l41_reset_registry[i] = cs35l41;
			dev_info(cs35l41->dev,
				 "Registered for shared-reset group (gpio=%d)\n",
				 cs35l41_reset_gpio_number(cs35l41));
			break;
		}
	}
	mutex_unlock(&cs35l41_reset_lock);

	/* R4.12-P4: register with the shared startup-order
	 * sequencer at the same probe-end point (refcounted
	 * shared workqueue creation; see cs35l41_order_register). */
	cs35l41_order_register(cs35l41);

	if (i == CS35L41_MAX_RESET_INSTANCES)
		dev_warn(cs35l41->dev,
			 "Shared-reset registry full; group reset limited\n");
}

void cs35l41_reset_unregister(struct cs35l41_private *cs35l41)
{
	int i;

	mutex_lock(&cs35l41_reset_lock);
	for (i = 0; i < CS35L41_MAX_RESET_INSTANCES; i++) {
		if (cs35l41_reset_registry[i] == cs35l41) {
			cs35l41_reset_registry[i] = NULL;
			break;
		}
	}
	mutex_unlock(&cs35l41_reset_lock);

	/* R4.12-P4: counterpart of the register hook above;
	 * cancels this instance's ordered work synchronously
	 * and destroys the shared workqueue on the last
	 * instance.  Called from both transport remove paths
	 * before component unregistration, so no ordered worker
	 * can touch this instance (or its DAPM widget snapshot)
	 * after remove proceeds. */
	cs35l41_order_unregister(cs35l41);
}

/*
 * Per-instance tail of the stock cs35l41_amp_reset() sequence:
 * wait for OTP_BOOT_DONE, sync the register cache, re-apply the
 * DSP clock/core-control steps, then at most 5 attempts of the
 * full cs35l41_restore() body (errata patches, OTP unpack,
 * platform-data re-application and cached stream/clock values;
 * stock cs35l41_restore(), 0x102c18).  Firmware is reloaded
 * lazily on the next DSP1 power-up because halo_booted was
 * cleared for every group member.  Restore does not touch
 * hibernate state or calibration staging.
 */
static int cs35l41_amp_reset_member_restore(
	struct cs35l41_private *cs35l41)
{
	int ret = 0, attempt, timeout;
	unsigned int val = 0;

	/* R4.6: a fault reset must not leave a state poll sampling
	 * across the reset pulse. */
	wm_adsp_state_poll_cancel(&cs35l41->dsp);

	timeout = 100;
	do {
		if (timeout == 0) {
			dev_err(cs35l41->dev,
				"Timeout waiting for OTP_BOOT_DONE\n");
			ret = -EBUSY;
			goto out;
		}
		usleep_range(1000, 1100);
		regmap_read(cs35l41->regmap, CS35L41_IRQ1_STATUS4, &val);
		timeout--;
	} while (!(val & CS35L41_OTP_BOOT_DONE));

	/* R4.8 mute gate: regcache_sync() below replays every
	 * cached non-volatile register to hardware after the
	 * reset pulse.  If the gate is blocking, first scrub the
	 * cache entries for both mute fields to their muted
	 * values (cache-only writes, no bus access) so the sync
	 * itself can never replay an unmuted state behind the
	 * closed gate; cs35l41_restore() then re-asserts mute on
	 * its tail as well. */
	if (cs35l41_mute_gate_blocking(cs35l41)) {
		regcache_cache_only(cs35l41->regmap, true);
		cs35l41_mute_gate_force_muted(cs35l41);
		regcache_cache_only(cs35l41->regmap, false);
	}
	/* R4.10 P4: scrub the cached PLL_CLK_CTRL bit16 to the
	 * effective value (cache-only window, like the mute scrub
	 * above) so the regcache_sync() replay below can never
	 * resurrect 0x10370 after a reset pulse when effective
	 * force is 0.  cs35l41_restore()/set_pdata re-applies the
	 * same mask to hardware right after the sync. */
	regcache_cache_only(cs35l41->regmap, true);
	cs35l41_pll_force_apply(cs35l41);
	regcache_cache_only(cs35l41->regmap, false);
	regcache_sync(cs35l41->regmap);
	regmap_update_bits(cs35l41->regmap, CS35L41_DSP_CLK_CTRL,
			   0x3, 0x2);
	regmap_update_bits(cs35l41->regmap,
			   CS35L41_DSP1_CCM_CORE_CTRL, 0x200, 0x200);
	regmap_update_bits(cs35l41->regmap, CS35L41_DSP_CLK_CTRL,
			   0x3, 0x3);

	for (attempt = 1; attempt <= 5; attempt++) {
		ret = cs35l41_restore(cs35l41);
		usleep_range(4000, 5000);
		dev_info(cs35l41->dev,
			 "cs35l41_restore attempt %d ret %d\n",
			 attempt, ret);
		if (!ret)
			break;
	}

out:
	return ret;
}

/*
 * Serialised group amp reset.  Any group member may request the
 * reset; the whole operation runs under cs35l41_reset_lock, all
 * members are prepared together, the shared line is pulsed
 * exactly once by the member that owns the GPIO descriptor, and
 * OTP/regcache handling then runs per member.  Every member's
 * halo_booted/dsp state is cleared up front, so no instance can
 * be left believing it is still booted after the shared pulse.
 * If no group member owns the line (owner probe failed or has
 * not registered yet), the states are still cleared -- the next
 * DSP1 power-up reloads firmware -- and -ENODEV is returned.
 * With no DT reset-gpios the group is just the requesting amp.
 *
 * Lock ordering contract: cs35l41_reset_lock is always taken
 * first and each member's dsp.pwr_lock is then taken alone --
 * never nested across members -- so the order is strictly
 * reset_lock -> pwr_lock.  No path takes reset_lock while
 * holding a pwr_lock (wm_halo_event()/coeff controls take
 * pwr_lock only), so this cannot deadlock against a concurrent
 * DSP power event.  hb_lock is only ever taken as a leaf under
 * pwr_lock (hibernate exit in the prepare phase below); no path
 * takes pwr_lock while holding hb_lock.  Remove is also safe: it cancels
 * restart_work synchronously before cs35l41_reset_unregister(),
 * and never takes pwr_lock, so a member lock cannot be taken
 * on a freed instance and cancel cannot wait on a lock held
 * across an unregister.
 */
static int cs35l41_amp_reset(struct cs35l41_private *cs35l41)
{
	struct cs35l41_private *group[CS35L41_MAX_RESET_INSTANCES + 1];
	struct cs35l41_private *pulse_owner = NULL;
	struct gpio_desc *reset_gpio = NULL;
	int gpio_num, n = 0, i, ret = 0, member_ret;

	gpio_num = cs35l41_reset_gpio_number(cs35l41);

	dev_info(cs35l41->dev,
		 "AMP reset requested (halo_booted=%d running=%d gpio=%d)\n",
		 cs35l41->halo_booted, cs35l41->dsp.running, gpio_num);

	mutex_lock(&cs35l41_reset_lock);

	group[n++] = cs35l41;
	if (gpio_num >= 0) {
		for (i = 0; i < CS35L41_MAX_RESET_INSTANCES; i++) {
			struct cs35l41_private *member =
				cs35l41_reset_registry[i];

			if (!member || member == cs35l41)
				continue;
			/* Recompute at reset time rather than trusting
			 * the registration-time value.
			 */
			if (cs35l41_reset_gpio_number(member) == gpio_num)
				group[n++] = member;
		}
	}

	for (i = 0; i < n; i++) {
		if (group[i]->reset_gpio) {
			reset_gpio = group[i]->reset_gpio;
			pulse_owner = group[i];
			break;
		}
	}

	dev_info(cs35l41->dev,
		 "AMP reset group size=%d pulse_owner=%d\n",
		 n, reset_gpio != NULL);

	for (i = 0; i < n; i++) {
		struct cs35l41_private *member = group[i];

		/* One member's pwr_lock at a time (see locking
		 * contract above): state clearing and cache-only
		 * entry must not race wm_halo_event() for this dsp.
		 */
		mutex_lock(&member->dsp.pwr_lock);

		/* Wake a hibernating member first (cache-only off, mailbox
		 * wake, ctl-cache rewrite, full restore, IRQ re-enable).
		 * This balances the IRQ disable from hibernate entry and
		 * leaves hibernate_state at AWAKE without touching
		 * halo_booted/dsp.running or calibration staging, which the
		 * reset sequence below then clears/reloads consistently.
		 * Lock order here is reset_lock -> pwr_lock -> hb_lock.
		 */
		if (member->hibernate_state == CS35L41_HIBERNATE_STANDBY) {
			mutex_lock(&member->hb_lock);
			cs35l41_exit_hibernate(member);
			mutex_unlock(&member->hb_lock);
		}

		if (member->irq > 0)
			disable_irq(member->irq);

		member->halo_booted = false;
		member->dsp.booted = false;
		member->dsp.running = false;
		member->cspl_sts_last = -1;
		/* R4.10-P3 startup_mode: amp reset reloads the
		 * firmware on the next DSP1 power-up, so any
		 * deferred cold RESUME is abandoned (all group
		 * members, like the state cleared above). */
		member->cold_pending_resume = false;
		/* R4.12-P4: same for any pending/queued ordered
		 * load ticket of this member.  Sequencer lock is
		 * a leaf under pwr_lock here (no path holds it
		 * while taking pwr_lock), so this cannot cycle. */
		cs35l41_order_flush(member, "amp_reset");

		if (reset_gpio) {
			regcache_cache_only(member->regmap, true);
			regcache_mark_dirty(member->regmap);
		}

		mutex_unlock(&member->dsp.pwr_lock);
	}

	if (reset_gpio) {
		/* Single shared pulse, under the owner's pwr_lock
		 * alone.  Every member was already prepared above
		 * (state cleared, cache-only), so the pulse cannot
		 * leave a member believing it is still booted.
		 */
		mutex_lock(&pulse_owner->dsp.pwr_lock);
		gpiod_set_value_cansleep(reset_gpio, 0);
		usleep_range(2000, 2100);
		gpiod_set_value_cansleep(reset_gpio, 1);
		usleep_range(2000, 2100);
		mutex_unlock(&pulse_owner->dsp.pwr_lock);
	} else {
		dev_warn(cs35l41->dev,
			"No reset GPIO owner in group; cleared %d instance(s)\n",
			 n);
		ret = -ENODEV;
	}

	if (reset_gpio) {
		for (i = 0; i < n; i++) {
			struct cs35l41_private *member = group[i];

			/* Restore this member under its own pwr_lock,
			 * released before moving to the next member.
			 * The sleeps in the restore tail therefore run
			 * under this member's pwr_lock, as firmware
			 * loading already does in boot_work.
			 */
			mutex_lock(&member->dsp.pwr_lock);
			regcache_cache_only(member->regmap, false);
			member_ret = cs35l41_amp_reset_member_restore(member);
			mutex_unlock(&member->dsp.pwr_lock);
			if (member_ret && !ret)
				ret = member_ret;
		}
	}

	for (i = 0; i < n; i++) {
		if (group[i]->irq > 0)
			enable_irq(group[i]->irq);
	}

	mutex_unlock(&cs35l41_reset_lock);

	dev_info(cs35l41->dev,
		 "AMP reset done ret=%d group=%d halo_booted=%d\n",
		 ret, n, cs35l41->halo_booted);
	return ret;
}

static void cs35l41_restart_work(struct work_struct *work)
{
	struct cs35l41_private *cs35l41 =
		container_of(work, struct cs35l41_private, restart_work);
	int ret = cs35l41_amp_reset(cs35l41);

	dev_info(cs35l41->dev, "AMP restart finished ret=%d\n", ret);
}

static int cs35l41_amp_reset_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = 0;
	return 0;
}

static int cs35l41_amp_reset_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	if (ucontrol->value.integer.value[0]) {
		dev_info(cs35l41->dev, "AMP Reset requested via mixer\n");
		schedule_work(&cs35l41->restart_work);
	}
	return 0;
}

static const char *cs35l41_fast_switch_text[] = {
	"spk1_playback_delta.txt", "spk1_voice_delta.txt",
	"spk2_playback_delta.txt", "spk2_voice_delta.txt",
	"rcv_voice_delta.txt",
};

static int cs35l41_fast_switch_en_get(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->fast_switch_en;

	return 0;
}

static int cs35l41_do_fast_switch(struct cs35l41_private *cs35l41)
{
	char val_str[CS35L41_BUFSIZE];
	const char *fw_name;
	const struct firmware *fw;
	int ret;
	unsigned int i, j, k;
	s32 data_ctl_len, val;
	__be32 *data_ctl_buf, cmd_ctl, st_ctl;
	bool fw_running = false;
	int upd_ret = 0, cmd_ret = 0, state_ret = 0;
	unsigned int state_attempts = 0;

	data_ctl_buf = NULL;

	fw_name = cs35l41->fast_switch_names[cs35l41->fast_switch_file_idx];
	dev_dbg(cs35l41->dev, "fw_name:%s\n", fw_name);
	ret = request_firmware(&fw, fw_name, cs35l41->dev);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Failed to request firmware:%s\n",
			fw_name);
		return -EIO;
	}

	/* Parse number of data in file */
	for (i = 0, j = 0; (char)fw->data[i] != ','; i++) {
		if ((char)fw->data[i] == ' ') {
			/* Skip white space */
		} else {
			/* fw->data[i] must be numerical digit */
			if (j < CS35L41_BUFSIZE - 1) {
				val_str[j] = fw->data[i];
				j++;
			} else {
				dev_err(cs35l41->dev, "Invalid input\n");
				ret = -EINVAL;
				goto exit;
			}
		}
	}
	i++; /* points to beginning of next number */
	val_str[j] = '\0';
	ret = kstrtos32(val_str, 10, &data_ctl_len);
	if (ret < 0) {
		dev_err(cs35l41->dev, "kstrtos32 failed (%d) val_str:%s\n", ret,
			val_str);
		goto exit;
	}

	dev_dbg(cs35l41->dev, "data_ctl_len:%u\n", data_ctl_len);

	data_ctl_buf = kcalloc(1, data_ctl_len * sizeof(s32), GFP_KERNEL);
	if (!data_ctl_buf) {
		ret = -ENOMEM;
		goto exit;
	}

	data_ctl_buf[0] = cpu_to_be32(data_ctl_len);

	/* i continues from end of previous loop */
	for (j = 0, k = 1; i <= fw->size; i++) {
		if (i == fw->size || (char)fw->data[i] == ',') {
			/*
			 * Reached end of parameter
			 * delimited either by ',' or end of file
			 * Parse number and write parameter
			 */
			val_str[j] = '\0';
			ret = kstrtos32(val_str, 10, &val);
			if (ret < 0) {
				dev_err(cs35l41->dev,
					"kstrtos32 failed (%d) val_str:%s\n",
					ret, val_str);
				goto exit;
			}
			data_ctl_buf[k] = cpu_to_be32(val);
			j = 0;
			k++;
		} else if ((char)fw->data[i] == ' ') {
			/* Skip white space */
		} else {
			/* fw->data[i] must be numerical digit */
			if (j < CS35L41_BUFSIZE - 1) {
				val_str[j] = fw->data[i];
				j++;
			} else {
				dev_err(cs35l41->dev, "Invalid input\n");
				ret = -EINVAL;
				goto exit;
			}
		}
	}

	upd_ret = wm_adsp_write_ctl(&cs35l41->dsp, "CSPL_UPDATE_PARAMS_CONFIG",
			  data_ctl_buf, data_ctl_len * sizeof(s32));
	if (upd_ret) {
		/* Firmware coeff controls do not exist (e.g. firmware not
		 * loaded yet) or the bus write failed: do not silently
		 * continue to CSPL_COMMAND.  fast_switch_en stays cached
		 * by the caller like stock, but the failure is logged. */
		dev_err(cs35l41->dev,
			"fast-switch UPDATE_PARAMS_CONFIG write failed: file=%s idx=%u len=%d ret=%d running=%d fs_running_gate=%d\n",
			fw_name, cs35l41->fast_switch_file_idx, data_ctl_len,
			upd_ret, cs35l41->dsp.running,
			cs35l41->dsp.fs_running_gate ? 1 : 0);
		ret = upd_ret;
		goto exit;
	}

	dev_dbg(cs35l41->dev, "Wrote %u reg for CSPL_UPDATE_PARAMS_CONFIG\n",
		data_ctl_len);

#ifdef DEBUG
	wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_UPDATE_PARAMS_CONFIG",
			 data_ctl_buf, data_ctl_len * sizeof(s32));
	dev_dbg(cs35l41->dev, "read CSPL_UPDATE_PARAMS_CONFIG:\n");
	for (i = 0; i < data_ctl_len; i++)
		dev_dbg(cs35l41->dev, "%u\n", be32_to_cpu(data_ctl_buf[i]));
#endif
	cmd_ctl = cpu_to_be32(CSPL_CMD_UPDATE_PARAM);
	cmd_ret = wm_adsp_write_ctl(&cs35l41->dsp, "CSPL_COMMAND", &cmd_ctl,
				    sizeof(s32));
	if (cmd_ret) {
		dev_err(cs35l41->dev,
			"fast-switch CSPL_COMMAND write failed: file=%s idx=%u ret=%d running=%d fs_running_gate=%d\n",
			fw_name, cs35l41->fast_switch_file_idx, cmd_ret,
			cs35l41->dsp.running,
			cs35l41->dsp.fs_running_gate ? 1 : 0);
		ret = cmd_ret;
		goto exit;
	}

	/* Verify CSPL COMMAND */
	st_ctl = cpu_to_be32(-1);
	for (i = 0; i < 5; i++) {
		state_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_STATE",
					     &st_ctl, sizeof(s32));
		state_attempts = i + 1;
		if (state_ret == 0 && be32_to_cpu(st_ctl) == CSPL_ST_RUNNING) {
			dev_dbg(cs35l41->dev,
				"CSPL STATE == RUNNING (%u attempt)\n", i);
			fw_running = true;
			break;
		}

		usleep_range(100, 110);
	}

	dev_info(cs35l41->dev,
		 "fast-switch download: file=%s idx=%u len=%d upd_ret=%d "
		 "cmd_ret=%d cspl_state=0x%x(%d) attempts=%u running=%d "
		 "fw_running=%d\n",
		 fw_name, cs35l41->fast_switch_file_idx, data_ctl_len,
		 upd_ret, cmd_ret, be32_to_cpu(st_ctl), state_ret,
		 state_attempts, cs35l41->dsp.running, fw_running ? 1 : 0);

	if (!fw_running) {
		dev_err(cs35l41->dev,
			"CSPL_STATE (%d) is not running (state_ret=%d, file=%s idx=%u)\n",
			st_ctl, state_ret, fw_name,
			cs35l41->fast_switch_file_idx);
		ret = -1;
		goto exit;
	}
exit:
	kfree(data_ctl_buf);
	release_firmware(fw);
	return ret;
}

static int cs35l41_fast_switch_en_put(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	bool en = ucontrol->value.integer.value[0];
	bool gate_open;
	int ret = 0;

	/*
	 * Stock cs35l41_fast_switch_en_put downloads the currently
	 * selected delta file on a 0 -> non-0 transition.  LOS24
	 * added a gate on dsp.running so enabling fast-switch while
	 * in ASP mode (no DSP controls loaded) only caches the flag.
	 * R4.6: fs_running_gate=0 removes that condition (stock has
	 * no running gate) so the edge downloads even before running;
	 * the download then proceeds only when the firmware coeff
	 * controls actually exist, proven inside
	 * cs35l41_do_fast_switch() by the checked
	 * wm_adsp_write_ctl() returns (a missing control fails the
	 * UPDATE_PARAMS_CONFIG write and is dev_err-logged there;
	 * fast_switch_en still caches the value like stock).
	 * fs_running_gate=1 (default) is the R4.5 behaviour.
	 */
	gate_open = cs35l41->dsp.fs_running_gate ? cs35l41->dsp.running : true;
	if (en && !cs35l41->fast_switch_en && gate_open) {
		if (!cs35l41->dsp.fs_running_gate && !cs35l41->dsp.running)
			dev_info(cs35l41->dev,
				"DSP debug fs_running_gate=0: fast-switch Enable edge before DSP running (file_idx=%u)\n",
				cs35l41->fast_switch_file_idx);
		cs35l41->fast_switch_en = en;
		ret = cs35l41_do_fast_switch(cs35l41);
		if (cs35l41->dsp.virt2_read)
			dev_info(cs35l41->dev,
				 "DSPINITDIAG FastEnable en=%d file_idx=%u ret=%d\n",
				 en, cs35l41->fast_switch_file_idx, ret);
		return ret;
	}

	cs35l41->fast_switch_en = en;

	if (cs35l41->dsp.virt2_read)
		dev_info(cs35l41->dev,
			 "DSPINITDIAG FastEnable en=%d file_idx=%u ret=0\n",
			 en, cs35l41->fast_switch_file_idx);
	return 0;
}

static int cs35l41_fast_switch_file_put(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	struct soc_enum *soc_enum;
	unsigned int i = ucontrol->value.enumerated.item[0];
	int ret = 0;

	soc_enum = (struct soc_enum *)kcontrol->private_value;

	if (i >= soc_enum->items) {
		dev_err(cs35l41->dev, "Invalid mixer input (%u)\n", i);
		if (cs35l41->dsp.virt2_read)
			dev_info(cs35l41->dev,
				 "DSPINITDIAG FastFile req=%u ret=-EINVAL\n", i);
		return -EINVAL;
	}
	if ((i != cs35l41->fast_switch_file_idx) && cs35l41->fast_switch_en) {
		cs35l41->fast_switch_file_idx = i;
		ret = cs35l41_do_fast_switch(cs35l41);
	} else {
		dev_info(
			cs35l41->dev,
			"do not need switch to delta (%u),origin delta %d, fast_switch_en %d\n",
			i, cs35l41->fast_switch_file_idx,
			cs35l41->fast_switch_en);
	}

	cs35l41->fast_switch_file_idx = i;

	if (cs35l41->dsp.virt2_read)
		dev_info(cs35l41->dev,
			 "DSPINITDIAG FastFile req=%u idx=%u en=%d do_ret=%d ret=0\n",
			 i, cs35l41->fast_switch_file_idx,
			 cs35l41->fast_switch_en, ret);
	return 0;
}

static int cs35l41_fast_switch_file_get(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = cs35l41->fast_switch_file_idx;

	return 0;
}

static const DECLARE_TLV_DB_RANGE(dig_vol_tlv, 0, 0,
				  TLV_DB_SCALE_ITEM(TLV_DB_GAIN_MUTE, 0, 1), 1,
				  913, TLV_DB_MINMAX_ITEM(-10200, 1200));
static DECLARE_TLV_DB_SCALE(amp_gain_tlv, 0, 1, 1);

/*
 * VPBR (voltage brownout) controls, stock cs35l41_aud_controls.
 *
 * Evidence: stock audio_cirrus_cs35l41.ko exports the vpbr_*
 * soc_enum objects (globals/data.tsv: vpbr_rel_rate 0x106a98,
 * vpbr_wait 0x106b00, vpbr_atk_rate 0x106b68, vpbr_atk_vol
 * 0x106bd0, vpbr_thld1 0x106c38, vpbr_enable 0x106ca0, in this
 * declaration order) and the cs35l41_vpbr_*_text arrays whose
 * string contents/counts (globals/strings.tsv, data.tsv pointer
 * tables) are exactly the lists below, in stock mixer_paths.xml
 * control order (Release, Wait, Attack Rate, Attack Volume,
 * Max Attenuation, Threshold 1, Enable with defaults 5ms/10ms/
 * 2.5us/0.5dB/5/3.399/Enabled).  The numeric soc_enum fields are
 * not exported by the decompile artifacts; the shifts below are
 * taken from the same-generation Cirrus driver source whose
 * vpbr_* declaration order, text arrays and aud_controls order
 * match the stock symbols/strings exactly, and cross-check
 * against tree evidence: the fields pack VPBR_CFG without
 * overlap (0/8/12/16/19/21), probe VPBR_CFG=0x0200530E then
 * decodes to attack-rate/wait/release index 0 (the mixer
 * defaults), and VPBR Enable on PWR_CTRL3 bit12 matches the
 * probe regmap_update_bits(PWR_CTRL3, 0x1000, 0x1000) brownout
 * init already in this tree.  Verify by VPBR_CFG readback on
 * the next real-device DSP test (see commit message).
 *
 * Note: mixer_paths.xml already carries these seven initial
 * controls per amp; they were silently skipped while the
 * controls were missing.  Adding them makes audio_route_init
 * apply the stock Lenovo defaults at boot (threshold index 21
 * = 3.399, max attenuation 5, attack volume index 3 = 0.5dB);
 * the probe VPBR_CFG write remains as the base value for bits
 * no control owns (e.g. bit25).  No gain/boost values beyond
 * these stock mixer fields are changed.
 */
static const char *const cs35l41_vpbr_rel_rate_text[] = {
	"5ms", "10ms", "25ms", "50ms", "100ms", "250ms", "500ms", "1000ms"};

static SOC_ENUM_SINGLE_DECL(vpbr_rel_rate, CS35L41_VPBR_CFG,
	     CS35L41_VPBR_REL_RATE_SHIFT, cs35l41_vpbr_rel_rate_text);

static const char *const cs35l41_vpbr_wait_text[] = {
	"10ms", "100ms", "250ms", "500ms"};

static SOC_ENUM_SINGLE_DECL(vpbr_wait, CS35L41_VPBR_CFG,
	     CS35L41_VPBR_WAIT_SHIFT, cs35l41_vpbr_wait_text);

static const char *const cs35l41_vpbr_atk_rate_text[] = {
	"2.5us", "5us", "10us", "25us", "50us", "100us", "250us", "500us"};

static SOC_ENUM_SINGLE_DECL(vpbr_atk_rate, CS35L41_VPBR_CFG,
	     CS35L41_VPBR_ATK_RATE_SHIFT, cs35l41_vpbr_atk_rate_text);

static const char *const cs35l41_vpbr_atk_vol_text[] = {
	"0.0625dB", "0.125dB", "0.25dB", "0.5dB",
	"0.75dB", "1dB", "1.25dB", "1.5dB"};

static SOC_ENUM_SINGLE_DECL(vpbr_atk_vol, CS35L41_VPBR_CFG,
	     CS35L41_VPBR_ATK_VOL_SHIFT, cs35l41_vpbr_atk_vol_text);

static const char *const cs35l41_vpbr_thld1_text[] = {
	"2.402", "2.449", "2.497", "2.544", "2.592", "2.639", "2.687", "2.734",
	"2.782", "2.829", "2.877", "2.924", "2.972", "3.019", "3.067", "3.114",
	"3.162", "3.209", "3.257", "3.304", "3.352", "3.399", "3.447", "3.494",
	"3.542", "3.589", "3.637", "3.684", "3.732", "3.779", "3.827", "3.874"};

static SOC_ENUM_SINGLE_DECL(vpbr_thld1, CS35L41_VPBR_CFG,
	     CS35L41_VPBR_THLD1_SHIFT, cs35l41_vpbr_thld1_text);

static const char *const cs35l41_vpbr_en_text[] = {"Disabled", "Enabled"};

static SOC_ENUM_SINGLE_DECL(vpbr_enable, CS35L41_PWR_CTRL3,
	     CS35L41_VPBR_EN_SHIFT, cs35l41_vpbr_en_text);

static const struct snd_kcontrol_new dre_ctrl =
	SOC_DAPM_SINGLE("DRE Switch", CS35L41_PWR_CTRL3, 20, 1, 0);

static const char *const cs35l41_pcm_sftramp_text[] = { "Off",	".5ms", "1ms",
							"2ms",	"4ms",	"8ms",
							"15ms", "30ms" };

static SOC_ENUM_SINGLE_DECL(pcm_sft_ramp, CS35L41_AMP_DIG_VOL_CTRL, 0,
			    cs35l41_pcm_sftramp_text);

static int cs35l41_reload_tuning_get(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->reload_tuning;

	return 0;
}

static int cs35l41_reload_tuning_put(struct snd_kcontrol *kcontrol,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	cs35l41->reload_tuning = ucontrol->value.integer.value[0];

	return 0;
}

static bool cs35l41_is_csplmboxsts_correct(enum cs35l41_cspl_mboxcmd cmd,
					   enum cs35l41_cspl_mboxstate sts)
{
	switch (cmd) {
	case CSPL_MBOX_CMD_NONE:
	case CSPL_MBOX_CMD_UNKNOWN_CMD:
		return true;
	case CSPL_MBOX_CMD_PAUSE:
		return (sts == CSPL_MBOX_STS_PAUSED);
	case CSPL_MBOX_CMD_RESUME:
		return (sts == CSPL_MBOX_STS_RUNNING);
	case CSPL_MBOX_CMD_REINIT:
		return (sts == CSPL_MBOX_STS_RUNNING);
	case CSPL_MBOX_CMD_STOP_PRE_REINIT:
		return (sts == CSPL_MBOX_STS_RDY_FOR_REINIT);
	default:
		return false;
	}
}

static int cs35l41_set_csplmboxcmd(struct cs35l41_private *cs35l41,
					enum cs35l41_cspl_mboxcmd cmd, bool cold_start,
					bool allow_none)
{
	int ret = 0;
	int first_ret = 0;
	int cmd_ret = 0;
	int sts_ret = 0;
	int mask_ret = 0;
	unsigned int sts, i;
	unsigned int first_sts = 0xFFFFFFFF;
	unsigned int final_sts = 0xFFFFFFFF;
	unsigned int polls = 0;
	bool ack = false;
	bool matched = false;
	s32 diag_state = 0, diag_errorno = 0;
	int diag_state_ret = 0, diag_errorno_ret = 0;
	unsigned int ack_polls_max;
	unsigned int ack_polls = 0;
	unsigned int ack_at = 0;
	ktime_t ack_poll_start_ts = ktime_set(0, 0);

	/* R4.5 H2: only a cold-start RESUME (firmware CORE_EN ran in
	 * this same dsp_load_ev cycle) may use the extended ACK
	 * budget; everything else keeps the stock 5-poll window. */
	ack_polls_max = (cold_start &&
		cs35l41->dsp_resume_ack_ms == 20) ? 20 : 5;

	/* Refuse unknown commands without touching the bus; callers
	 * only ever pass PAUSE/RESUME/REINIT/STOP_PRE_REINIT, plus the
	 * single R4.6 none_handshake probe in cs35l41_dsp_load_ev,
	 * which passes allow_none for CSPL_MBOX_CMD_NONE only.  For
	 * cmd NONE the stock verify switch passes any STS value, so
	 * a 0 return from this helper is never treated as "ready". */
	if (cmd != CSPL_MBOX_CMD_PAUSE && cmd != CSPL_MBOX_CMD_RESUME &&
		cmd != CSPL_MBOX_CMD_REINIT &&
		cmd != CSPL_MBOX_CMD_STOP_PRE_REINIT &&
		!(allow_none && cmd == CSPL_MBOX_CMD_NONE)) {
		dev_err(cs35l41->dev, "Invalid CSPL mailbox cmd %d\n", cmd);
		return -EINVAL;
	}

	/* Reset DSP sticky bit */
	ret = regmap_write(cs35l41->regmap, CS35L41_IRQ2_STATUS2,
					1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT);
	if (ret < 0 && !first_ret)
		first_ret = ret;

	/* Reset AP sticky bit */
	ret = regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS2,
					1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT);
	if (ret < 0 && !first_ret)
		first_ret = ret;

	/*
	 * Set mailbox cmd.  From the unmask below until the single
	 * remask site after the ACK poll, every exit path must
	 * restore the IRQ2 mask (the R4.4 command-write early
	 * return used to leak the unmasked state).
	 */
	/* Unmask DSP INT */
	ret = regmap_update_bits(cs35l41->regmap, CS35L41_IRQ2_MASK2,
					1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT, 0);
	if (ret < 0 && !first_ret)
		first_ret = ret;

	cmd_ret = regmap_write(cs35l41->regmap, CS35L41_CSPL_MBOX_CMD_DRV,
					cmd);
	/* R4.6 state_poll: timestamp the start-command write itself
	 * (start commands only, so a PAUSE/NONE inside the poll
	 * window cannot overwrite them). */
	if (cs35l41->dsp.state_poll &&
	    (cmd == CSPL_MBOX_CMD_RESUME || cmd == CSPL_MBOX_CMD_REINIT)) {
		cs35l41->dsp.state_poll_resume_cmd_ts = ktime_get();
		if (cmd == CSPL_MBOX_CMD_RESUME)
			dev_info(cs35l41->dev,
				 "CSPLPOLL resume_cmd_ts_ms=%lld cmd=%d\n",
				 (long long)ktime_to_ms(
					 cs35l41->dsp.state_poll_resume_cmd_ts),
				 cmd);
	}
	if (cmd_ret < 0) {
		if (!first_ret)
			first_ret = cmd_ret;
		dev_err(cs35l41->dev,
			"Failed to write CSPL mailbox cmd %d: %d\n",
			cmd, cmd_ret);
	} else {
		/* Poll for DSP ACK */
		if (cs35l41->dsp.state_poll &&
		    (cmd == CSPL_MBOX_CMD_RESUME ||
		     cmd == CSPL_MBOX_CMD_REINIT))
			cs35l41->dsp.state_poll_ack_start_ts = ktime_get();
		ack_poll_start_ts = ktime_get();
		for (i = 0; i < ack_polls_max; i++) {
			ack_polls++;
			usleep_range(1000, 1010);
			ret = regmap_read(cs35l41->regmap,
					CS35L41_IRQ1_STATUS2, &sts);
			if (ret < 0) {
				dev_err(cs35l41->dev,
					"regmap_read failed (%d)\n", ret);
				continue;
			}
			if (sts & (1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT)) {
				dev_dbg(cs35l41->dev,
					"%u: Received ACK in EINT for mbox cmd (%d)\n",
					i, cmd);
				/* R4.7 virt2_read: at the first bit21,
				 * read the VIRT2 payload and DSP_MBOX_1
				 * once and log them, before the existing
				 * W1C clear below.  Both are data registers
				 * (readable+volatile; R4.7 P2 proved reads
				 * have no side effect -- never write any
				 * STATUS register here).  DSP_MBOX_1 is
				 * 0x13000; CS35L41_CSPL_MBOX_STS (the poll
				 * register below) is DSP_MBOX_2 at 0x13004. */
				if (cs35l41->dsp.virt2_read) {
					unsigned int virt2_payload = 0;
					unsigned int mbox1_val = 0;
					int virt2_payload_ret, mbox1_ret;
					long long ack_ms;

					virt2_payload_ret = regmap_read(cs35l41->regmap,
						CS35L41_DSP_VIRT2_MBOX_1,
						&virt2_payload);
					mbox1_ret = regmap_read(cs35l41->regmap,
						CS35L41_DSP_MBOX_1, &mbox1_val);
					ack_ms = (long long)ktime_to_ms(
						ktime_sub(ktime_get(),
							  ack_poll_start_ts));
					/* R4.10-P1: mbox1_val is a
					 * DSP_MBOX_1 (0x13000) read, not the
					 * CSPL mailbox status (DSP_MBOX_2,
					 * 0x13004, read only below); each
					 * value carries its read ret. */
					dev_info(cs35l41->dev,
						"VIRT2DIAG cmd=%d dsp_virt2_mbox_1_0x13040=0x%08x(%d) dsp_mbox_1_0x13000=0x%08x(%d) ack_ms=%d\n",
						cmd, virt2_payload,
						virt2_payload_ret, mbox1_val,
						mbox1_ret, (int)ack_ms);
				}
				regmap_write(cs35l41->regmap,
						CS35L41_IRQ1_STATUS2,
						1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT);
				ack = true;
				ack_at = ack_polls;
				break;
			}
		}

		if (cs35l41->dsp.state_poll &&
		    (cmd == CSPL_MBOX_CMD_RESUME ||
		     cmd == CSPL_MBOX_CMD_REINIT))
			cs35l41->dsp.state_poll_ack_end_ts = ktime_get();

		/* R4.10-P1: the R4.7 synchronous late-ACK observation
		 * loop (poll bit21 out to 100 polls, ~95ms) is removed:
		 * it blocked this POST_PMU/DAPM path (and therefore
		 * GLOBAL_EN/DAPM completion for every later widget)
		 * and, by delaying wm_adsp_state_poll_start() until
		 * it finished, pushed the first CSPLPOLL sample to
		 * ~+101ms after CORE_EN.  A late bit21/VIRT2 arrival
		 * is now observed asynchronously by the state_poll
		 * worker (read-only IRQ1_STATUS2 samples at
		 * RESUME-relative offsets; first bit21 sample reads
		 * DSP_VIRT2_MBOX_1/DSP_MBOX_1 once without clearing
		 * anything).  The normal ACK window and all return
		 * values below are unchanged; a late arrival can no
		 * longer hold up, or be mistaken for, this command. */

		if (!ack)
			dev_err(cs35l41->dev,
				"Timout waiting for DSP to set mbox cmd\n");
	}

	/* Mask DSP INT (unified restore for every post-unmask path) */
	mask_ret = regmap_update_bits(cs35l41->regmap,
					CS35L41_IRQ2_MASK2,
					1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT,
					1 << CS35L41_CSPL_MBOX_CMD_DRV_SHIFT);
	if (mask_ret < 0)
		dev_err(cs35l41->dev,
			"Failed to restore IRQ2 mask (cmd=%d): %d\n",
			cmd, mask_ret);

	if (cmd_ret == 0) {
		if (ack) {
			/*
			 * The firmware raises the ACK sticky bit before
			 * it finishes updating CSPL_MBOX_STS (the R4.3
			 * first PAUSE read back 0xFFFFFFFF ~1ms after
			 * ACK).  Poll the status register only -- never
			 * resend the command -- for up to ~20ms extra
			 * until it matches the expected state.  First
			 * read is immediate.
			 */
			for (i = 0; i <= 20; i++) {
				sts_ret = regmap_read(cs35l41->regmap,
						CS35L41_CSPL_MBOX_STS, &sts);
				if (sts_ret < 0)
					break;
				polls++;
				if (i == 0)
					first_sts = sts;
				final_sts = sts;
				if (cs35l41_is_csplmboxsts_correct(
						cmd,
						(enum cs35l41_cspl_mboxstate)sts)) {
					matched = true;
					break;
				}
				if (i < 20)
					usleep_range(1000, 1100);
			}
			if (sts_ret < 0) {
				dev_err(cs35l41->dev,
					"Failed to read CSPL_MBOX_STS (DSP_MBOX_2, 0x13004): %d\n",
					sts_ret);
			} else {
				if (final_sts <= CSPL_MBOX_STS_HIBERNATE)
					cs35l41->cspl_sts_last = final_sts;
				if (!matched)
					dev_err(cs35l41->dev,
						"Failed to set mailbox(cmd: %u, dsp_mbox_2_cspl_mbox_sts_0x13004: %u)\n",
						cmd, final_sts);
			}
		} else {
			/* ACK timed out: one status read for cache and
			 * diagnostics; a matching status must not turn
			 * this into success. */
			sts_ret = regmap_read(cs35l41->regmap,
				CS35L41_CSPL_MBOX_STS, &sts);
			if (sts_ret < 0) {
				dev_err(cs35l41->dev,
					"Failed to read CSPL_MBOX_STS (DSP_MBOX_2, 0x13004): %d\n",
					sts_ret);
			} else {
				polls = 1;
				first_sts = sts;
				final_sts = sts;
				if (sts <= CSPL_MBOX_STS_HIBERNATE)
					cs35l41->cspl_sts_last = sts;
				if (!cs35l41_is_csplmboxsts_correct(
						cmd,
						(enum cs35l41_cspl_mboxstate)sts))
					dev_err(cs35l41->dev,
						"Failed to set mailbox(cmd: %u, dsp_mbox_2_cspl_mbox_sts_0x13004: %u)\n",
						cmd, sts);
			}
		}
	}

	/* Priority: first bus error > STS read error > status
	 * mismatch / ACK timeout > mask restore error. */
	if (!first_ret && sts_ret < 0)
		ret = sts_ret;
	else if (!first_ret && cmd_ret == 0 && ack && !matched)
		ret = -ENOMSG;
	else if (!first_ret && cmd_ret == 0 && !ack)
		ret = cs35l41_is_csplmboxsts_correct(
				cmd,
				(enum cs35l41_cspl_mboxstate)final_sts) ?
			-ETIMEDOUT : -ENOMSG;
	else
		ret = first_ret;
	/* R4.10-P1: the R4.7 late-VIRT2 -ETIMEDOUT forcing is gone
	 * with the synchronous late loop; a no-ACK command now
	 * returns -ETIMEDOUT when the (immediate) final STS read
	 * matches the expected state and -ENOMSG otherwise, as in
	 * every non-late path before.  Bus-error priority above is
	 * unchanged. */
	if (!ret && mask_ret < 0)
		ret = mask_ret;

	diag_state_ret = wm_adsp_read_ctl(&cs35l41->dsp, "CSPL_STATE",
			&diag_state, sizeof(s32));
	diag_errorno_ret = wm_adsp_read_ctl(&cs35l41->dsp,
			"CSPL_ERRORNO", &diag_errorno, sizeof(s32));
	dev_info(cs35l41->dev,
		"CSPL mbox diag: cycle=%u cmd=%d ack=%d dsp_mbox_2_cspl_mbox_sts_0x13004_first=0x%x "
		"dsp_mbox_2_cspl_mbox_sts_0x13004_final=0x%x polls=%u wait_ms=%u ret=%d first_ret=%d sts_ret=%d "
		"mask_ret=%d cold=%d ack_polls=%u ack_at=%u ack_max=%u cspl_state=0x%x(%d) cspl_errorno=0x%x(%d)\n",
		cs35l41->dsp_power_cycle, cmd, ack ? 1 : 0,
		first_sts, final_sts, polls, polls > 1 ? polls - 1 : 0,
		ret, first_ret, sts_ret, mask_ret,
			cold_start ? 1 : 0, ack_polls, ack_at,
			ack_polls_max,
				be32_to_cpu(diag_state), diag_state_ret,
				be32_to_cpu(diag_errorno), diag_errorno_ret);

	return ret;
}

static const char *virt_text[] = { "None", "Ref" };
static SOC_ENUM_SINGLE_DECL(virt_enum, SND_SOC_NOPM, 2, virt_text);

static const struct snd_kcontrol_new virt_mux =
	SOC_DAPM_ENUM("Virt Connect", virt_enum);

static const char *const cs35l41_pcm_source_texts[] = { "None", "ASP", "DSP" };
static const unsigned int cs35l41_pcm_source_values[] = { 0x00, 0x08, 0x32 };
static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_pcm_source_enum, CS35L41_DAC_PCM1_SRC,
				  0, CS35L41_ASP_SOURCE_MASK,
				  cs35l41_pcm_source_texts,
				  cs35l41_pcm_source_values);

static const struct snd_kcontrol_new pcm_source_mux =
	SOC_DAPM_ENUM("PCM Source", cs35l41_pcm_source_enum);

static const char *const cs35l41_tx_input_texts[] = {
	"Zero", "ASPRX1", "ASPRX2", "VMON", "IMON", "VPMON", "DSPTX1", "DSPTX2"
};
static const unsigned int cs35l41_tx_input_values[] = {
	0x00,
	CS35L41_INPUT_SRC_ASPRX1,
	CS35L41_INPUT_SRC_ASPRX2,
	CS35L41_INPUT_SRC_VMON,
	CS35L41_INPUT_SRC_IMON,
	CS35L41_INPUT_SRC_VPMON,
	CS35L41_INPUT_DSP_TX1,
	CS35L41_INPUT_DSP_TX2
};

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_asptx1_enum, CS35L41_ASP_TX1_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new asp_tx1_mux =
	SOC_DAPM_ENUM("ASPTX1 SRC", cs35l41_asptx1_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_asptx2_enum, CS35L41_ASP_TX2_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new asp_tx2_mux =
	SOC_DAPM_ENUM("ASPTX2 SRC", cs35l41_asptx2_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_asptx3_enum, CS35L41_ASP_TX3_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new asp_tx3_mux =
	SOC_DAPM_ENUM("ASPTX3 SRC", cs35l41_asptx3_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_asptx4_enum, CS35L41_ASP_TX4_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new asp_tx4_mux =
	SOC_DAPM_ENUM("ASPTX4 SRC", cs35l41_asptx4_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_dsprx1_enum, CS35L41_DSP1_RX1_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new dsp_rx1_mux =
	SOC_DAPM_ENUM("DSPRX1 SRC", cs35l41_dsprx1_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l41_dsprx2_enum, CS35L41_DSP1_RX2_SRC, 0,
				  CS35L41_ASP_SOURCE_MASK,
				  cs35l41_tx_input_texts,
				  cs35l41_tx_input_values);

static const struct snd_kcontrol_new dsp_rx2_mux =
	SOC_DAPM_ENUM("DSPRX2 SRC", cs35l41_dsprx2_enum);

/*
 * "AMP Enable Switch"：原厂驱动有、我们的驱动一直没有，导致 mixer_paths.xml
 * speaker 路径里的 "SPKn AMP Enable Switch" 被 audio_route 静默跳过 —— 4 颗
 * 功放的 GPI 全局使能从未打开，只有默认就通路的两颗出声。
 *
 * 接口按原厂 audio_cirrus_cs35l41.ko 反汇编（cs35l41_gpi_glob_en_get/put）：
 * 值缓存在私有结构里，Halo DSP 起来之后 regmap_write 到 0x1303C
 * （CS35L41_DSP_VIRT1_MBOX_8），该寄存器是电平型状态，DSP 固件自己读。
 */
static int cs35l41_amp_enable_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l41->amp_enable;

	return 0;
}

static int cs35l41_amp_enable_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	cs35l41->amp_enable = ucontrol->value.integer.value[0];

	if (cs35l41->halo_booted)
		regmap_write(cs35l41->regmap, CS35L41_DSP_VIRT1_MBOX_8,
			     cs35l41->amp_enable);

	return 0;
}

/*
 * R4.8: Digital PCM Volume shares AMP_DIG_VOL_CTRL (0x6000) with
 * cs35l41_digital_mute -- the mute/unmute difference is exactly
 * this register's bits [13:3] field (0x400 = muted, 0x000 =
 * unmuted), so a plain SOC_SINGLE_SX_TLV put would let any
 * volume write unmute the amp behind the closed DSP mute gate.
 * The descriptor below is identical to SOC_SINGLE_SX_TLV (same
 * name/info/get/TLV/private_value) except .put: when the gate
 * blocks, the muted field is written instead and success is
 * returned so callers do not retry-loop; otherwise the put is
 * exactly snd_soc_put_volsw_sx.  Get still reads the field back,
 * so a blocked put is visible as the muted field value.  Note a
 * put that lands before the PCM Source mux selects DSP (stale
 * ASP cache) passes here; the stream-start
 * digital_mute/POST_PMU enforcement then still ends muted.
 */
static int cs35l41_dig_vol_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	if (cs35l41_mute_gate_blocking(cs35l41)) {
		cs35l41_mute_gate_force_muted(cs35l41);
		return 0;
	}
	cs35l41->dsp.mute_gate_blocked = false;
	return snd_soc_put_volsw_sx(kcontrol, ucontrol);
}

static const struct snd_kcontrol_new cs35l41_aud_controls[] = {
	/* SOC_SINGLE_SX_TLV equivalent with gated put (see
	 * cs35l41_dig_vol_put); do not convert back to the macro
	 * without keeping the gate in the put path. */
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	  .name = "Digital PCM Volume",
	  .access = SNDRV_CTL_ELEM_ACCESS_TLV_READ |
		    SNDRV_CTL_ELEM_ACCESS_READWRITE,
	  .tlv.p = dig_vol_tlv,
	  .info = snd_soc_info_volsw_sx,
	  .get = snd_soc_get_volsw_sx,
	  .put = cs35l41_dig_vol_put,
	  .private_value = (unsigned long)&(struct soc_mixer_control)
		{ .reg = CS35L41_AMP_DIG_VOL_CTRL,
		  .rreg = CS35L41_AMP_DIG_VOL_CTRL,
		  .shift = 3, .rshift = 3, .max = 0x4CF, .min = 0x391 } },
	SOC_SINGLE_TLV("AMP PCM Gain", CS35L41_AMP_GAIN_CTRL, 5, 0x14, 0,
		       amp_gain_tlv),
	SOC_SINGLE_EXT("AMP Enable Switch", SND_SOC_NOPM, 0, 1, 0,
		       cs35l41_amp_enable_get, cs35l41_amp_enable_put),
	SOC_SINGLE_RANGE("ASPTX1 Slot Position", CS35L41_SP_FRAME_TX_SLOT, 0, 0,
			 7, 0),
	SOC_SINGLE_RANGE("ASPTX2 Slot Position", CS35L41_SP_FRAME_TX_SLOT, 8, 0,
			 7, 0),
	SOC_SINGLE_RANGE("ASPTX3 Slot Position", CS35L41_SP_FRAME_TX_SLOT, 16,
			 0, 7, 0),
	SOC_SINGLE_RANGE("ASPTX4 Slot Position", CS35L41_SP_FRAME_TX_SLOT, 24,
			 0, 7, 0),
	SOC_SINGLE_RANGE("ASPRX1 Slot Position", CS35L41_SP_FRAME_RX_SLOT, 0, 0,
			 7, 0),
	SOC_SINGLE_RANGE("ASPRX2 Slot Position", CS35L41_SP_FRAME_RX_SLOT, 8, 0,
			 7, 0),
	SOC_ENUM("VPBR Release Rate", vpbr_rel_rate),
	SOC_ENUM("VPBR Wait", vpbr_wait),
	SOC_ENUM("VPBR Attack Rate", vpbr_atk_rate),
	SOC_ENUM("VPBR Attack Volume", vpbr_atk_vol),
	SOC_SINGLE_RANGE("VPBR Max Attenuation", CS35L41_VPBR_CFG,
	     CS35L41_VPBR_MAX_ATT_SHIFT, 0, 15, 0),
	SOC_ENUM("VPBR Threshold 1", vpbr_thld1),
	SOC_ENUM("VPBR Enable", vpbr_enable),
	SOC_SINGLE("Boost Class-H Tracking Enable", CS35L41_BSTCVRT_VCTRL2, 0,
		   1, 0),
	SOC_SINGLE("Boost Target Voltage", CS35L41_BSTCVRT_VCTRL1, 0, 0xAA, 0),
	//Convert hex to int, eg. 0x3F73 --> 16243, tinymix 'Noise Gate' 16243
	SOC_SINGLE("Noise Gate", CS35L41_NG_CFG, 0, 0x3FFF, 0),
	SOC_SINGLE("Class-H Head Room", CS35L41_CLASSH_CFG, 16, 0x7F, 0),
	SOC_ENUM("PCM Soft Ramp", pcm_sft_ramp),
	SOC_SINGLE_EXT("DSP Booted", SND_SOC_NOPM, 0, 1, 0,
		       cs35l41_halo_booted_get, cs35l41_halo_booted_put),
	SOC_SINGLE_EXT("DSP State Booted", SND_SOC_NOPM, 0, 1, 0,
	     cs35l41_dsp_booted_status_get, cs35l41_status_put),
	SOC_SINGLE_EXT("DSP State Running", SND_SOC_NOPM, 0, 1, 0,
	     cs35l41_dsp_running_status_get, cs35l41_status_put),
	SOC_SINGLE_EXT("DSP Firmware Index", SND_SOC_NOPM, 0, 255, 0,
	     cs35l41_dsp_fw_index_get, cs35l41_status_put),
	SOC_SINGLE_EXT("CSPL Mailbox Status", SND_SOC_NOPM, 0, 255, 0,
	     cs35l41_cspl_status_get, cs35l41_status_put),
	SOC_SINGLE_EXT("Calibration Staging Valid", SND_SOC_NOPM, 0, 255, 0,
	     cs35l41_cal_staging_get, cs35l41_status_put),
	SOC_SINGLE_EXT("Calibration Pushed", SND_SOC_NOPM, 0, 1, 0,
	     cs35l41_cal_pushed_get, cs35l41_status_put),
	SOC_SINGLE_EXT("Amp Fault Count", SND_SOC_NOPM, 0, INT_MAX, 0,
	     cs35l41_amp_fault_count_get, cs35l41_status_put),
	SOC_SINGLE_EXT("Amp Last Fault", SND_SOC_NOPM, 0, 255, 0,
	     cs35l41_amp_last_fault_get, cs35l41_status_put),
	SOC_SINGLE_EXT("DSP Hibernate State", SND_SOC_NOPM, 0, 3, 0,
	     cs35l41_hibernate_state_get, cs35l41_status_put),
	SOC_SINGLE_EXT("AMP Reset", SND_SOC_NOPM, 0, 1, 0,
		       cs35l41_amp_reset_get, cs35l41_amp_reset_put),
	SOC_SINGLE_EXT("Hibernate Force Wake", SND_SOC_NOPM, 0, 1, 0,
	     cs35l41_hibernate_force_wake_get,
	     cs35l41_hibernate_force_wake_put),
	SOC_SINGLE_EXT("Fast Use Case Switch Enable", SND_SOC_NOPM, 0, 1, 0,
		       cs35l41_fast_switch_en_get, cs35l41_fast_switch_en_put),
	SOC_SINGLE_EXT("Firmware Reload Tuning", SND_SOC_NOPM, 0, 1, 0,
		       cs35l41_reload_tuning_get, cs35l41_reload_tuning_put),
		SOC_SINGLE_EXT("DSP Debug Rate Prewrite", SND_SOC_NOPM, 0, 1, 0,
			cs35l41_dsp_rate_prewrite_get,
			cs35l41_dsp_rate_prewrite_put),
			SOC_SINGLE_EXT("DSP Debug Resume Ack Ms", SND_SOC_NOPM, 0, 20, 0,
				cs35l41_dsp_resume_ack_get,
				cs35l41_dsp_resume_ack_put),
			/* R4.10-P3 startup_mode */
			SOC_SINGLE_EXT("DSP Debug Startup Mode", SND_SOC_NOPM, 0, 2, 0,
				cs35l41_dsp_startup_mode_get,
				cs35l41_dsp_startup_mode_put),
			SOC_SINGLE_EXT("DSP Debug W1 Prewrite", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_w1_prewrite_get,
				cs35l41_dsp_w1_prewrite_put),
			SOC_SINGLE_EXT("DSP Debug None Handshake", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_none_handshake_get,
				cs35l41_dsp_none_handshake_put),
			SOC_SINGLE_EXT("DSP Debug Fs Running Gate", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_fs_running_gate_get,
				cs35l41_dsp_fs_running_gate_put),
			SOC_SINGLE_EXT("DSP Debug State Poll", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_state_poll_get,
				cs35l41_dsp_state_poll_put),
			SOC_SINGLE_EXT("DSP Debug Runtime Poll", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_runtime_poll_get,
				cs35l41_dsp_runtime_poll_put),
			SOC_SINGLE_EXT("DSP Debug Dc Fix", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_dc_fix_get,
				cs35l41_dsp_dc_fix_put),
			SOC_SINGLE_EXT("DSP Debug Pll Force", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_pll_force_get,
				cs35l41_dsp_pll_force_put),
			SOC_SINGLE_EXT("DSP Debug Pll Force Build", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_pll_force_build_get,
				cs35l41_status_put),
			SOC_SINGLE_EXT("DSP Debug Virt2 Read", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_virt2_read_get,
				cs35l41_dsp_virt2_read_put),
			SOC_SINGLE_EXT("DSP Debug Ready Mode", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_ready_mode_get,
				cs35l41_dsp_ready_mode_put),
			/* R4.12-P4 startup_order */
			SOC_SINGLE_EXT("DSP Debug Startup Order", SND_SOC_NOPM, 0, 3, 0,
				cs35l41_dsp_startup_order_get,
				cs35l41_dsp_startup_order_put),
			SOC_SINGLE_EXT("DSP Debug Mute Gate", SND_SOC_NOPM, 0, 1, 0,
				cs35l41_dsp_mute_gate_get,
				cs35l41_dsp_mute_gate_put),
	SOC_SINGLE("GLOBAL_EN from GPIO Control", CS35L41_PWR_CTRL1, 8, 1, 0),
	WM_ADSP2_PRELOAD_SWITCH("DSP1", 1),

};

static const struct cs35l41_otp_map_element_t *cs35l41_find_otp_map(u32 otp_id)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cs35l41_otp_map_map); i++) {
		if (cs35l41_otp_map_map[i].id == otp_id)
			return &cs35l41_otp_map_map[i];
	}

	return NULL;
}

static int cs35l41_otp_unpack(void *data)
{
	struct cs35l41_private *cs35l41 = data;
	u32 otp_mem[32];
	int i;
	int bit_offset, word_offset;
	unsigned int bit_sum = 8;
	u32 otp_val, otp_id_reg;
	const struct cs35l41_otp_map_element_t *otp_map_match;
	const struct cs35l41_otp_packed_element_t *otp_map;
	int ret;
	struct spi_device *spi = NULL;
	u32 orig_spi_freq = 0;

	ret = regmap_read(cs35l41->regmap, CS35L41_OTPID, &otp_id_reg);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Read OTP ID failed\n");
		return -EINVAL;
	}

	otp_map_match = cs35l41_find_otp_map(otp_id_reg);

	if (otp_map_match == NULL) {
		dev_err(cs35l41->dev, "OTP Map matching ID %d not found\n",
			otp_id_reg);
		return -EINVAL;
	}

	if (cs35l41->bus_spi) {
		spi = to_spi_device(cs35l41->dev);
		orig_spi_freq = spi->max_speed_hz;
		spi->max_speed_hz = CS35L41_SPI_MAX_FREQ_OTP;
		spi_setup(spi);
	}

#define MAX_BULK_READ_SIZE 4
	for (i = 0; i < CS35L41_OTP_SIZE_WORDS / MAX_BULK_READ_SIZE; i++) {
		ret = regmap_bulk_read(
			cs35l41->regmap,
			CS35L41_OTP_MEM0 + i * 4 * MAX_BULK_READ_SIZE,
			&otp_mem[i * MAX_BULK_READ_SIZE], MAX_BULK_READ_SIZE);
	}

	if (ret < 0) {
		dev_err(cs35l41->dev, "Read OTP Mem failed\n");
		return -EINVAL;
	}

	if (cs35l41->bus_spi) {
		spi->max_speed_hz = orig_spi_freq;
		spi_setup(spi);
	}

	otp_map = otp_map_match->map;

	bit_offset = otp_map_match->bit_offset;
	word_offset = otp_map_match->word_offset;

	ret = regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x00000055);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Write Unlock key failed 1/2\n");
		return -EINVAL;
	}
	ret = regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x000000AA);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Write Unlock key failed 2/2\n");
		return -EINVAL;
	}

	for (i = 0; i < otp_map_match->num_elements; i++) {
		dev_dbg(cs35l41->dev,
			"bitoffset= %d, word_offset=%d, bit_sum mod 32=%d\n",
			bit_offset, word_offset, bit_sum % 32);
		if (bit_offset + otp_map[i].size - 1 >= 32) {
			otp_val = (otp_mem[word_offset] &
				   GENMASK(31, bit_offset)) >>
				  bit_offset;
			otp_val |=
				(otp_mem[++word_offset] &
				 GENMASK(bit_offset + otp_map[i].size - 33, 0))
				<< (32 - bit_offset);
			bit_offset += otp_map[i].size - 32;
		} else {
			otp_val = (otp_mem[word_offset] &
				   GENMASK(bit_offset + otp_map[i].size - 1,
					   bit_offset)) >>
				  bit_offset;
			bit_offset += otp_map[i].size;
		}
		bit_sum += otp_map[i].size;

		if (bit_offset == 32) {
			bit_offset = 0;
			word_offset++;
		}

		if (otp_map[i].reg != 0) {
			ret = regmap_update_bits(
				cs35l41->regmap, otp_map[i].reg,
				GENMASK(otp_map[i].shift + otp_map[i].size - 1,
					otp_map[i].shift),
				otp_val << otp_map[i].shift);
			if (ret < 0) {
				dev_err(cs35l41->dev, "Write OTP val failed\n");
				return -EINVAL;
			}
		}
	}

	ret = regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x000000CC);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Write Lock key failed 1/2\n");
		return -EINVAL;
	}
	ret = regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x00000033);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Write Lock key failed 2/2\n");
		return -EINVAL;
	}

	return 0;
}

/*
 * Amp fault codes returned by the Amp Last Fault control:
 * 0 none, 1 amp short, 2 over-temperature warning,
 * 3 over-temperature error, 4 VBST over-voltage,
 * 5 DCM VBST under-voltage, 6 LBST (boost short),
 * 7 VPBR flag, 8 DSP DC-current detect.
 */
#define CS35L41_FAULT_NONE 0
#define CS35L41_FAULT_AMP_SHORT 1
#define CS35L41_FAULT_TEMP_WARN 2
#define CS35L41_FAULT_TEMP_ERR 3
#define CS35L41_FAULT_BST_OVP 4
#define CS35L41_FAULT_BST_UVP 5
#define CS35L41_FAULT_BST_SHORT 6
#define CS35L41_FAULT_VPBR 7
#define CS35L41_FAULT_DC 8

static irqreturn_t cs35l41_irq(int irq, void *data)
{
	struct cs35l41_private *cs35l41 = data;
	unsigned int status[4];
	unsigned int masks[4];
	unsigned int i;
	dev_info(cs35l41->dev, "step into cs35l41 irq handler\n");

	for (i = 0; i < ARRAY_SIZE(status); i++) {
		regmap_read(cs35l41->regmap,
			    CS35L41_IRQ1_STATUS1 + (i * CS35L41_REGSTRIDE),
			    &status[i]);
		regmap_read(cs35l41->regmap,
			    CS35L41_IRQ1_MASK1 + (i * CS35L41_REGSTRIDE),
			    &masks[i]);
	}

	/* Check to see if unmasked bits are active */
	if (!(status[0] & ~masks[0]) && !(status[1] & ~masks[1]) &&
	    !(status[2] & ~masks[2]) && !(status[3] & ~masks[3]))
		return IRQ_NONE;

	/*
	 * Record the fault for the read-only Amp Fault controls
	 * (count once per interrupt with any fault bit present;
	 * last-code follows the handler order below, VPBR/DC last).
	 */
	{
		unsigned int fault_mask = status[0] &
		 (CS35L41_AMP_SHORT_ERR | CS35L41_TEMP_WARN | CS35L41_TEMP_ERR |
		  CS35L41_BST_OVP_ERR | CS35L41_BST_DCM_UVP_ERR |
		  CS35L41_BST_SHORT_ERR | CS35L41_VPBR_FLAG_MASK);
		bool dc = status[1] & (1 << CS35L41_DSP_VIRT2_MBOX_SHIFT);

		if (fault_mask || dc) {
			cs35l41->fault_count++;
			cs35l41->fault_last_mask = fault_mask;
			if (status[0] & CS35L41_AMP_SHORT_ERR)
				cs35l41->fault_last_code = CS35L41_FAULT_AMP_SHORT;
			else if (status[0] & CS35L41_TEMP_WARN)
				cs35l41->fault_last_code = CS35L41_FAULT_TEMP_WARN;
			else if (status[0] & CS35L41_TEMP_ERR)
				cs35l41->fault_last_code = CS35L41_FAULT_TEMP_ERR;
			else if (status[0] & CS35L41_BST_OVP_ERR)
				cs35l41->fault_last_code = CS35L41_FAULT_BST_OVP;
			else if (status[0] & CS35L41_BST_DCM_UVP_ERR)
				cs35l41->fault_last_code = CS35L41_FAULT_BST_UVP;
			else if (status[0] & CS35L41_BST_SHORT_ERR)
				cs35l41->fault_last_code = CS35L41_FAULT_BST_SHORT;
			else if (fault_mask & CS35L41_VPBR_FLAG_MASK)
				cs35l41->fault_last_code = CS35L41_FAULT_VPBR;
			else
				cs35l41->fault_last_code = CS35L41_FAULT_DC;
		}
	}

	/*
	 * The following interrupts require a
	 * protection release cycle to get the
	 * speaker out of Safe-Mode.
	 */
	if (status[0] & CS35L41_AMP_SHORT_ERR) {
		dev_crit(cs35l41->dev, "Amp short error\n");
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_AMP_SHORT_ERR);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_AMP_SHORT_ERR_RLS,
				   CS35L41_AMP_SHORT_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_AMP_SHORT_ERR_RLS, 0);
	}

	if (status[0] & CS35L41_TEMP_WARN) {
		dev_crit(cs35l41->dev, "Over temperature warning\n");
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_TEMP_WARN);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_TEMP_WARN_ERR_RLS,
				   CS35L41_TEMP_WARN_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_TEMP_WARN_ERR_RLS, 0);
	}

	if (status[0] & CS35L41_TEMP_ERR) {
		dev_crit(cs35l41->dev, "Over temperature error\n");
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_TEMP_ERR);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_TEMP_ERR_RLS, CS35L41_TEMP_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_TEMP_ERR_RLS, 0);
	}

	if (status[0] & CS35L41_BST_OVP_ERR) {
		dev_crit(cs35l41->dev, "VBST Over Voltage error\n");
		regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL2,
				   CS35L41_BST_EN_MASK, 0);
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_BST_OVP_ERR);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_OVP_ERR_RLS,
				   CS35L41_BST_OVP_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_OVP_ERR_RLS, 0);
		regmap_update_bits(
			cs35l41->regmap, CS35L41_PWR_CTRL2, CS35L41_BST_EN_MASK,
			CS35L41_BST_EN_DEFAULT << CS35L41_BST_EN_SHIFT);
	}

	if (status[0] & CS35L41_BST_DCM_UVP_ERR) {
		dev_crit(cs35l41->dev, "DCM VBST Under Voltage Error\n");
		regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL2,
				   CS35L41_BST_EN_MASK, 0);
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_BST_DCM_UVP_ERR);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_UVP_ERR_RLS,
				   CS35L41_BST_UVP_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_UVP_ERR_RLS, 0);
		regmap_update_bits(
			cs35l41->regmap, CS35L41_PWR_CTRL2, CS35L41_BST_EN_MASK,
			CS35L41_BST_EN_DEFAULT << CS35L41_BST_EN_SHIFT);
	}

	if (status[0] & CS35L41_BST_SHORT_ERR) {
		dev_crit(cs35l41->dev, "LBST error: powering off!\n");
		regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL2,
				   CS35L41_BST_EN_MASK, 0);
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_BST_SHORT_ERR);
		regmap_write(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_SHORT_ERR_RLS,
				   CS35L41_BST_SHORT_ERR_RLS);
		regmap_update_bits(cs35l41->regmap, CS35L41_PROTECT_REL_ERR_IGN,
				   CS35L41_BST_SHORT_ERR_RLS, 0);
		regmap_update_bits(
			cs35l41->regmap, CS35L41_PWR_CTRL2, CS35L41_BST_EN_MASK,
			CS35L41_BST_EN_DEFAULT << CS35L41_BST_EN_SHIFT);
	}

	if (status[0] & CS35L41_VPBR_FLAG_MASK) {
		dev_crit(cs35l41->dev, "VPBR Flag!\n");
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
		     CS35L41_VPBR_FLAG_MASK);
		regmap_update_bits(cs35l41->regmap, CS35L41_IRQ1_MASK1,
		     CS35L41_VPBR_FLAG_MASK, CS35L41_VPBR_FLAG_MASK);
	}

	if (status[3] & CS35L41_OTP_BOOT_DONE) {
		regmap_update_bits(cs35l41->regmap, CS35L41_IRQ1_MASK4,
				   CS35L41_OTP_BOOT_DONE,
				   CS35L41_OTP_BOOT_DONE);
	}

	/* R4.7 dc_fix=1: skip the whole legacy DC branch for bit21
	 * (no IRQ1_MASK2 write, no bit21 clear, no "DC current
	 * detected" log; stock has no DC branch and never consumes
	 * bit21 here).  VPBR handling above, the fault recorder and
	 * all other IRQ handling are unchanged, and no MASK register
	 * is touched by the switch itself. */
	if ((status[1] & (1 << CS35L41_DSP_VIRT2_MBOX_SHIFT)) &&
	    !cs35l41->dsp.dc_fix) {
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_MASK2, 0xFFFFFFFF);
		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS2,
			     1 << CS35L41_DSP_VIRT2_MBOX_SHIFT);
		//Analog mute PA if DC is detected
		//regmap_write(cs35l41->regmap, CS35L41_AMP_OUT_MUTE,
		//	     1 << CS35L41_AMP_MUTE_SHIFT);
		dev_crit(cs35l41->dev, "DC current detected");
	}

	return IRQ_HANDLED;
}

static const struct reg_sequence cs35l41_pup_patch[] = {
	{ 0x00000040, 0x00000055 }, { 0x00000040, 0x000000AA },
	{ 0x00002084, 0x002F1AA0 }, { 0x00000040, 0x000000CC },
	{ 0x00000040, 0x00000033 },
};

static const struct reg_sequence cs35l41_pdn_patch[] = {
	{ 0x00000040, 0x00000055 }, { 0x00000040, 0x000000AA },
	{ 0x00002084, 0x002F1AA3 }, { 0x00000040, 0x000000CC },
	{ 0x00000040, 0x00000033 },
};

/*
 * Refresh pcm_source_dsp from CS35L41_DAC_PCM1_SRC (stock
 * cs35l41_pcm_source_event): 0x32 (DSP) -> true, 0x08 (ASP) -> false,
 * unless cirrus,disable-wake-ctrl is set.  Used by the POST_PMD
 * mailbox condition in cs35l41_main_amp_event (stock event 8 only
 * sends PAUSE/STOP_PRE_REINIT when running && pcm_source_dsp).
 */
static void cs35l41_pcm_source_event(struct cs35l41_private *cs35l41)
{
	unsigned int val;
	int ret;

	if (cs35l41->pdata.disable_wake_ctrl)
		return;

	ret = regmap_read(cs35l41->regmap, CS35L41_DAC_PCM1_SRC, &val);
	if (ret) {
		dev_warn(cs35l41->dev, "pcm_source read failed: %d\n", ret);
		return;
	}
	val &= CS35L41_ASP_SOURCE_MASK;
	if (val == 0x32)
		cs35l41->pcm_source_dsp = true;
	else if (val == 0x08)
		cs35l41->pcm_source_dsp = false;

	dev_dbg(cs35l41->dev, "pcm_source_dsp=%d (src=0x%x)\n",
		cs35l41->pcm_source_dsp, val);
}

/*
 * R4.8 mute-gate enforcement helpers.  The gate (DSP Debug Mute
 * Gate kcontrol, default CLOSED) must hold the amp output muted
 * on the DSP PCM path regardless of which path asks for unmute
 * or in which order paths run: cs35l41_digital_mute (DAI op),
 * MainAMP POST_PMU, the Digital PCM Volume mixer put (same
 * 0x6000 field digital_mute programs), the hibernate ctl-cache
 * rewrite (via the cs35l41_restore() tail) and the amp-reset
 * regcache_sync replay all funnel through
 * cs35l41_mute_gate_force_muted() below.  ASP source is never
 * gated; firmware load/mailbox/clock paths are untouched (only
 * the two hardware mute fields are forced).
 */
static bool cs35l41_mute_gate_blocking(struct cs35l41_private *cs35l41)
{
	if (!cs35l41->dsp.mute_gate)
		return false;
	cs35l41_pcm_source_event(cs35l41);
	return cs35l41->pcm_source_dsp;
}

/*
 * Force both hardware mute fields to their muted values through
 * regmap (so the regcache holds the muted values and a later
 * regcache_sync() replays muted, never a stale unmuted value):
 * AMP_DIG_VOL_CTRL (0x6000) bits [13:3] to the digital_mute
 * mute field (0x400 << 3, exactly as the mute branch of
 * cs35l41_digital_mute programs it) and AMP_OUT_MUTE bit4 to 1.
 * Caller must already have decided the gate is blocking via
 * cs35l41_mute_gate_blocking().  Logs once per transition into
 * the blocked state (the flag is cleared by any non-blocking
 * call site).
 */
static void cs35l41_mute_gate_force_muted(struct cs35l41_private *cs35l41)
{
	regmap_update_bits(cs35l41->regmap, CS35L41_AMP_DIG_VOL_CTRL,
			   0x7ff << 3, 0x400 << 3);
	regmap_update_bits(cs35l41->regmap, CS35L41_AMP_OUT_MUTE,
			   1 << CS35L41_AMP_MUTE_SHIFT,
			   1 << CS35L41_AMP_MUTE_SHIFT);
	if (!cs35l41->dsp.mute_gate_blocked) {
		cs35l41->dsp.mute_gate_blocked = true;
		dev_info(cs35l41->dev,
			 "DSP mute gate blocking unmute\n");
	}
}

static int cs35l41_main_amp_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	enum cs35l41_cspl_mboxcmd mboxcmd = CSPL_MBOX_CMD_NONE;
	int ret = 0;
	int i;
	bool pdn;
	unsigned int val;
	dev_info(cs35l41->dev, "%s: event = %d.\n", __func__, event);
	cs35l41_pcm_source_event(cs35l41);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		regmap_multi_reg_write_bypassed(cs35l41->regmap,
						cs35l41_pup_patch,
						ARRAY_SIZE(cs35l41_pup_patch));
						cs35l41_diag_vpbr(cs35l41, "pre_global_en");

		/*
		 * Stock main_amp_event event 2 order: cached AMP
		 * Enable virtual-mailbox write first, then
		 * GLOBAL_EN=1, then clear AMP_OUT_MUTE, then
		 * unmask IRQ1_MASK1 VPBR flag.  (LOS24 previously
		 * set GLOBAL_EN first with a 1ms sleep and never
		 * cleared the mute or unmasked the flag.)  The CSPL
		 * mailbox start command lives in dsp_load_ev; do
		 * not send a second RESUME/REINIT from here.
		 */
		if (cs35l41->halo_booted)
			regmap_write(cs35l41->regmap,
					CS35L41_DSP_VIRT1_MBOX_8,
					cs35l41->amp_enable);

		regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL1,
					CS35L41_GLOBAL_EN_MASK,
					1 << CS35L41_GLOBAL_EN_SHIFT);
		/* R4.10 P4 readback only: GLOBAL_EN write/order above
		 * and below unchanged. */
		cs35l41_pll_diag_log(cs35l41, "post_global_en");
		/* R4.8 mute gate: with the gate closed on the DSP
		 * path, POST_PMU must not clear AMP_OUT_MUTE (stock
		 * order) -- hold both hardware mute fields instead.
		 * pcm_source_dsp was refreshed at entry to this
		 * event; blocking() re-reads only while the gate is
		 * closed.  GLOBAL_EN still powers the amp so
		 * firmware/mailbox/clock behaviour is unchanged;
		 * only audibility is held. */
		if (cs35l41_mute_gate_blocking(cs35l41))
			cs35l41_mute_gate_force_muted(cs35l41);
		else
			regmap_update_bits(cs35l41->regmap, CS35L41_AMP_OUT_MUTE,
						1 << CS35L41_AMP_MUTE_SHIFT, 0);
					cs35l41_diag_vpbr(cs35l41, "post_global_en");
		regmap_update_bits(cs35l41->regmap, CS35L41_IRQ1_MASK1,
					CS35L41_VPBR_FLAG_MASK, 0);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* Stock main_amp_event event 4: hardware-mute the amp
		 * before the mailbox PAUSE/STOP in POST_PMD below. */
		regmap_update_bits(cs35l41->regmap, CS35L41_AMP_OUT_MUTE,
					1 << CS35L41_AMP_MUTE_SHIFT,
					1 << CS35L41_AMP_MUTE_SHIFT);
		break;
	case SND_SOC_DAPM_POST_PMD:
		/* R4.6: stop any in-flight state poll before the PAUSE
		 * transaction below (prints the cancelled summary). */
		wm_adsp_state_poll_cancel(&cs35l41->dsp);
		if (cs35l41->dsp.running && cs35l41->pcm_source_dsp) {
			/* Stock POST_PMD does not mask IRQ1 here; the
			 * mailbox helper unmasks/remasks IRQ2 itself. */
			//Unmute PA if DC are less than 3 times, or keep muted state
			//if (cs35l41->dc_current_cnt <
			//    CS35L41_DC_CURRENT_THRESHOLD)
			//	regmap_write(cs35l41->regmap,
			//		     CS35L41_AMP_OUT_MUTE, 0);

			if (cs35l41->reload_tuning) {
				mboxcmd = CSPL_MBOX_CMD_STOP_PRE_REINIT;
			} else {
				mboxcmd = CSPL_MBOX_CMD_PAUSE;
			}
			/* POST_PMD is never a cold start: stock 5-poll ACK window. */
			cs35l41_diag_cspl(cs35l41, "N10a_pre_pause");
			ret = cs35l41_set_csplmboxcmd(cs35l41, mboxcmd, false, false);
			/* Consume reload_tuning only on success so a
			 * failed STOP_PRE_REINIT keeps its intent for
			 * the next cycle instead of degrading to PAUSE. */
			if (!ret && cs35l41->reload_tuning)
				cs35l41->reload_tuning = false;
			dev_info(cs35l41->dev,
				 "CSPL mailbox stop: cmd=%d ret=%d cycle=%u\n",
				mboxcmd, ret,
					cs35l41->dsp_power_cycle);
			regmap_write(cs35l41->regmap,
				     CS35L41_DSP_VIRT1_MBOX_8, 0);
		}
		/* Stock POST_PMD does not touch PLL_CLK_CTRL: the
		 * forced PLL clock stays configured across stream
		 * stop so the next RESUME is issued under the same
		 * clock setup as this cycle's PAUSE.  extclk_freq
		 * is likewise retained across PMD (R4.13-K1);
		 * component_set_sysclk reprograms the PLL only on
		 * an actual freq/clksrc change.
		 */
		regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL1,
				   CS35L41_GLOBAL_EN_MASK, 0);

		pdn = false;
		for (i = 0; i < 100; i++) {
			regmap_read(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
				    &val);
			if (val & CS35L41_PDN_DONE_MASK) {
				pdn = true;
				break;
			}
			usleep_range(1000, 1010);
		}

		if (!pdn)
			dev_warn(cs35l41->dev, "PDN failed\n");

		regmap_write(cs35l41->regmap, CS35L41_IRQ1_STATUS1,
			     CS35L41_PDN_DONE_MASK);

		regmap_multi_reg_write_bypassed(cs35l41->regmap,
						cs35l41_pdn_patch,
						ARRAY_SIZE(cs35l41_pdn_patch));
		break;
	default:
		dev_err(cs35l41->dev, "Invalid event = 0x%x\n", event);
		ret = -EINVAL;
	}

	/* R4.10-P3 startup_mode: event-order diagnostic exit
	 * log (paired with the "%s: event = %d" entry log;
	 * ret unchanged -- in particular a POST_PMD PAUSE/
	 * STOP_PRE_REINIT failure still propagates exactly
	 * as before, and GLOBAL_EN/extclk handling above is
	 * already done regardless of that ret). */
	dev_info(cs35l41->dev,
		 "DAPMORDER widget=Main AMP event=%d mboxcmd=%d halo_booted=%d running=%d startup_mode=%u pending_resume=%d cycle=%u ret=%d\n",
		 event, mboxcmd, cs35l41->halo_booted,
		 cs35l41->dsp.running, cs35l41->dsp_startup_mode,
		 cs35l41->cold_pending_resume ? 1 : 0,
		 cs35l41->dsp_power_cycle, ret);
	return ret;
}

static const struct snd_soc_dapm_widget cs35l41_dapm_widgets[] = {

	SND_SOC_DAPM_SPK("DSP1 Preload", NULL),
	SND_SOC_DAPM_SUPPLY_S("DSP1 Preloader", 100, SND_SOC_NOPM, 0, 0,
			      cs35l41_dsp_power_ev,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("DSP1", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs35l41_dsp_load_ev, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_OUTPUT("SPK"),

	SND_SOC_DAPM_AIF_IN("ASPRX1", NULL, 0, CS35L41_SP_ENABLES, 16, 0),
	SND_SOC_DAPM_AIF_IN("ASPRX2", NULL, 0, CS35L41_SP_ENABLES, 17, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX1", NULL, 0, CS35L41_SP_ENABLES, 0, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX2", NULL, 0, CS35L41_SP_ENABLES, 1, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX3", NULL, 0, CS35L41_SP_ENABLES, 2, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX4", NULL, 0, CS35L41_SP_ENABLES, 3, 0),

	SND_SOC_DAPM_ADC("VMON ADC", NULL, CS35L41_PWR_CTRL2, 12, 0),
	SND_SOC_DAPM_ADC("IMON ADC", NULL, CS35L41_PWR_CTRL2, 13, 0),
	SND_SOC_DAPM_ADC("VPMON ADC", NULL, CS35L41_PWR_CTRL2, 8, 0),
	SND_SOC_DAPM_ADC("VBSTMON ADC", NULL, CS35L41_PWR_CTRL2, 9, 0),
	SND_SOC_DAPM_ADC("TEMPMON ADC", NULL, CS35L41_PWR_CTRL2, 10, 0),
	SND_SOC_DAPM_ADC("CLASS H", NULL, CS35L41_PWR_CTRL3, 4, 0),

	SND_SOC_DAPM_OUT_DRV_E("Main AMP", CS35L41_PWR_CTRL2, 0, 0, NULL, 0,
			       cs35l41_main_amp_event,
			SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD |
			SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY("Hibernate", SND_SOC_NOPM, 0, 0,
	     cs35l41_hibernate,
	     SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_INPUT("VP"),
	SND_SOC_DAPM_INPUT("VBST"),
	SND_SOC_DAPM_INPUT("ISENSE"),
	SND_SOC_DAPM_INPUT("VSENSE"),
	SND_SOC_DAPM_INPUT("TEMP"),

	SND_SOC_DAPM_MUX("ASPTX Ref", SND_SOC_NOPM, 0, 0, &virt_mux),
	SND_SOC_DAPM_MUX("ASP TX1 Source", SND_SOC_NOPM, 0, 0, &asp_tx1_mux),
	SND_SOC_DAPM_MUX("ASP TX2 Source", SND_SOC_NOPM, 0, 0, &asp_tx2_mux),
	SND_SOC_DAPM_MUX("ASP TX3 Source", SND_SOC_NOPM, 0, 0, &asp_tx3_mux),
	SND_SOC_DAPM_MUX("ASP TX4 Source", SND_SOC_NOPM, 0, 0, &asp_tx4_mux),
	SND_SOC_DAPM_MUX("DSP RX1 Source", SND_SOC_NOPM, 0, 0, &dsp_rx1_mux),
	SND_SOC_DAPM_MUX("DSP RX2 Source", SND_SOC_NOPM, 0, 0, &dsp_rx2_mux),
	SND_SOC_DAPM_MUX("PCM Source", SND_SOC_NOPM, 0, 0, &pcm_source_mux),
	SND_SOC_DAPM_SWITCH("DRE", SND_SOC_NOPM, 0, 0, &dre_ctrl),
};

static const struct snd_soc_dapm_route cs35l41_audio_map[] = {

	{ "DSP1", NULL, "DSP1 Preloader" },
	{ "DSP1 Preload", NULL, "DSP1 Preloader" },

	{ "DSP RX1 Source", "VMON", "VMON ADC" },
	{ "DSP RX1 Source", "IMON", "IMON ADC" },
	{ "DSP RX1 Source", "VPMON", "VPMON ADC" },
	{ "DSP RX1 Source", "DSPTX1", "DSP1" },
	{ "DSP RX1 Source", "DSPTX2", "DSP1" },
	{ "DSP RX1 Source", "ASPRX1", "ASPRX1" },
	{ "DSP RX1 Source", "ASPRX2", "ASPRX2" },
	{ "DSP RX1 Source", "Zero", "ASPRX1" },
	{ "DSP1", NULL, "DSP RX1 Source" },

	{ "DSP RX2 Source", "VMON", "VMON ADC" },
	{ "DSP RX2 Source", "IMON", "IMON ADC" },
	{ "DSP RX2 Source", "VPMON", "VPMON ADC" },
	{ "DSP RX2 Source", "DSPTX1", "DSP1" },
	{ "DSP RX2 Source", "DSPTX2", "DSP1" },
	{ "DSP RX2 Source", "ASPRX1", "ASPRX1" },
	{ "DSP RX2 Source", "ASPRX2", "ASPRX2" },
	{ "DSP RX2 Source", "Zero", "ASPRX1" },
	{ "DSP1", NULL, "DSP RX2 Source" },

	{ "ASP TX1 Source", "VMON", "VMON ADC" },
	{ "ASP TX1 Source", "IMON", "IMON ADC" },
	{ "ASP TX1 Source", "VPMON", "VPMON ADC" },
	{ "ASP TX1 Source", "DSPTX1", "DSP1" },
	{ "ASP TX1 Source", "DSPTX2", "DSP1" },
	{ "ASP TX1 Source", "ASPRX1", "ASPRX1" },
	{ "ASP TX1 Source", "ASPRX2", "ASPRX2" },
	{ "ASP TX2 Source", "VMON", "VMON ADC" },
	{ "ASP TX2 Source", "IMON", "IMON ADC" },
	{ "ASP TX2 Source", "VPMON", "VPMON ADC" },
	{ "ASP TX2 Source", "DSPTX1", "DSP1" },
	{ "ASP TX2 Source", "DSPTX2", "DSP1" },
	{ "ASP TX2 Source", "ASPRX1", "ASPRX1" },
	{ "ASP TX2 Source", "ASPRX2", "ASPRX2" },
	{ "ASP TX3 Source", "VMON", "VMON ADC" },
	{ "ASP TX3 Source", "IMON", "IMON ADC" },
	{ "ASP TX3 Source", "VPMON", "VPMON ADC" },
	{ "ASP TX3 Source", "DSPTX1", "DSP1" },
	{ "ASP TX3 Source", "DSPTX2", "DSP1" },
	{ "ASP TX3 Source", "ASPRX1", "ASPRX1" },
	{ "ASP TX3 Source", "ASPRX2", "ASPRX2" },
	{ "ASP TX4 Source", "VMON", "VMON ADC" },
	{ "ASP TX4 Source", "IMON", "IMON ADC" },
	{ "ASP TX4 Source", "VPMON", "VPMON ADC" },
	{ "ASP TX4 Source", "DSPTX1", "DSP1" },
	{ "ASP TX4 Source", "DSPTX2", "DSP1" },
	{ "ASP TX4 Source", "ASPRX1", "ASPRX1" },
	{ "ASP TX4 Source", "ASPRX2", "ASPRX2" },
	{ "ASPTX1", NULL, "ASP TX1 Source" },
	{ "ASPTX2", NULL, "ASP TX2 Source" },
	{ "ASPTX3", NULL, "ASP TX3 Source" },
	{ "ASPTX4", NULL, "ASP TX4 Source" },
	{ "AMP Capture", NULL, "ASPTX1" },
	{ "AMP Capture", NULL, "ASPTX2" },
	{ "AMP Capture", NULL, "ASPTX3" },
	{ "AMP Capture", NULL, "ASPTX4" },

	{ "VMON ADC", NULL, "ASPRX1" },
	{ "IMON ADC", NULL, "ASPRX1" },
	{ "VPMON ADC", NULL, "ASPRX1" },
	{ "TEMPMON ADC", NULL, "ASPRX1" },
	{ "VBSTMON ADC", NULL, "ASPRX1" },

	{ "DSP1", NULL, "IMON ADC" },
	{ "DSP1", NULL, "VMON ADC" },
	{ "DSP1", NULL, "VBSTMON ADC" },
	{ "DSP1", NULL, "VPMON ADC" },
	{ "DSP1", NULL, "TEMPMON ADC" },

	{ "ASPRX1", NULL, "AMP Playback" },
	{ "ASPRX2", NULL, "AMP Playback" },
	{ "DRE", "DRE Switch", "CLASS H" },
	{ "Main AMP", NULL, "CLASS H" },
	{ "Main AMP", NULL, "DRE" },
	{ "SPK", NULL, "Main AMP" },
	{ "SPK", NULL, "Hibernate" },
	{ "Main AMP", NULL, "ASPTX Ref" },
	{ "ASPTX Ref", "Ref", "ASPTX1" },
	{ "ASPTX Ref", "Ref", "ASPTX2" },
	{ "PCM Source", "ASP", "ASPRX1" },
	{ "PCM Source", "DSP", "DSP1" },
	{ "CLASS H", NULL, "PCM Source" },

};

static const struct wm_adsp_region cs35l41_dsp1_regions[] = {
	{ .type = WMFW_HALO_PM_PACKED, .base = CS35L41_DSP1_PMEM_0 },
	{ .type = WMFW_HALO_XM_PACKED, .base = CS35L41_DSP1_XMEM_PACK_0 },
	{ .type = WMFW_HALO_YM_PACKED, .base = CS35L41_DSP1_YMEM_PACK_0 },
	{ .type = WMFW_ADSP2_XM, .base = CS35L41_DSP1_XMEM_UNPACK24_0 },
	{ .type = WMFW_ADSP2_YM, .base = CS35L41_DSP1_YMEM_UNPACK24_0 },
};

static int cs35l41_set_dai_fmt(struct snd_soc_dai *codec_dai, unsigned int fmt)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(codec_dai->component);
	unsigned int asp_fmt, lrclk_fmt, sclk_fmt, slave_mode;

	pr_debug("++++>CSPL: %s, fmt = %d.\n", __func__, fmt);

	switch (fmt & SND_SOC_DAIFMT_MASTER_MASK) {
	case SND_SOC_DAIFMT_CBM_CFM:
		slave_mode = 1;
		break;
	case SND_SOC_DAIFMT_CBS_CFS:
		slave_mode = 0;
		break;
	default:
		dev_warn(
			cs35l41->dev,
			"cs35l41_set_dai_fmt: Mixed master mode unsupported\n");
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
		asp_fmt = 0;
		cs35l41->i2s_mode = false;
		cs35l41->dspa_mode = true;
		break;
	case SND_SOC_DAIFMT_I2S:
		asp_fmt = 2;
		cs35l41->i2s_mode = true;
		cs35l41->dspa_mode = false;
		break;
	default:
		dev_warn(
			cs35l41->dev,
			"cs35l41_set_dai_fmt: Invalid or unsupported DAI format\n");
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_IF:
		lrclk_fmt = 1;
		sclk_fmt = 0;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		lrclk_fmt = 0;
		sclk_fmt = 1;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		lrclk_fmt = 1;
		sclk_fmt = 1;
		break;
	case SND_SOC_DAIFMT_NB_NF:
		lrclk_fmt = 0;
		sclk_fmt = 0;
		break;
	default:
		dev_warn(cs35l41->dev,
			 "cs35l41_set_dai_fmt: Invalid DAI clock INV\n");
		return -EINVAL;
	}

	/* Cache for cs35l41_restore() (stock caches +0x49c/+0x4a0/
	 * +0x4a4/+0x4a8 before its hibernate gate), then skip the
	 * register writes while hibernating.
	 */
	cs35l41->reset_cache.slave_mode = slave_mode;
	cs35l41->reset_cache.asp_fmt = asp_fmt;
	cs35l41->reset_cache.lrclk_fmt = lrclk_fmt;
	cs35l41->reset_cache.sclk_fmt = sclk_fmt;

	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_STANDBY)
		return 0;

	regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
	     CS35L41_ASP_FMT_MASK, asp_fmt << CS35L41_ASP_FMT_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
	     CS35L41_SCLK_MSTR_MASK,
	     slave_mode << CS35L41_SCLK_MSTR_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
	     CS35L41_LRCLK_MSTR_MASK,
	     slave_mode << CS35L41_LRCLK_MSTR_SHIFT);

	regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
			   CS35L41_LRCLK_INV_MASK,
			   lrclk_fmt << CS35L41_LRCLK_INV_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
			   CS35L41_SCLK_INV_MASK,
			   sclk_fmt << CS35L41_SCLK_INV_SHIFT);

	pr_debug("---->CSPL: %s, fmt = %d.\n", __func__, fmt);
	return 0;
}

struct cs35l41_global_fs_config {
	int rate;
	int fs_cfg;
};

static const struct cs35l41_global_fs_config cs35l41_fs_rates[] = {
	{ 12000, 0x01 },  { 24000, 0x02 },  { 48000, 0x03 }, { 96000, 0x04 },
	{ 192000, 0x05 }, { 11025, 0x09 },  { 22050, 0x0A }, { 44100, 0x0B },
	{ 88200, 0x0C },  { 176400, 0x0D }, { 8000, 0x11 },  { 16000, 0x12 },
	{ 32000, 0x13 },
};
#if defined(CONFIG_MACH_XIAOMI_ALIOTH)
#define SPK_DAI_NAME "cs35l41.1-0040"
#define RCV_DAI_NAME "cs35l41.1-0041"
#else
#define SPK_DAI_NAME "cs35l41.1-0040"
#define RCV_DAI_NAME "cs35l41.1-0042"
#endif

#define HANDSET_TUNING "rcv_voice_delta.txt"

static int cs35l41_is_speaker_in_handset(struct snd_pcm_substream *substream,
					 struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = substream->private_data;
	struct snd_soc_dai *rcv_dai = NULL; //rtd->codec_dais[1];
	struct cs35l41_private *cs35l41 = NULL;
	const char *fw_name = NULL;
	int i = 0;

	/* Only care about speaker ops*/
	if (strcmp(dai->name, SPK_DAI_NAME))
		return 0;

	for (i = 0; i < rtd->num_codecs; i++) {
		if (!strcmp(RCV_DAI_NAME, rtd->codec_dais[i]->name))
			rcv_dai = rtd->codec_dais[i];
	}

	/* Check the tuning on RCV amp */
	cs35l41 = snd_soc_component_get_drvdata(rcv_dai->component);
	fw_name = cs35l41->fast_switch_names[cs35l41->fast_switch_file_idx];

	if (!strcmp(fw_name, HANDSET_TUNING)) {
		dev_info(cs35l41->dev, "%s: '%s'[%d] = '%s'\n", __func__,
			 rcv_dai->name, cs35l41->fast_switch_file_idx, fw_name);
		return 1;
	}

	return 0;
}
static int cs35l41_pcm_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(dai->component);
	int i;
	int ret;
	unsigned int rate = params_rate(params);
	u8 asp_width, asp_wl;
	int val = 0;
	unsigned int sysclk;

	if (cs35l41_is_speaker_in_handset(substream, dai)) {
		dev_info(cs35l41->dev,
			 "%s: speaker amp"
			 " hw_parmas in handset mode\n",
			 __func__);
		return 0;
	}

	/* Cache the stream parameters for cs35l41_restore() (stock
	 * cs35l41_pcm_hw_params caches width/wl/fs before its
	 * hibernate gate).  While hibernating, only the PLL clock
	 * cache is updated via set_sysclk (which skips its writes)
	 * and no other register is touched.
	 */
	asp_wl = params_width(params);
	asp_width = params_physical_width(params);
	for (i = 0; i < ARRAY_SIZE(cs35l41_fs_rates); i++) {
		if (rate == cs35l41_fs_rates[i].rate)
			break;
	}
	cs35l41->reset_cache.asp_width = asp_width;
	cs35l41->reset_cache.asp_wl = asp_wl;
	if (i < ARRAY_SIZE(cs35l41_fs_rates))
		cs35l41->reset_cache.fs_cfg = cs35l41_fs_rates[i].fs_cfg;

#if defined(CONFIG_MACH_XIAOMI_APOLLO) || defined(CONFIG_MACH_XIAOMI_CAS) ||   \
	defined(CONFIG_MACH_XIAOMI_ALIOTH) ||                                  \
	defined(CONFIG_MACH_XIAOMI_ENUMA)
	sysclk = 8 * rate * asp_width;
#elif defined(CONFIG_MACH_XIAOMI_PSYCHE)
	sysclk = 4 * rate * asp_width;
#else
	sysclk = 2 * rate * asp_width;
#endif

	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_STANDBY) {
		cs35l41_component_set_sysclk(dai->component, 0, 0, sysclk, 0);
		return 0;
	}

	regmap_read(cs35l41->regmap, CS35L41_PLL_CLK_CTRL, &val);
	dev_info(cs35l41->dev, "%s: Before 0x2c04 <= 0x%x\n", __func__, val);
	if (i < ARRAY_SIZE(cs35l41_fs_rates))
		regmap_update_bits(cs35l41->regmap, CS35L41_GLOBAL_CLK_CTRL,
		     CS35L41_GLOBAL_FS_MASK,
		     cs35l41_fs_rates[i].fs_cfg
		     << CS35L41_GLOBAL_FS_SHIFT);

	cs35l41_component_set_sysclk(dai->component, 0, 0, sysclk, 0);
	/* Stock cs35l41_pcm_hw_params (0x104660) then calls
	 * cs35l41_dai_set_sysclk() -- the TST_FS_MON0 (0x2d10) FS
	 * monitor windows under the TEST_KEY_CTL sequence -- when
	 * the SCLK source is in use and the requested sysclk
	 * differs from the cached cs35l41->sclk (machine init /
	 * previous stream).  Ours never called it here, leaving
	 * the FS monitor at the bind-time value after any rate
	 * change (R4.11-P5).
	 */
	if (cs35l41->clksrc == CS35L41_PLLSRC_SCLK &&
	    sysclk != (unsigned int)cs35l41->sclk) {
		ret = cs35l41_dai_set_sysclk(dai, 0, sysclk, 0);
		if (ret) {
			dev_err(cs35l41->dev,
				"Can't set dai sysclk %d\n", ret);
			return ret;
		}
	}
	regmap_read(cs35l41->regmap, CS35L41_PLL_CLK_CTRL, &val);
	dev_info(cs35l41->dev, "%s: After 0x2c04 <= 0x%x\n", __func__, val);
	/* R4.10 P4: guarantee bit16==effective even when
	 * set_sysclk skipped the PLL writes (freq/clksrc
	 * unchanged since bind/previous stream).  No bus
	 * write when the cached value already matches.
	 * Skipped on the hibernate-STANDBY early return
	 * above (part asleep; restore applies on wake).
	 */
	cs35l41_pll_force_apply(cs35l41);
	cs35l41_pll_diag_log(cs35l41, "hw_params");

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
				   CS35L41_ASP_WIDTH_RX_MASK,
				   asp_width << CS35L41_ASP_WIDTH_RX_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_RX_WL,
				   CS35L41_ASP_RX_WL_MASK,
				   asp_wl << CS35L41_ASP_RX_WL_SHIFT);
	/* Stock cs35l41_pcm_hw_params (0x104660): when
	 * cirrus,runtime-channel-switch is set it skips RX slot
	 * programming here entirely, leaving the ASPRX1/2 Slot
	 * Position mixer controls (and the regcache default
	 * 0x100) in charge at runtime -- the driver itself never
	 * swaps channels.  Without the property it programs
	 * RX1/RX2 from right-channel-amp.
	 */
	if (cs35l41->i2s_mode &&
	    !cs35l41->pdata.runtime_channel_switch) {
			regmap_update_bits(
				cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
				CS35L41_ASP_RX1_SLOT_MASK,
				((cs35l41->pdata.right_channel) ? 1 : 0)
					<< CS35L41_ASP_RX1_SLOT_SHIFT);
			regmap_update_bits(
				cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
				CS35L41_ASP_RX2_SLOT_MASK,
				((cs35l41->pdata.right_channel) ? 0 : 1)
					<< CS35L41_ASP_RX2_SLOT_SHIFT);
		}
	} else {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
				   CS35L41_ASP_WIDTH_TX_MASK,
				   asp_width << CS35L41_ASP_WIDTH_TX_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_TX_WL,
				   CS35L41_ASP_TX_WL_MASK,
				   asp_wl << CS35L41_ASP_TX_WL_SHIFT);
	}

	return 0;
}

static int cs35l41_get_clk_config(int freq)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cs35l41_pll_sysclk); i++) {
		if (cs35l41_pll_sysclk[i].freq == freq)
			return cs35l41_pll_sysclk[i].clk_cfg;
	}

	return -EINVAL;
}

#if 0
static const unsigned int cs35l41_src_rates[] = {
	8000, 12000, 11025, 16000, 22050, 24000, 32000,
	44100, 48000, 88200, 96000, 176400, 192000
};

static const struct snd_pcm_hw_constraint_list cs35l41_constraints = {
	.count  = ARRAY_SIZE(cs35l41_src_rates),
	.list   = cs35l41_src_rates,
};
#endif

static int cs35l41_pcm_startup(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	//struct snd_soc_codec *codec = dai->codec;
	pr_debug("++++>CSPL: %s.\n", __func__);

#if defined(CONFIG_MACH_XIAOMI_APOLLO) || defined(CONFIG_MACH_XIAOMI_CAS) ||   \
	defined(CONFIG_MACH_XIAOMI_ALIOTH) ||                                  \
	defined(CONFIG_MACH_XIAOMI_ENUMA) ||                                   \
	defined(CONFIG_MACH_XIAOMI_PSYCHE)
	cs35l41_set_dai_fmt(dai, SND_SOC_DAIFMT_CBS_CFS | SND_SOC_DAIFMT_DSP_A);
#else
	cs35l41_set_dai_fmt(dai, SND_SOC_DAIFMT_CBS_CFS | SND_SOC_DAIFMT_I2S);
#endif

	//cs35l41_codec_set_sysclk(codec, 0, 0, 1536000, 0);
#if 0
	if (substream->runtime)
		return snd_pcm_hw_constraint_list(substream->runtime, 0,
				SNDRV_PCM_HW_PARAM_RATE, &cs35l41_constraints);
#endif
	pr_debug("---->CSPL: %s.\n", __func__);
	return 0;
}

static int cs35l41_component_set_sysclk(struct snd_soc_component *component,
					int clk_id, int source,
					unsigned int freq, int dir)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	int prev_clksrc;

	dev_info(cs35l41->dev, "%s: clk_id=%d, src=%d, freq=%d, dir=%d\n",
		 __func__, clk_id, source, freq, dir);

	prev_clksrc = cs35l41->clksrc;

	switch (clk_id) {
	case 0:
		cs35l41->clksrc = CS35L41_PLLSRC_SCLK;
		break;
	case 1:
		cs35l41->clksrc = CS35L41_PLLSRC_LRCLK;
		break;
	case 2:
		cs35l41->clksrc = CS35L41_PLLSRC_PDMCLK;
		break;
	case 3:
		cs35l41->clksrc = CS35L41_PLLSRC_SELF;
		break;
	case 4:
		cs35l41->clksrc = CS35L41_PLLSRC_MCLK;
		break;
	default:
		dev_err(cs35l41->dev, "Invalid CLK Config\n");
		return -EINVAL;
	}

	cs35l41->extclk_cfg = cs35l41_get_clk_config(freq);

	if (cs35l41->extclk_cfg < 0) {
		dev_err(cs35l41->dev, "Invalid CLK Config: %d, freq: %u\n",
			cs35l41->extclk_cfg, freq);
		return -EINVAL;
	}

	cs35l41->reset_cache.extclk_cfg = true;

	/* R4.13-K1: skip the PLL writes when freq and clksrc are
	 * unchanged. extclk_freq is retained across Main AMP
	 * POST_PMD (stock does not clear its cached sclk there
	 * either; PLL_CLK_CTRL is non-volatile and POST_PMD only
	 * clears GLOBAL_EN), and hw_params still guarantees
	 * PLL_FORCE_EN via cs35l41_pll_force_apply() afterwards.
	 * A changed freq/clksrc continues below and reprograms
	 * here (or, while hibernating, updates only the cache
	 * below for cs35l41_restore() to apply on wake).
	 */
	if (cs35l41->extclk_freq == freq &&
	    cs35l41->clksrc == prev_clksrc) {
		dev_info(cs35l41->dev,
			 "%s: clock already configured, clk_id=%d, src=%d, freq=%d\n",
			 __func__, clk_id, source, freq);
		return 0;
	}

	/* While hibernating only the clock cache is updated (stock
	 * component_set_sysclk gates its PLL writes the same way);
	 * cs35l41_restore() re-applies them on wake.
	 */
	if (cs35l41->hibernate_state == CS35L41_HIBERNATE_STANDBY) {
		cs35l41->extclk_freq = freq;
		return 0;
	}

	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_PLL_OPENLOOP_MASK,
			   1 << CS35L41_PLL_OPENLOOP_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_REFCLK_FREQ_MASK,
			   cs35l41->extclk_cfg << CS35L41_REFCLK_FREQ_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_PLL_CLK_EN_MASK,
			   0 << CS35L41_PLL_CLK_EN_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_PLL_CLK_SEL_MASK, cs35l41->clksrc);
	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_PLL_OPENLOOP_MASK,
			   0 << CS35L41_PLL_OPENLOOP_SHIFT);
	regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
			   CS35L41_PLL_CLK_EN_MASK,
			   1 << CS35L41_PLL_CLK_EN_SHIFT);
	/* R4.10 P4: mask bit16 to the effective force (runtime
	 * override if pushed, else build default) through the
	 * single helper.  Effective 0 now actively clears a
	 * previously set bit16 instead of leaving it; effective
	 * 1 performs the identical R4.9 update_bits set.  The
	 * six writes above preserve bit16, so this tail is the
	 * only bit16-affecting step here.  Early-return paths
	 * above (freq/clksrc unchanged / hibernate STANDBY)
	 * write nothing; the kcontrol put apply, the hw_params
	 * pll_force_apply() and restore cover those cases.
	 */
	cs35l41_pll_force_apply(cs35l41);

	cs35l41->extclk_freq = freq;

	return 0;
}

static int cs35l41_dai_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				  unsigned int freq, int dir)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int fs1_val = 0;
	unsigned int fs2_val = 0;
	unsigned int val;
	pr_debug("++++>CSPL: %s: clk_id=%d, freq=%d, dir=%d\n", __func__,
		 clk_id, freq, dir);
	if (cs35l41_get_clk_config(freq) < 0) {
		dev_err(cs35l41->dev, "Invalid CLK Config freq: %u\n", freq);
		return -EINVAL;
	}

	cs35l41->sclk = freq;
	pr_debug("---->CSPL: %s.\n", __func__);
	dev_dbg(cs35l41->dev, "Set DAI sysclk %d\n", freq);
	if (cs35l41->sclk > 6000000) {
		fs1_val = 3 * 4 + 4;
		fs2_val = 8 * 4 + 4;
	}
	if (cs35l41->sclk <= 6000000) {
		fs1_val = 3 * ((24000000 + cs35l41->sclk - 1) / cs35l41->sclk) +
			  4;
		fs2_val = 5 * ((24000000 + cs35l41->sclk - 1) / cs35l41->sclk) +
			  4;
	}

	val = fs1_val;
	val |= (fs2_val << CS35L41_FS2_WINDOW_SHIFT) & CS35L41_FS2_WINDOW_MASK;
	regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x00000055);
	regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x000000AA);
	regmap_write(cs35l41->regmap, CS35L41_TST_FS_MON0, val);
	regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x000000CC);
	regmap_write(cs35l41->regmap, CS35L41_TEST_KEY_CTL, 0x00000033);

	return 0;
}

static int cs35l41_digital_mute(struct snd_soc_dai *dai, int mute)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(dai->component);
	bool gate_blocking = false;

	dev_dbg(cs35l41->dev, "%s: %d\n", __func__, mute);
	pr_debug("++++>CSPL: %s, mute = %d.\n", __func__, mute);

	/* R4.7 mute gate (default CLOSED), R4.8 completeness: an
	 * unmute request on the DSP PCM path is forced back to mute
	 * while the gate is closed.  cs35l41_mute_gate_blocking()
	 * refreshes pcm_source_dsp from DAC_PCM1_SRC (0x32=DSP,
	 * 0x08=ASP) so a PCM Source mux change that did not run a
	 * MainAMP event cannot leave a stale DSP/ASP decision.
	 * ASP source is never gated.  Release is a plain DSP Debug
	 * Mute Gate kcontrol write -- no other kernel condition
	 * releases it.  Blocking goes through
	 * cs35l41_mute_gate_force_muted() so both hardware mute
	 * fields (0x6000 and AMP_OUT_MUTE) end muted and the regcache
	 * holds muted values; the non-blocking mute/unmute writes
	 * below are byte-identical to R4.7. */
	if (!mute && cs35l41_mute_gate_blocking(cs35l41))
		gate_blocking = true;
	if (gate_blocking) {
		cs35l41_mute_gate_force_muted(cs35l41);
		mdelay(30);
	} else {
		cs35l41->dsp.mute_gate_blocked = false;
		if (mute) {
			regmap_update_bits(cs35l41->regmap, 0x6000, 0x7ff << 3,
					   0x400 << 3 | 0x7);
			mdelay(30);
		} else {
			regmap_update_bits(cs35l41->regmap, 0x6000, 0x7ff << 3,
					   0x0 << 3 | 0x4);
		}
	}

	pr_debug("---->CSPL: %s.\n", __func__);
	return 0;
}

static int cs35l41_boost_config(struct cs35l41_private *cs35l41, int boost_ind,
				int boost_cap, int boost_ipk)
{
	int ret;
	unsigned char bst_lbst_val, bst_cbst_range, bst_ipk_scaled;
	struct regmap *regmap = cs35l41->regmap;
	struct device *dev = cs35l41->dev;

	switch (boost_ind) {
	case 1000: /* 1.0 uH */
		bst_lbst_val = 0;
		break;
	case 1200: /* 1.2 uH */
		bst_lbst_val = 1;
		break;
	case 1500: /* 1.5 uH */
		bst_lbst_val = 2;
		break;
	case 2200: /* 2.2 uH */
		bst_lbst_val = 3;
		break;
	default:
		dev_err(dev, "Invalid boost inductor value: %d nH\n",
			boost_ind);
		return -EINVAL;
	}

	switch (boost_cap) {
	case 0 ... 19:
		bst_cbst_range = 0;
		break;
	case 20 ... 50:
		bst_cbst_range = 1;
		break;
	case 51 ... 100:
		bst_cbst_range = 2;
		break;
	case 101 ... 200:
		bst_cbst_range = 3;
		break;
	default: /* 201 uF and greater */
		bst_cbst_range = 4;
	}

	ret = regmap_update_bits(
		regmap, CS35L41_BSTCVRT_COEFF, CS35L41_BST_K1_MASK,
		cs35l41_bst_k1_table[bst_lbst_val][bst_cbst_range]
			<< CS35L41_BST_K1_SHIFT);
	if (ret) {
		dev_err(dev, "Failed to write boost K1 coefficient\n");
		return ret;
	}

	ret = regmap_update_bits(
		regmap, CS35L41_BSTCVRT_COEFF, CS35L41_BST_K2_MASK,
		cs35l41_bst_k2_table[bst_lbst_val][bst_cbst_range]
			<< CS35L41_BST_K2_SHIFT);
	if (ret) {
		dev_err(dev, "Failed to write boost K2 coefficient\n");
		return ret;
	}

	ret = regmap_update_bits(regmap, CS35L41_BSTCVRT_SLOPE_LBST,
				 CS35L41_BST_SLOPE_MASK,
				 cs35l41_bst_slope_table[bst_lbst_val]
					 << CS35L41_BST_SLOPE_SHIFT);
	if (ret) {
		dev_err(dev, "Failed to write boost slope coefficient\n");
		return ret;
	}

	ret = regmap_update_bits(regmap, CS35L41_BSTCVRT_SLOPE_LBST,
				 CS35L41_BST_LBST_VAL_MASK,
				 bst_lbst_val << CS35L41_BST_LBST_VAL_SHIFT);
	if (ret) {
		dev_err(dev, "Failed to write boost inductor value\n");
		return ret;
	}

	if ((boost_ipk < 1600) || (boost_ipk > 4500)) {
		dev_err(dev, "Invalid boost inductor peak current: %d mA\n",
			boost_ipk);
		return -EINVAL;
	}
	bst_ipk_scaled = ((boost_ipk - 1600) / 50) + 0x10;

	ret = regmap_update_bits(regmap, CS35L41_BSTCVRT_PEAK_CUR,
				 CS35L41_BST_IPK_MASK,
				 bst_ipk_scaled << CS35L41_BST_IPK_SHIFT);
	if (ret) {
		dev_err(dev, "Failed to write boost inductor peak current\n");
		return ret;
	}

	return 0;
}

/*
 * Apply DT platform data to the chip: boost configuration plus the
 * optional ASP format, noise-gate and Class-H settings.  Extracted
 * from cs35l41_component_probe() so cs35l41_restore() can re-apply
 * exactly the same settings after a reset/hibernate exit (stock
 * cs35l41_set_pdata(), audio_cirrus_cs35l41.ko 0x1030c0).  Returns
 * the boost-configuration error, as component_probe did inline;
 * restore() logs and continues, mirroring stock's void return.
 */
static int cs35l41_set_pdata(struct cs35l41_private *cs35l41)
{
	struct classh_cfg *classh = &cs35l41->pdata.classh_config;
	int ret;

	/* Set Platform Data */
	/* Required */
	if (cs35l41->pdata.bst_ipk && cs35l41->pdata.bst_ind &&
	    cs35l41->pdata.bst_cap) {
		ret = cs35l41_boost_config(cs35l41, cs35l41->pdata.bst_ind,
					   cs35l41->pdata.bst_cap,
					   cs35l41->pdata.bst_ipk);
		if (ret) {
			dev_err(cs35l41->dev, "Error in Boost DT config\n");
			return ret;
		}
	} else {
		dev_err(cs35l41->dev, "Incomplete Boost component DT config\n");
		return -EINVAL;
	}

	/* Optional */
	if (cs35l41->pdata.sclk_frc)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
				   CS35L41_SCLK_FRC_MASK,
				   cs35l41->pdata.sclk_frc
					   << CS35L41_SCLK_FRC_SHIFT);

	if (cs35l41->pdata.lrclk_frc)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
				   CS35L41_LRCLK_FRC_MASK,
				   cs35l41->pdata.lrclk_frc
					   << CS35L41_LRCLK_FRC_SHIFT);

	if (cs35l41->pdata.amp_gain_zc)
		regmap_update_bits(cs35l41->regmap, CS35L41_AMP_GAIN_CTRL,
				   CS35L41_AMP_GAIN_ZC_MASK,
				   cs35l41->pdata.amp_gain_zc
					   << CS35L41_AMP_GAIN_ZC_SHIFT);

	if (cs35l41->pdata.bst_vctrl)
		regmap_update_bits(cs35l41->regmap, CS35L41_BSTCVRT_VCTRL1,
				   CS35L41_BST_CTL_MASK,
				   cs35l41->pdata.bst_vctrl);

	if (cs35l41->pdata.temp_warn_thld)
		regmap_update_bits(cs35l41->regmap, CS35L41_DTEMP_WARN_THLD,
				   CS35L41_TEMP_THLD_MASK,
				   cs35l41->pdata.temp_warn_thld);

	if (cs35l41->pdata.dout_hiz <= CS35L41_ASP_DOUT_HIZ_MASK &&
	    cs35l41->pdata.dout_hiz >= 0)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_HIZ_CTRL,
				   CS35L41_ASP_DOUT_HIZ_MASK,
				   cs35l41->pdata.dout_hiz);

	if (cs35l41->pdata.ng_enable) {
		regmap_update_bits(cs35l41->regmap, CS35L41_MIXER_NGATE_CH1_CFG,
				   CS35L41_NG_ENABLE_MASK,
				   CS35L41_NG_ENABLE_MASK);
		regmap_update_bits(cs35l41->regmap, CS35L41_MIXER_NGATE_CH2_CFG,
				   CS35L41_NG_ENABLE_MASK,
				   CS35L41_NG_ENABLE_MASK);

		if (cs35l41->pdata.ng_pcm_thld) {
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_MIXER_NGATE_CH1_CFG,
					   CS35L41_NG_THLD_MASK,
					   cs35l41->pdata.ng_pcm_thld);
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_MIXER_NGATE_CH2_CFG,
					   CS35L41_NG_THLD_MASK,
					   cs35l41->pdata.ng_pcm_thld);
		}

		if (cs35l41->pdata.ng_delay) {
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_MIXER_NGATE_CH1_CFG,
					   CS35L41_NG_DELAY_MASK,
					   cs35l41->pdata.ng_delay
						   << CS35L41_NG_DELAY_SHIFT);
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_MIXER_NGATE_CH2_CFG,
					   CS35L41_NG_DELAY_MASK,
					   cs35l41->pdata.ng_delay
						   << CS35L41_NG_DELAY_SHIFT);
		}
	}

	if (classh->classh_algo_enable) {
		if (classh->classh_bst_override)
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_BSTCVRT_VCTRL2,
					   CS35L41_BST_CTL_SEL_MASK,
					   CS35L41_BST_CTL_SEL_REG);
		if (classh->classh_bst_max_limit)
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_BSTCVRT_VCTRL2,
					   CS35L41_BST_LIM_MASK,
					   classh->classh_bst_max_limit
						   << CS35L41_BST_LIM_SHIFT);
		if (classh->classh_mem_depth)
			regmap_update_bits(
				cs35l41->regmap, CS35L41_CLASSH_CFG,
				CS35L41_CH_MEM_DEPTH_MASK,
				classh->classh_mem_depth
					<< CS35L41_CH_MEM_DEPTH_SHIFT);
		if (classh->classh_headroom)
			regmap_update_bits(
				cs35l41->regmap, CS35L41_CLASSH_CFG,
				CS35L41_CH_HDRM_CTL_MASK,
				classh->classh_headroom
					<< CS35L41_CH_HDRM_CTL_SHIFT);
		if (classh->classh_release_rate)
			regmap_update_bits(
				cs35l41->regmap, CS35L41_CLASSH_CFG,
				CS35L41_CH_REL_RATE_MASK,
				classh->classh_release_rate
					<< CS35L41_CH_REL_RATE_SHIFT);
		if (classh->classh_wk_fet_delay)
			regmap_update_bits(
				cs35l41->regmap, CS35L41_WKFET_CFG,
				CS35L41_CH_WKFET_DLY_MASK,
				classh->classh_wk_fet_delay
					<< CS35L41_CH_WKFET_DLY_SHIFT);
		if (classh->classh_wk_fet_thld)
			regmap_update_bits(
				cs35l41->regmap, CS35L41_WKFET_CFG,
				CS35L41_CH_WKFET_THLD_MASK,
				classh->classh_wk_fet_thld
					<< CS35L41_CH_WKFET_THLD_SHIFT);
		/* R4.7/R4.8: no PLL_FORCE_EN write in this classh
		 * block.  The R4.8 build-default probe write lives
		 * after the block below (see there). */
	}

	/* R4.10 P4: mask bit16 to the effective force through the
	 * single helper (runtime override if pushed, else build
	 * default CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT).  This
	 * site runs at component probe and on every restore(), so
	 * effective 0 guarantees probe bit16==0 (actively cleared
	 * in HW+cache, not merely never set) and effective 1
	 * reproduces the R4.9 probe write.  Outside the classh
	 * block above: TB-J716F DT has no
	 * cirrus,classh-internal-algo node, so classh_algo_enable
	 * is false and an in-block write never executes here. */
	cs35l41_pll_force_apply(cs35l41);

	/* R4.8: hardware readback (cache bypass: PLL_CLK_CTRL is
	 * non-volatile, so a plain regmap_read would return the
	 * cache, not the chip).  Logged on every set_pdata call
	 * (probe + restore) so the build value is visible next to
	 * the actual bit16 state in dmesg. */
	{
		unsigned int pll_ctrl = 0;
		int pll_ret;

		regcache_cache_bypass(cs35l41->regmap, true);
		pll_ret = regmap_read(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
				      &pll_ctrl);
		regcache_cache_bypass(cs35l41->regmap, false);
		dev_info(cs35l41->dev,
			 "cs35l41 PLL_FORCE_EN build_default=%d pll_force(sw)=%d effective=%d source=%s PLL_CLK_CTRL=0x%x(%d) bit16=%d\n",
			 IS_ENABLED(CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT) ? 1 : 0,
			 cs35l41->dsp.pll_force ? 1 : 0,
			 cs35l41_pll_force_effective(cs35l41) ? 1 : 0,
			 cs35l41_pll_force_source(cs35l41),
			 pll_ctrl, pll_ret,
			 (pll_ctrl & CS35L41_PLL_FORCE_EN_MASK) ? 1 : 0);
	}

	return 0;
}

static int cs35l41_component_probe(struct snd_soc_component *component)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_get_dapm(component);
	struct snd_kcontrol_new *kcontrol;
	int ret;

	component->regmap = cs35l41->regmap;

	ret = cs35l41_set_pdata(cs35l41);
	if (ret)
		return ret;

	wm_adsp2_component_probe(&cs35l41->dsp, component);
	if (cs35l41->pdata.right_channel) {
		snd_soc_dapm_ignore_suspend(dapm, "AMP Playback");
		snd_soc_dapm_ignore_suspend(dapm, "AMP Capture");
		snd_soc_dapm_ignore_suspend(dapm, "Main AMP");
		snd_soc_dapm_ignore_suspend(dapm, "SPK");
		snd_soc_dapm_ignore_suspend(dapm, "VP");
		snd_soc_dapm_ignore_suspend(dapm, "VBST");
		snd_soc_dapm_ignore_suspend(dapm, "ISENSE");
		snd_soc_dapm_ignore_suspend(dapm, "VSENSE");
		snd_soc_dapm_ignore_suspend(dapm, "TEMP");
		snd_soc_dapm_ignore_suspend(dapm, "DSP1 Preloader");
		snd_soc_dapm_ignore_suspend(dapm, "DSP1 Preload");
	} else {
		snd_soc_dapm_ignore_suspend(dapm, "RCV AMP Playback");
		snd_soc_dapm_ignore_suspend(dapm, "RCV AMP Capture");
		snd_soc_dapm_ignore_suspend(dapm, "RCV Main AMP");
		snd_soc_dapm_ignore_suspend(dapm, "RCV SPK");
		snd_soc_dapm_ignore_suspend(dapm, "RCV VP");
		snd_soc_dapm_ignore_suspend(dapm, "RCV VBST");
		snd_soc_dapm_ignore_suspend(dapm, "RCV ISENSE");
		snd_soc_dapm_ignore_suspend(dapm, "RCV VSENSE");
		snd_soc_dapm_ignore_suspend(dapm, "RCV TEMP");
		snd_soc_dapm_ignore_suspend(dapm, "RCV DSP1 Preloader");
		snd_soc_dapm_ignore_suspend(dapm, "RCV DSP1 Preload");
	}
	/* Add run-time mixer control for fast use case switch */
	kcontrol = kzalloc(sizeof(*kcontrol), GFP_KERNEL);
	if (!kcontrol) {
		ret = -ENOMEM;
		goto exit;
	}

	kcontrol->name = "Fast Use Case Delta File";
	kcontrol->iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	kcontrol->info = snd_soc_info_enum_double;
	kcontrol->get = cs35l41_fast_switch_file_get;
	kcontrol->put = cs35l41_fast_switch_file_put;
	kcontrol->private_value = (unsigned long)&cs35l41->fast_switch_enum;
	ret = snd_soc_add_component_controls(component, kcontrol, 1);
	if (ret < 0)
		dev_err(cs35l41->dev,
			"snd_soc_add_component_controls failed (%d)\n", ret);
	kfree(kcontrol);
exit:
	return ret;
}

static int cs35l41_irq_gpio_config(struct cs35l41_private *cs35l41)
{
	struct irq_cfg *irq_gpio_cfg1 = &cs35l41->pdata.irq_config1;
	struct irq_cfg *irq_gpio_cfg2 = &cs35l41->pdata.irq_config2;
	int irq_pol = IRQF_TRIGGER_NONE;

	if (irq_gpio_cfg1->is_present) {
		if (irq_gpio_cfg1->irq_pol_inv)
			regmap_update_bits(cs35l41->regmap, CS35L41_GPIO1_CTRL1,
					   CS35L41_GPIO_POL_MASK,
					   CS35L41_GPIO_POL_MASK);
		if (irq_gpio_cfg1->irq_out_en)
			regmap_update_bits(cs35l41->regmap, CS35L41_GPIO1_CTRL1,
					   CS35L41_GPIO_DIR_MASK, 0);
		if (irq_gpio_cfg1->irq_src_sel)
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_GPIO_PAD_CONTROL,
					   CS35L41_GPIO1_CTRL_MASK,
					   irq_gpio_cfg1->irq_src_sel
						   << CS35L41_GPIO1_CTRL_SHIFT);
	}

	if (irq_gpio_cfg2->is_present) {
		if (irq_gpio_cfg2->irq_pol_inv)
			regmap_update_bits(cs35l41->regmap, CS35L41_GPIO2_CTRL1,
					   CS35L41_GPIO_POL_MASK,
					   CS35L41_GPIO_POL_MASK);
		if (irq_gpio_cfg2->irq_out_en)
			regmap_update_bits(cs35l41->regmap, CS35L41_GPIO2_CTRL1,
					   CS35L41_GPIO_DIR_MASK, 0);
		if (irq_gpio_cfg2->irq_src_sel)
			regmap_update_bits(cs35l41->regmap,
					   CS35L41_GPIO_PAD_CONTROL,
					   CS35L41_GPIO2_CTRL_MASK,
					   irq_gpio_cfg2->irq_src_sel
						   << CS35L41_GPIO2_CTRL_SHIFT);
	}

	if (irq_gpio_cfg2->irq_src_sel ==
	    (CS35L41_GPIO_CTRL_ACTV_LO | CS35L41_VALID_PDATA))
		irq_pol = IRQF_TRIGGER_LOW;
	else if (irq_gpio_cfg2->irq_src_sel ==
		 (CS35L41_GPIO_CTRL_ACTV_HI | CS35L41_VALID_PDATA))
		irq_pol = IRQF_TRIGGER_HIGH;

	return irq_pol;
}

static void cs35l41_component_remove(struct snd_soc_component *component)
{
	struct cs35l41_private *cs35l41 =
		snd_soc_component_get_drvdata(component);

	wm_adsp2_component_remove(&cs35l41->dsp, component);
}

static const struct snd_soc_dai_ops cs35l41_ops = {
	.startup = cs35l41_pcm_startup,
	.set_fmt = cs35l41_set_dai_fmt,
	.hw_params = cs35l41_pcm_hw_params,
	.set_sysclk = cs35l41_dai_set_sysclk,
	.digital_mute = cs35l41_digital_mute,
};

static struct snd_soc_dai_driver cs35l41_dai[] = {
	{
		.name = "cs35l41-pcm",
		.id = 0,
		.playback = {
			.stream_name = "AMP Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L41_RX_FORMATS,
		},
		.capture = {
			.stream_name = "AMP Capture",
			.channels_min = 1,
			.channels_max = 8,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L41_TX_FORMATS,
		},
		.ops = &cs35l41_ops,
		.symmetric_rates = 1,
	},
};

static struct snd_soc_component_driver soc_component_dev_cs35l41 = {
	.probe = cs35l41_component_probe,
	.remove = cs35l41_component_remove,

	.dapm_widgets = cs35l41_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l41_dapm_widgets),
	.dapm_routes = cs35l41_audio_map,
	.num_dapm_routes = ARRAY_SIZE(cs35l41_audio_map),

	.controls = cs35l41_aud_controls,
	.num_controls = ARRAY_SIZE(cs35l41_aud_controls),
	.set_sysclk = cs35l41_component_set_sysclk,
};

static int cs35l41_handle_of_data(struct device *dev,
				  struct cs35l41_platform_data *pdata,
				  struct cs35l41_private *cs35l41)
{
	struct device_node *np = dev->of_node;
	unsigned int val;
	int ret;
	size_t num_fast_switch;
	struct device_node *sub_node;
	struct classh_cfg *classh_config = &pdata->classh_config;
	struct irq_cfg *irq_gpio1_config = &pdata->irq_config1;
	struct irq_cfg *irq_gpio2_config = &pdata->irq_config2;
	unsigned int i;

	if (!np)
		return 0;

	ret = of_property_count_strings(np, "cirrus,fast-switch");
	if (ret < 0) {
		/*
		 * device tree do not provide file name.
		 * Use default value
		 */
		num_fast_switch = ARRAY_SIZE(cs35l41_fast_switch_text);
		cs35l41->fast_switch_enum.items =
			ARRAY_SIZE(cs35l41_fast_switch_text);
		cs35l41->fast_switch_enum.texts = cs35l41_fast_switch_text;
		cs35l41->fast_switch_names = cs35l41_fast_switch_text;
	} else {
		/* Device tree provides file name */
		num_fast_switch = (size_t)ret;
		dev_info(dev, "num_fast_switch:%zu\n", num_fast_switch);
		cs35l41->fast_switch_names = devm_kmalloc(
			dev, num_fast_switch * sizeof(char *), GFP_KERNEL);
		if (!cs35l41->fast_switch_names)
			return -ENOMEM;
		of_property_read_string_array(np, "cirrus,fast-switch",
					      cs35l41->fast_switch_names,
					      num_fast_switch);
		for (i = 0; i < num_fast_switch; i++) {
			dev_info(dev, "%d:%s\n", i,
				 cs35l41->fast_switch_names[i]);
		}
		cs35l41->fast_switch_enum.items = num_fast_switch;
		cs35l41->fast_switch_enum.texts = cs35l41->fast_switch_names;
	}

	cs35l41->fast_switch_enum.reg = SND_SOC_NOPM;
	cs35l41->fast_switch_enum.shift_l = 0;
	cs35l41->fast_switch_enum.shift_r = 0;
	cs35l41->fast_switch_enum.mask =
		roundup_pow_of_two(num_fast_switch) - 1;

	pdata->right_channel =
		of_property_read_bool(np, "cirrus,right-channel-amp");
	pdata->sclk_frc = of_property_read_bool(np, "cirrus,sclk-force-output");
	pdata->lrclk_frc =
		of_property_read_bool(np, "cirrus,lrclk-force-output");
	pdata->amp_gain_zc = of_property_read_bool(np, "cirrus,amp-gain-zc");

	/*
	 * Optional stock DT properties.  runtime-channel-switch is
	 * present (=1) on this platform's DT: stock
	 * cs35l41_pcm_hw_params skips RX-slot programming when it
	 * is set (see there); there is no driver-side runtime
	 * channel swap -- rotation handling lives in the HAL via
	 * DSP CH_BAL controls and the ASPRX slot mixer controls.
	 * disable-wake-ctrl gates cs35l41_pcm_source_event().
	 * tuning-has-prefix/fwname-use-revid are stored only (wmfw
	 * naming is not implemented, and this DT does not set them);
	 * hibernate-enable gates hibernate in probe (not set here).
	 */
	ret = of_property_read_u32(np, "cirrus,runtime-channel-switch",
				   &val);
	if (ret >= 0)
		pdata->runtime_channel_switch = (val != 0);
	pdata->disable_wake_ctrl =
		of_property_read_bool(np, "cirrus,disable-wake-ctrl");
	pdata->tuning_has_prefix =
		of_property_read_bool(np, "cirrus,tuning-has-prefix");
	pdata->fwname_use_revid =
		of_property_read_bool(np, "cirrus,fwname-use-revid");
	pdata->hibernate_enable =
		of_property_read_bool(np, "cirrus,hibernate-enable");

	if (of_property_read_u32(np, "cirrus,temp-warn_threshold", &val) >= 0)
		pdata->temp_warn_thld = val | CS35L41_VALID_PDATA;

	ret = of_property_read_u32(np, "cirrus,boost-ctl-millivolt", &val);
	if (ret >= 0) {
		if (val < 2550 || val > 11000) {
			dev_err(dev, "Invalid Boost Voltage %u mV\n", val);
			return -EINVAL;
		}
		pdata->bst_vctrl = ((val - 2550) / 100) + 1;
	}

	ret = of_property_read_u32(np, "cirrus,boost-peak-milliamp", &val);
	if (ret >= 0)
		pdata->bst_ipk = val;

	ret = of_property_read_u32(np, "cirrus,boost-ind-nanohenry", &val);
	if (ret >= 0)
		pdata->bst_ind = val;

	ret = of_property_read_u32(np, "cirrus,boost-cap-microfarad", &val);
	if (ret >= 0)
		pdata->bst_cap = val;

	ret = of_property_read_u32(np, "cirrus,asp-sdout-hiz", &val);
	if (ret >= 0)
		pdata->dout_hiz = val;
	else
		pdata->dout_hiz = -1;

	pdata->ng_enable =
		of_property_read_bool(np, "cirrus,noise-gate-enable");
	if (of_property_read_u32(np, "cirrus,noise-gate-threshold", &val) >= 0)
		pdata->ng_pcm_thld = val | CS35L41_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,noise-gate-delay", &val) >= 0)
		pdata->ng_delay = val | CS35L41_VALID_PDATA;

	sub_node = of_get_child_by_name(np, "cirrus,classh-internal-algo");
	classh_config->classh_algo_enable = sub_node ? true : false;

	if (classh_config->classh_algo_enable) {
		classh_config->classh_bst_override = of_property_read_bool(
			sub_node, "cirrus,classh-bst-overide");

		ret = of_property_read_u32(sub_node,
					   "cirrus,classh-bst-max-limit", &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			classh_config->classh_bst_max_limit = val;
		}

		ret = of_property_read_u32(sub_node, "cirrus,classh-mem-depth",
					   &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			classh_config->classh_mem_depth = val;
		}

		ret = of_property_read_u32(sub_node,
					   "cirrus,classh-release-rate", &val);
		if (ret >= 0)
			classh_config->classh_release_rate = val;

		ret = of_property_read_u32(sub_node, "cirrus,classh-headroom",
					   &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			classh_config->classh_headroom = val;
		}

		ret = of_property_read_u32(sub_node,
					   "cirrus,classh-wk-fet-delay", &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			classh_config->classh_wk_fet_delay = val;
		}

		ret = of_property_read_u32(sub_node,
					   "cirrus,classh-wk-fet-thld", &val);
		if (ret >= 0)
			classh_config->classh_wk_fet_thld = val;
	}
	of_node_put(sub_node);

	/* GPIO1 Pin Config */
	sub_node = of_get_child_by_name(np, "cirrus,gpio-config1");
	irq_gpio1_config->is_present = sub_node ? true : false;
	if (irq_gpio1_config->is_present) {
		irq_gpio1_config->irq_pol_inv = of_property_read_bool(
			sub_node, "cirrus,gpio-polarity-invert");
		irq_gpio1_config->irq_out_en = of_property_read_bool(
			sub_node, "cirrus,gpio-output-enable");
		ret = of_property_read_u32(sub_node, "cirrus,gpio-src-select",
					   &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			irq_gpio1_config->irq_src_sel = val;
		}
	}
	of_node_put(sub_node);

	/* GPIO2 Pin Config */
	sub_node = of_get_child_by_name(np, "cirrus,gpio-config2");
	irq_gpio2_config->is_present = sub_node ? true : false;
	if (irq_gpio2_config->is_present) {
		irq_gpio2_config->irq_pol_inv = of_property_read_bool(
			sub_node, "cirrus,gpio-polarity-invert");
		irq_gpio2_config->irq_out_en = of_property_read_bool(
			sub_node, "cirrus,gpio-output-enable");
		ret = of_property_read_u32(sub_node, "cirrus,gpio-src-select",
					   &val);
		if (ret >= 0) {
			val |= CS35L41_VALID_PDATA;
			irq_gpio2_config->irq_src_sel = val;
		}
	}
	of_node_put(sub_node);

	return 0;
}

static const struct reg_sequence cs35l41_reva0_errata_patch[] = {
	{ 0x00000040, 0x00005555 },
	{ 0x00000040, 0x0000AAAA },
	{ 0x00003854, 0x05180240 },
	{ CS35L41_VIMON_SPKMON_RESYNC, 0x00000000 },
	{ 0x00004310, 0x00000000 },
	{ CS35L41_VPVBST_FS_SEL, 0x00000000 },
	{ CS35L41_OTP_TRIM_30, 0x9091A1C8 },
	{ 0x00003014, 0x0200EE0E },
	{ CS35L41_BSTCVRT_DCM_CTRL, 0x00000051 },
	{ 0x00000054, 0x00000004 },
	{ CS35L41_IRQ1_DB3, 0x00000000 },
	{ CS35L41_IRQ2_DB3, 0x00000000 },
	{ CS35L41_DSP1_YM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_DSP1_XM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_ASP_CONTROL4, 0x01010000 },
	{ 0x00000040, 0x0000CCCC },
	{ 0x00000040, 0x00003333 },
};

static const struct reg_sequence cs35l41_revb0_errata_patch[] = {
	{ 0x00000040, 0x00005555 },
	{ 0x00000040, 0x0000AAAA },
	{ CS35L41_VIMON_SPKMON_RESYNC, 0x00000000 },
	{ 0x00004310, 0x00000000 },
	{ CS35L41_VPVBST_FS_SEL, 0x00000000 },
	{ CS35L41_BSTCVRT_DCM_CTRL, 0x00000051 },
	{ CS35L41_DSP1_YM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_DSP1_XM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_ASP_CONTROL4, 0x01010000 },
	{ 0x00000040, 0x0000CCCC },
	{ 0x00000040, 0x00003333 },
};

static const struct reg_sequence cs35l41_revb2_errata_patch[] = {
	{ 0x00000040, 0x00005555 },
	{ 0x00000040, 0x0000AAAA },
	{ CS35L41_VIMON_SPKMON_RESYNC, 0x00000000 },
	{ 0x00004310, 0x00000000 },
	{ CS35L41_VPVBST_FS_SEL, 0x00000000 },
	{ CS35L41_BSTCVRT_DCM_CTRL, 0x00000051 },
	{ CS35L41_DSP1_YM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_DSP1_XM_ACCEL_PL0_PRI, 0x00000000 },
	{ CS35L41_ASP_CONTROL4, 0x01010000 },
	{ 0x00000040, 0x0000CCCC },
	{ 0x00000040, 0x00003333 },
};

/*
 * Full restore after a chip reset or hibernate exit (stock
 * cs35l41_restore(), audio_cirrus_cs35l41.ko 0x102c18):
 * verify the device ID, re-apply the GPIO1 IRQ configuration,
 * the IRQ1 mask, the DSP RX5..RX8 sources, the per-revision
 * errata patches, the OTP unpack and the DT platform data, then
 * re-apply the RX slot assignment and every stream/clock
 * parameter cached by hw_params/set_dai_fmt/set_sysclk.
 * Errata/OTP/pdata failures are logged and restore continues,
 * as in stock; only an ID failure is fatal.  This function
 * deliberately does not touch hibernate_state, halo_booted,
 * dsp.booted/running or calibration staging: callers own those
 * and recovery is defined by this regcache+restore sequence.
 * Caller must have cache-only off.
 */
static int cs35l41_restore(struct cs35l41_private *cs35l41)
{
	int ret;
	u32 regid, reg_revid, mtl_revid, chipid_match;

	ret = regmap_read(cs35l41->regmap, CS35L41_DEVID, &regid);
	if (ret < 0) {
		dev_err(cs35l41->dev, "cs35l41_restore: Get Device ID fail\n");
		return -ENODEV;
	}

	ret = regmap_read(cs35l41->regmap, CS35L41_REVID, &reg_revid);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Get Revision ID failed\n");
		return -ENODEV;
	}

	mtl_revid = reg_revid & CS35L41_MTLREVID_MASK;
	chipid_match = (mtl_revid % 2) ? CS35L41R_CHIP_ID : CS35L41_CHIP_ID;
	if (regid != chipid_match) {
		dev_err(cs35l41->dev,
		 "CS35L41 Device ID (%X). Expected ID %X\n",
		 regid, chipid_match);
		return -ENODEV;
	}

	cs35l41_irq_gpio_config(cs35l41);

	/* Stock probe and restore both write IRQ1_MASK1 =
	 * 0x7ffcee3f (VPBR flag bit12 unmasked); the probe
	 * default macro is now aligned to the same stock
	 * value (R4.11-P5).
	 */
	regmap_write(cs35l41->regmap, CS35L41_IRQ1_MASK1, 0x7FFCEE3F);

	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX5_SRC,
	     CS35L41_INPUT_SRC_VPMON);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX6_SRC,
	     CS35L41_INPUT_SRC_CLASSH);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX7_SRC,
	     CS35L41_INPUT_SRC_TEMPMON);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX8_SRC,
	     CS35L41_INPUT_SRC_RSVD);

	switch (reg_revid) {
	case CS35L41_REVID_A0:
		ret = regmap_multi_reg_write(cs35l41->regmap,
		    cs35l41_reva0_errata_patch,
		    ARRAY_SIZE(cs35l41_reva0_errata_patch));
		if (ret < 0)
			dev_err(cs35l41->dev,
			 "Failed to apply A0 errata patch %d\n", ret);
		break;
	case CS35L41_REVID_B0:
		ret = regmap_multi_reg_write(cs35l41->regmap,
		    cs35l41_revb0_errata_patch,
		    ARRAY_SIZE(cs35l41_revb0_errata_patch));
		if (ret < 0)
			dev_err(cs35l41->dev,
			 "Failed to apply B0 errata patch %d\n", ret);
		break;
	case CS35L41_REVID_B2:
		ret = regmap_multi_reg_write(cs35l41->regmap,
		    cs35l41_revb2_errata_patch,
		    ARRAY_SIZE(cs35l41_revb2_errata_patch));
		if (ret < 0)
			dev_err(cs35l41->dev,
			 "Failed to apply B2 errata patch %d\n", ret);
		break;
	}

	ret = cs35l41_otp_unpack(cs35l41);
	if (ret < 0)
		dev_warn(cs35l41->dev,
		  "cs35l41_restore: OTP unpack failed: %d\n", ret);

	ret = cs35l41_set_pdata(cs35l41);
	if (ret)
		dev_warn(cs35l41->dev,
		  "cs35l41_restore: set_pdata failed: %d\n", ret);

	/* RX slots: with runtime-channel-switch the effective
	 * RX1/RX2 mapping is owned by the ASPRX Slot mixer
	 * controls (hw_params skips programming then too), so
	 * restore must not overwrite it from right-channel-amp.
	 * The value is already in the regcache (non-volatile,
	 * default 0x100): amp_reset syncs it to hardware via
	 * regcache_sync() before calling restore(), and
	 * exit_hibernate() rewrites the pre-drop snapshot
	 * before calling restore().  Without the property keep
	 * the stock right-channel programming below unchanged.
	 */
	if (!cs35l41->pdata.runtime_channel_switch) {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
		     CS35L41_ASP_RX1_SLOT_MASK,
		     ((cs35l41->pdata.right_channel) ? 1 : 0)
		     << CS35L41_ASP_RX1_SLOT_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FRAME_RX_SLOT,
		     CS35L41_ASP_RX2_SLOT_MASK,
		     ((cs35l41->pdata.right_channel) ? 0 : 1)
		     << CS35L41_ASP_RX2_SLOT_SHIFT);
	}

	if (cs35l41->reset_cache.extclk_cfg) {
		if (cs35l41->clksrc == CS35L41_PLLSRC_SCLK)
			regmap_update_bits(cs35l41->regmap, CS35L41_SP_RATE_CTRL,
			   0x3F, cs35l41->extclk_cfg);

		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_PLL_OPENLOOP_MASK,
		    1 << CS35L41_PLL_OPENLOOP_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_REFCLK_FREQ_MASK,
		    cs35l41->extclk_cfg << CS35L41_REFCLK_FREQ_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_PLL_CLK_EN_MASK, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_PLL_CLK_SEL_MASK, cs35l41->clksrc);
		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_PLL_OPENLOOP_MASK, 0);
		regmap_update_bits(cs35l41->regmap, CS35L41_PLL_CLK_CTRL,
		    CS35L41_PLL_CLK_EN_MASK,
		    1 << CS35L41_PLL_CLK_EN_SHIFT);
		/* R4.10 P4: the six writes above preserve bit16;
		 * mask it to effective here so restore is
		 * self-guaranteeing even if set_pdata above failed
		 * early.  No-op when it already matches. */
		cs35l41_pll_force_apply(cs35l41);
	}

	if (cs35l41->reset_cache.asp_width >= 0) {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_ASP_WIDTH_RX_MASK,
		    cs35l41->reset_cache.asp_width
		    << CS35L41_ASP_WIDTH_RX_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_ASP_WIDTH_TX_MASK,
		    cs35l41->reset_cache.asp_width
		    << CS35L41_ASP_WIDTH_TX_SHIFT);
	}

	if (cs35l41->reset_cache.asp_wl >= 0) {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_RX_WL,
		    CS35L41_ASP_RX_WL_MASK,
		    cs35l41->reset_cache.asp_wl << CS35L41_ASP_RX_WL_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_TX_WL,
		    CS35L41_ASP_TX_WL_MASK,
		    cs35l41->reset_cache.asp_wl << CS35L41_ASP_TX_WL_SHIFT);
	}

	if (cs35l41->reset_cache.asp_fmt >= 0)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_ASP_FMT_MASK,
		    cs35l41->reset_cache.asp_fmt << CS35L41_ASP_FMT_SHIFT);

	if (cs35l41->reset_cache.lrclk_fmt >= 0)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_LRCLK_INV_MASK,
		    cs35l41->reset_cache.lrclk_fmt
		    << CS35L41_LRCLK_INV_SHIFT);

	if (cs35l41->reset_cache.sclk_fmt >= 0)
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_SCLK_INV_MASK,
		    cs35l41->reset_cache.sclk_fmt
		    << CS35L41_SCLK_INV_SHIFT);

	if (cs35l41->reset_cache.slave_mode >= 0) {
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_SCLK_MSTR_MASK,
		    cs35l41->reset_cache.slave_mode
		    << CS35L41_SCLK_MSTR_SHIFT);
		regmap_update_bits(cs35l41->regmap, CS35L41_SP_FORMAT,
		    CS35L41_LRCLK_MSTR_MASK,
		    cs35l41->reset_cache.slave_mode
		    << CS35L41_LRCLK_MSTR_SHIFT);
	}

	if (cs35l41->reset_cache.fs_cfg >= 0)
		regmap_update_bits(cs35l41->regmap, CS35L41_GLOBAL_CLK_CTRL,
		    CS35L41_GLOBAL_FS_MASK,
		    cs35l41->reset_cache.fs_cfg << CS35L41_GLOBAL_FS_SHIFT);

	/* R4.8 mute gate: restore() is the common tail of both
	 * hibernate exit (which rewrites the ctl-cache snapshot,
	 * including AMP_DIG_VOL_CTRL 0x6000, just before calling
	 * us) and amp-reset member restore (regcache_sync replay).
	 * Re-assert both mute fields here, through regmap so the
	 * cache also holds muted, whenever the gate is blocking.
	 * Neither AMP_OUT_MUTE nor 0x6000 is written anywhere else
	 * in restore(), so without this an unmuted snapshot/cache
	 * value would survive restore behind the closed gate. */
	if (cs35l41_mute_gate_blocking(cs35l41))
		cs35l41_mute_gate_force_muted(cs35l41);

	return 0;
}

/*
 * Stock cs35l41_set_dsp_to_fs2_patch (17 entries, applied in
 * cs35l41_dsp_init after the RX5-RX8 source writes, before
 * register_component): DSP1 RX1-RX8/TX1-TX8 rates = 1, then
 * TST_FS_MON0 = 0x000A3016.  Stock applies it with no TEST_KEY
 * sequence around 0x2d10; replicated faithfully (bind-time
 * dai_set_sysclk rewrites 0x2d10 under the key sequence).
 */
static const struct reg_sequence cs35l41_set_dsp_to_fs2_patch[] = {
	{ CS35L41_DSP1_RX1_RATE, 0x1 }, { CS35L41_DSP1_RX2_RATE, 0x1 },
	{ CS35L41_DSP1_RX3_RATE, 0x1 }, { CS35L41_DSP1_RX4_RATE, 0x1 },
	{ CS35L41_DSP1_RX5_RATE, 0x1 }, { CS35L41_DSP1_RX6_RATE, 0x1 },
	{ CS35L41_DSP1_RX7_RATE, 0x1 }, { CS35L41_DSP1_RX8_RATE, 0x1 },
	{ CS35L41_DSP1_TX1_RATE, 0x1 }, { CS35L41_DSP1_TX2_RATE, 0x1 },
	{ CS35L41_DSP1_TX3_RATE, 0x1 }, { CS35L41_DSP1_TX4_RATE, 0x1 },
	{ CS35L41_DSP1_TX5_RATE, 0x1 }, { CS35L41_DSP1_TX6_RATE, 0x1 },
	{ CS35L41_DSP1_TX7_RATE, 0x1 }, { CS35L41_DSP1_TX8_RATE, 0x1 },
	{ CS35L41_TST_FS_MON0, 0x000A3016 },
};

static int cs35l41_dsp_init(struct cs35l41_private *cs35l41)
{
	struct wm_adsp *dsp;
	int ret, i;
	u32 chip_revid;

	dsp = &cs35l41->dsp;
	dsp->part = "cs35l41";
	dsp->num = 1;
	dsp->type = WMFW_HALO;
	dsp->rev = 0;
	dsp->dev = cs35l41->dev;
	dsp->regmap = cs35l41->regmap;

	dsp->base = CS35L41_DSP1_CTRL_BASE;
	dsp->base_sysinfo = CS35L41_DSP1_SYS_ID;
	dsp->mem = cs35l41_dsp1_regions;
	dsp->num_mems = ARRAY_SIZE(cs35l41_dsp1_regions);

	dsp->n_rx_channels = CS35L41_DSP_N_RX_RATES;
	dsp->n_tx_channels = CS35L41_DSP_N_TX_RATES;
	ret = wm_halo_init(dsp, &cs35l41->rate_lock);
	if (ret < 0) {
		/* wm_halo_init() 里 wm_adsp_create_name() 失败会提前 return，
		 * 此时下面的 rx_rate_cache/tx_rate_cache 还没 kcalloc，
		 * 继续走下去就是解引用 NULL → panic。原来这里没检查返回值。 */
		dev_err(cs35l41->dev, "wm_halo_init failed: %d\n", ret);
		return ret;
	}
	cs35l41->halo_booted = false;

	for (i = 0; i < CS35L41_DSP_N_RX_RATES; i++)
		dsp->rx_rate_cache[i] = 0x1;
	for (i = 0; i < CS35L41_DSP_N_TX_RATES; i++)
		dsp->tx_rate_cache[i] = 0x1;

	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX5_SRC,
		     CS35L41_INPUT_SRC_VPMON);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX6_SRC,
		     CS35L41_INPUT_SRC_CLASSH);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX7_SRC,
		     CS35L41_INPUT_SRC_TEMPMON);
	regmap_write(cs35l41->regmap, CS35L41_DSP1_RX8_SRC,
		     CS35L41_INPUT_SRC_RSVD);

	/* Stock logs and continues on FS2 patch failure. */
	ret = regmap_multi_reg_write(cs35l41->regmap,
				     cs35l41_set_dsp_to_fs2_patch,
				     ARRAY_SIZE(cs35l41_set_dsp_to_fs2_patch));
	if (ret < 0)
		dev_err(cs35l41->dev, "Failed to apply FS2 patch %d.\n", ret);

	ret = regmap_read(cs35l41->regmap, CS35L41_REVID, &chip_revid);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Get Revision ID failed\n");
		return ret;
	} else {
		dsp->chip_revid = chip_revid;
	}

	return ret;
}

#if defined(CONFIG_MACH_XIAOMI_APOLLO) || defined(CONFIG_MACH_XIAOMI_CAS) ||   \
	defined(CONFIG_MACH_XIAOMI_ALIOTH) ||                                  \
	defined(CONFIG_MACH_XIAOMI_PSYCHE)
static int cs35l41_96k_sample_rate_init(struct cs35l41_private *cs35l41)
{
	int i;
	unsigned int rate = 96000;

	// Initialize clock, sample rate, ASP format etc. for ultrasonic
	for (i = 0; i < ARRAY_SIZE(cs35l41_fs_rates); i++) {
		if (rate == cs35l41_fs_rates[i].rate)
			break;
	}
	regmap_update_bits(cs35l41->regmap, CS35L41_GLOBAL_CLK_CTRL,
			   CS35L41_GLOBAL_FS_MASK,
			   cs35l41_fs_rates[i].fs_cfg
				   << CS35L41_GLOBAL_FS_SHIFT);

	return 0;
}
#endif
int cs35l41_probe(struct cs35l41_private *cs35l41,
		  struct cs35l41_platform_data *pdata)
{
	int ret;
	u32 regid, reg_revid, i, mtl_revid, int_status, chipid_match;
	int timeout = 100;
	int irq_pol = 0;

	cs35l41->fast_switch_en = false;
	cs35l41->fast_switch_file_idx = 0;
	cs35l41->reload_tuning = false;
	INIT_WORK(&cs35l41->restart_work, cs35l41_restart_work);
	INIT_WORK(&cs35l41->order_work, cs35l41_order_work_fn);
	mutex_init(&cs35l41->hb_lock);
	INIT_DELAYED_WORK(&cs35l41->hibernate_work,
	      cs35l41_hibernate_work);
	cs35l41->hibernate_state = CS35L41_HIBERNATE_INCOMPATIBLE;
	cs35l41->hibernate_force_wake = false;
	cs35l41->cspl_sts_last = -1;
	cs35l41->dsp_resume_ack_ms = 5;
	/* R4.10-P3 startup_mode: default 0 = exact stock
	 * Lenovo flow (cold RESUME in the same DSP1 POST_PMU). */
	cs35l41->dsp_startup_mode = 0;
	cs35l41->cold_pending_resume = false;
	/* R4.12-P4 startup_order: default 0 = auto/natural.
	 * Amp slot (0 = SPK1 .. 3 = SPK4) comes from the DT
	 * reg (I2C address 0x40..0x43 on this platform, where
	 * @40/@41/@42/@43 carry the spk1..spk4 fast-switch
	 * files in the DTS); anything else leaves the slot
	 * unknown (-1) and this instance bypasses the
	 * sequencer (inline stock path). */
	cs35l41->dsp_startup_order = 0;
	cs35l41->order_slot = -1;
	cs35l41->order_gen = 0;
	cs35l41->order_state = CS35L41_ORDER_NONE;
	cs35l41->order_work_active = false;
	cs35l41->order_deferred_again = false;
	cs35l41->order_gone = false;
	cs35l41->order_worker_task = NULL;
	cs35l41->order_widget = NULL;
	cs35l41->order_kcontrol = NULL;
	if (cs35l41->dev && cs35l41->dev->of_node) {
		u32 reg;

		if (of_property_read_u32(cs35l41->dev->of_node, "reg",
					 &reg) == 0 &&
		    reg >= 0x40 && reg <= 0x43)
			cs35l41->order_slot = reg - 0x40;
	}
	/* -1 sentinels for the restore() guards (stock inits these
	 * to -1 for B2; unify for all revisions so restore() never
	 * programs an unset cached field).
	 */
	cs35l41->reset_cache.extclk_cfg = false;
	cs35l41->reset_cache.asp_width = -1;
	cs35l41->reset_cache.asp_wl = -1;
	cs35l41->reset_cache.asp_fmt = -1;
	cs35l41->reset_cache.lrclk_fmt = -1;
	cs35l41->reset_cache.sclk_fmt = -1;
	cs35l41->reset_cache.slave_mode = -1;
	cs35l41->reset_cache.fs_cfg = -1;

	for (i = 0; i < ARRAY_SIZE(cs35l41_supplies); i++)
		cs35l41->supplies[i].supply = cs35l41_supplies[i];

	cs35l41->num_supplies = ARRAY_SIZE(cs35l41_supplies);

	ret = devm_regulator_bulk_get(cs35l41->dev, cs35l41->num_supplies,
				      cs35l41->supplies);
	if (ret != 0) {
		dev_err(cs35l41->dev, "Failed to request core supplies: %d\n",
			ret);
		return ret;
	}

	if (pdata) {
		cs35l41->pdata = *pdata;
	} else if (cs35l41->dev->of_node) {
		ret = cs35l41_handle_of_data(cs35l41->dev, &cs35l41->pdata,
					     cs35l41);
		if (ret != 0)
			return ret;
	} else {
		ret = -EINVAL;
		goto err;
	}

	ret = regulator_bulk_enable(cs35l41->num_supplies, cs35l41->supplies);
	if (ret != 0) {
		dev_err(cs35l41->dev, "Failed to enable core supplies: %d\n",
			ret);
		return ret;
	}

	/* returning NULL can be an option if in stereo mode */
	cs35l41->reset_gpio =
		devm_gpiod_get_optional(cs35l41->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(cs35l41->reset_gpio)) {
		ret = PTR_ERR(cs35l41->reset_gpio);
		cs35l41->reset_gpio = NULL;
		if (ret == -EBUSY) {
			dev_info(cs35l41->dev,
				 "Reset line busy, assuming shared reset\n");
		} else {
			dev_err(cs35l41->dev, "Failed to get reset GPIO: %d\n",
				ret);
			goto err;
		}
	}
	if (cs35l41->reset_gpio) {
		/* satisfy minimum reset pulse width spec */
		usleep_range(2000, 2100);
		gpiod_set_value_cansleep(cs35l41->reset_gpio, 1);
	}

	usleep_range(2000, 2100);

	do {
		if (timeout == 0) {
			dev_err(cs35l41->dev,
				"Timeout waiting for OTP_BOOT_DONE\n");
			ret = -EBUSY;
			goto err;
		}
		usleep_range(1000, 1100);
		regmap_read(cs35l41->regmap, CS35L41_IRQ1_STATUS4, &int_status);
		timeout--;
	} while (!(int_status & CS35L41_OTP_BOOT_DONE));

	regmap_read(cs35l41->regmap, CS35L41_IRQ1_STATUS3, &int_status);
	if (int_status & CS35L41_OTP_BOOT_ERR) {
		dev_err(cs35l41->dev, "OTP Boot error\n");
		ret = -EINVAL;
		goto err;
	}

	ret = regmap_read(cs35l41->regmap, CS35L41_DEVID, &regid);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Get Device ID failed\n");
		goto err;
	}

	ret = regmap_read(cs35l41->regmap, CS35L41_REVID, &reg_revid);
	if (ret < 0) {
		dev_err(cs35l41->dev, "Get Revision ID failed\n");
		goto err;
	}

	mtl_revid = reg_revid & CS35L41_MTLREVID_MASK;

	/* CS35L41 will have even MTLREVID
	*  CS35L41R will have odd MTLREVID
	*/
	chipid_match = (mtl_revid % 2) ? CS35L41R_CHIP_ID : CS35L41_CHIP_ID;
	if (regid != chipid_match) {
		dev_err(cs35l41->dev,
			"CS35L41 Device ID (%X). Expected ID %X\n", regid,
			chipid_match);
		ret = -ENODEV;
		goto err;
	}

	irq_pol = cs35l41_irq_gpio_config(cs35l41);

	ret = devm_request_threaded_irq(cs35l41->dev, cs35l41->irq, NULL,
					cs35l41_irq, irq_pol | IRQF_ONESHOT,
					"cs35l41", cs35l41);

	/* CS35L41 needs INT for PDN_DONE */
	if (ret != 0) {
		dev_err(cs35l41->dev, "Failed to request IRQ: %d\n",
			cs35l41->irq);
		//goto err;
	}

	/* Set interrupt masks for critical errors */
	regmap_write(cs35l41->regmap, CS35L41_IRQ1_MASK1,
		     CS35L41_INT1_MASK_DEFAULT);

	switch (reg_revid) {
	case CS35L41_REVID_A0:
		cs35l41->hibernate_state = CS35L41_HIBERNATE_INCOMPATIBLE;
		ret = regmap_multi_reg_write(
			cs35l41->regmap, cs35l41_reva0_errata_patch,
			ARRAY_SIZE(cs35l41_reva0_errata_patch));
		if (ret < 0) {
			dev_err(cs35l41->dev,
				"Failed to apply A0 errata patch %d\n", ret);
			goto err;
		}
		break;
	case CS35L41_REVID_B0:
		cs35l41->hibernate_state = CS35L41_HIBERNATE_INCOMPATIBLE;
		ret = regmap_multi_reg_write(
			cs35l41->regmap, cs35l41_revb0_errata_patch,
			ARRAY_SIZE(cs35l41_revb0_errata_patch));
		if (ret < 0) {
			dev_err(cs35l41->dev,
				"Failed to apply B0 errata patch %d\n", ret);
			goto err;
		}
		break;
	case CS35L41_REVID_B2:
		ret = regmap_multi_reg_write(
			cs35l41->regmap, cs35l41_revb2_errata_patch,
			ARRAY_SIZE(cs35l41_revb2_errata_patch));
		if (ret < 0) {
			dev_err(cs35l41->dev,
				"Failed to apply B2 errata patch %d\n", ret);
			goto err;
		}
		/* Stock: only B2 can hibernate, and only with the DT
		 * property (probe 0x1003a0: state = enable ? 2 : 3).
		 */
		cs35l41->hibernate_state = cs35l41->pdata.hibernate_enable ?
			CS35L41_HIBERNATE_NOT_LOADED :
			CS35L41_HIBERNATE_INCOMPATIBLE;
		break;
	}

	ret = cs35l41_otp_unpack(cs35l41);
	if (ret < 0) {
		dev_err(cs35l41->dev, "OTP Unpack failed\n");
		goto err;
	}

	regmap_write(cs35l41->regmap, CS35L41_DSP1_CCM_CORE_CTRL, 0);
	cs35l41_dsp_init(cs35l41);

	ret = snd_soc_register_component(cs35l41->dev,
					 &soc_component_dev_cs35l41,
					 cs35l41_dai, ARRAY_SIZE(cs35l41_dai));
	if (ret < 0) {
		dev_err(cs35l41->dev, "%s: Register component failed\n",
			__func__);
		goto err;
	}
	//init brownout parameter
	ret = regmap_update_bits(cs35l41->regmap, CS35L41_PWR_CTRL3, 0x1000,
				 0x1000);
#if defined(CONFIG_MACH_XIAOMI_APOLLO)
	ret = regmap_write(cs35l41->regmap, CS35L41_VPBR_CFG, 0x0200530C);
#else
	ret = regmap_write(cs35l41->regmap, CS35L41_VPBR_CFG, 0x0200530E);
#endif
#if defined(CONFIG_MACH_XIAOMI_CAS) || defined(CONFIG_MACH_XIAOMI_ALIOTH)
	ret = regmap_write(cs35l41->regmap, CS35L41_DAC_MSM_CFG, 0x00100000);
#endif

#if defined(CONFIG_MACH_XIAOMI_APOLLO) || defined(CONFIG_MACH_XIAOMI_CAS) ||   \
	defined(CONFIG_MACH_XIAOMI_ALIOTH) ||                                  \
	defined(CONFIG_MACH_XIAOMI_PSYCHE)
	cs35l41_96k_sample_rate_init(cs35l41);
#endif
	//external clock frequency initialize
	cs35l41->extclk_freq = 0;

	cs35l41->hibernate_wq = alloc_workqueue("cs35l41",
	    WQ_UNBOUND | WQ_FREEZABLE, 1);
	if (!cs35l41->hibernate_wq) {
		dev_err(cs35l41->dev,
		 "Failed to allocate hibernate workqueue; hibernate disabled\n");
		cs35l41->hibernate_state = CS35L41_HIBERNATE_INCOMPATIBLE;
	}

	dev_info(cs35l41->dev,
	 "hibernate_state=%d (DT enable=%d, rev=%02X)\n",
	 cs35l41->hibernate_state, cs35l41->pdata.hibernate_enable,
	 reg_revid);

	dev_info(cs35l41->dev, "Cirrus Logic CS35L41 (%x), Revision: %02X\n",
		 regid, reg_revid);

	/* Register last, after successful probe, for shared-reset grouping. */
	cs35l41_reset_register(cs35l41);

	/* R4.10 P4 probe-end readback (DSPINITDIAG-gated inside;
	 * machine-init set_sysclk at bind re-applies after this). */
	cs35l41_pll_diag_log(cs35l41, "probe_end");

	return 0;

err:
	regulator_bulk_disable(cs35l41->num_supplies, cs35l41->supplies);
	return ret;
}

MODULE_DESCRIPTION("ASoC CS35L41 driver");
MODULE_AUTHOR("David Rhodes, Cirrus Logic Inc, <david.rhodes@cirrus.com>");
MODULE_LICENSE("GPL");
