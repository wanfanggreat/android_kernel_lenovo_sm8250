/*
 * wm_adsp.c  --  Wolfson ADSP support
 *
 * Copyright 2012 Wolfson Microelectronics plc
 *
 * Author: Mark Brown <broonie@opensource.wolfsonmicro.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */
#define DEBUG
#include <linux/ctype.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kconfig.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/list.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/debugfs.h>
#include <linux/atomic.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/jack.h>
#include <sound/initval.h>
#include <sound/tlv.h>
#include <linux/printk.h>

#include "wm_adsp.h"

#include "cs35l41.h"
#include "sound/cs35l41.h"

#define adsp_crit(_dsp, fmt, ...)                                              \
	dev_crit(_dsp->dev, "%s%d: " fmt, wm_adsp_arch_text(_dsp->type),       \
		 _dsp->num, ##__VA_ARGS__)
#define adsp_err(_dsp, fmt, ...)                                               \
	dev_err(_dsp->dev, "%s%d: " fmt, wm_adsp_arch_text(_dsp->type),        \
		_dsp->num, ##__VA_ARGS__)
#define adsp_warn(_dsp, fmt, ...)                                              \
	dev_warn(_dsp->dev, "%s%d: " fmt, wm_adsp_arch_text(_dsp->type),       \
		 _dsp->num, ##__VA_ARGS__)
#define adsp_info(_dsp, fmt, ...)                                              \
	dev_info(_dsp->dev, "%s%d: " fmt, wm_adsp_arch_text(_dsp->type),       \
		 _dsp->num, ##__VA_ARGS__)
#define adsp_dbg(_dsp, fmt, ...)                                               \
	dev_dbg(_dsp->dev, "%s%d: " fmt, wm_adsp_arch_text(_dsp->type),        \
		_dsp->num, ##__VA_ARGS__)

#define MAXBULK 4 /* Max byte I2C bulk limit */

#define ADSP1_CONTROL_1 0x00
#define ADSP1_CONTROL_2 0x02
#define ADSP1_CONTROL_3 0x03
#define ADSP1_CONTROL_4 0x04
#define ADSP1_CONTROL_5 0x06
#define ADSP1_CONTROL_6 0x07
#define ADSP1_CONTROL_7 0x08
#define ADSP1_CONTROL_8 0x09
#define ADSP1_CONTROL_9 0x0A
#define ADSP1_CONTROL_10 0x0B
#define ADSP1_CONTROL_11 0x0C
#define ADSP1_CONTROL_12 0x0D
#define ADSP1_CONTROL_13 0x0F
#define ADSP1_CONTROL_14 0x10
#define ADSP1_CONTROL_15 0x11
#define ADSP1_CONTROL_16 0x12
#define ADSP1_CONTROL_17 0x13
#define ADSP1_CONTROL_18 0x14
#define ADSP1_CONTROL_19 0x16
#define ADSP1_CONTROL_20 0x17
#define ADSP1_CONTROL_21 0x18
#define ADSP1_CONTROL_22 0x1A
#define ADSP1_CONTROL_23 0x1B
#define ADSP1_CONTROL_24 0x1C
#define ADSP1_CONTROL_25 0x1E
#define ADSP1_CONTROL_26 0x20
#define ADSP1_CONTROL_27 0x21
#define ADSP1_CONTROL_28 0x22
#define ADSP1_CONTROL_29 0x23
#define ADSP1_CONTROL_30 0x24
#define ADSP1_CONTROL_31 0x26

/*
 * ADSP1 Control 19
 */
#define ADSP1_WDMA_BUFFER_LENGTH_MASK                                          \
	0x00FF /* DSP1_WDMA_BUFFER_LENGTH - [7:0] */
#define ADSP1_WDMA_BUFFER_LENGTH_SHIFT 0 /* DSP1_WDMA_BUFFER_LENGTH - [7:0] */
#define ADSP1_WDMA_BUFFER_LENGTH_WIDTH 8 /* DSP1_WDMA_BUFFER_LENGTH - [7:0] */

/*
 * ADSP1 Control 30
 */
#define ADSP1_DBG_CLK_ENA 0x0008 /* DSP1_DBG_CLK_ENA */
#define ADSP1_DBG_CLK_ENA_MASK 0x0008 /* DSP1_DBG_CLK_ENA */
#define ADSP1_DBG_CLK_ENA_SHIFT 3 /* DSP1_DBG_CLK_ENA */
#define ADSP1_DBG_CLK_ENA_WIDTH 1 /* DSP1_DBG_CLK_ENA */
#define ADSP1_SYS_ENA 0x0004 /* DSP1_SYS_ENA */
#define ADSP1_SYS_ENA_MASK 0x0004 /* DSP1_SYS_ENA */
#define ADSP1_SYS_ENA_SHIFT 2 /* DSP1_SYS_ENA */
#define ADSP1_SYS_ENA_WIDTH 1 /* DSP1_SYS_ENA */
#define ADSP1_CORE_ENA 0x0002 /* DSP1_CORE_ENA */
#define ADSP1_CORE_ENA_MASK 0x0002 /* DSP1_CORE_ENA */
#define ADSP1_CORE_ENA_SHIFT 1 /* DSP1_CORE_ENA */
#define ADSP1_CORE_ENA_WIDTH 1 /* DSP1_CORE_ENA */
#define ADSP1_START 0x0001 /* DSP1_START */
#define ADSP1_START_MASK 0x0001 /* DSP1_START */
#define ADSP1_START_SHIFT 0 /* DSP1_START */
#define ADSP1_START_WIDTH 1 /* DSP1_START */

/*
 * ADSP1 Control 31
 */
#define ADSP1_CLK_SEL_MASK 0x0007 /* CLK_SEL_ENA */
#define ADSP1_CLK_SEL_SHIFT 0 /* CLK_SEL_ENA */
#define ADSP1_CLK_SEL_WIDTH 3 /* CLK_SEL_ENA */

#define ADSP2_CONTROL 0x0
#define ADSP2_CLOCKING 0x1
#define ADSP2V2_CLOCKING 0x2
#define ADSP2_STATUS1 0x4
#define ADSP2_WDMA_CONFIG_1 0x30
#define ADSP2_WDMA_CONFIG_2 0x31
#define ADSP2V2_WDMA_CONFIG_2 0x32
#define ADSP2_RDMA_CONFIG_1 0x34

#define ADSP2_SCRATCH0 0x40
#define ADSP2_SCRATCH1 0x41
#define ADSP2_SCRATCH2 0x42
#define ADSP2_SCRATCH3 0x43

#define ADSP2V2_SCRATCH0_1 0x40
#define ADSP2V2_SCRATCH2_3 0x42

/*
 * ADSP2 Control
 */

#define ADSP2_MEM_ENA 0x0010 /* DSP1_MEM_ENA */
#define ADSP2_MEM_ENA_MASK 0x0010 /* DSP1_MEM_ENA */
#define ADSP2_MEM_ENA_SHIFT 4 /* DSP1_MEM_ENA */
#define ADSP2_MEM_ENA_WIDTH 1 /* DSP1_MEM_ENA */
#define ADSP2_SYS_ENA 0x0004 /* DSP1_SYS_ENA */
#define ADSP2_SYS_ENA_MASK 0x0004 /* DSP1_SYS_ENA */
#define ADSP2_SYS_ENA_SHIFT 2 /* DSP1_SYS_ENA */
#define ADSP2_SYS_ENA_WIDTH 1 /* DSP1_SYS_ENA */
#define ADSP2_CORE_ENA 0x0002 /* DSP1_CORE_ENA */
#define ADSP2_CORE_ENA_MASK 0x0002 /* DSP1_CORE_ENA */
#define ADSP2_CORE_ENA_SHIFT 1 /* DSP1_CORE_ENA */
#define ADSP2_CORE_ENA_WIDTH 1 /* DSP1_CORE_ENA */
#define ADSP2_START 0x0001 /* DSP1_START */
#define ADSP2_START_MASK 0x0001 /* DSP1_START */
#define ADSP2_START_SHIFT 0 /* DSP1_START */
#define ADSP2_START_WIDTH 1 /* DSP1_START */

/*
 * ADSP2 clocking
 */
#define ADSP2_CLK_SEL_MASK 0x0007 /* CLK_SEL_ENA */
#define ADSP2_CLK_SEL_SHIFT 0 /* CLK_SEL_ENA */
#define ADSP2_CLK_SEL_WIDTH 3 /* CLK_SEL_ENA */

/*
 * ADSP2V2 clocking
 */
#define ADSP2V2_CLK_SEL_MASK 0x70000 /* CLK_SEL_ENA */
#define ADSP2V2_CLK_SEL_SHIFT 16 /* CLK_SEL_ENA */
#define ADSP2V2_CLK_SEL_WIDTH 3 /* CLK_SEL_ENA */

#define ADSP2V2_RATE_MASK 0x7800 /* DSP_RATE */
#define ADSP2V2_RATE_SHIFT 11 /* DSP_RATE */
#define ADSP2V2_RATE_WIDTH 4 /* DSP_RATE */

/*
 * ADSP2 Status 1
 */
#define ADSP2_RAM_RDY 0x0001
#define ADSP2_RAM_RDY_MASK 0x0001
#define ADSP2_RAM_RDY_SHIFT 0
#define ADSP2_RAM_RDY_WIDTH 1

/*
 * ADSP2 Lock support
 */
#define ADSP2_LOCK_CODE_0 0x5555
#define ADSP2_LOCK_CODE_1 0xAAAA

#define ADSP2_WATCHDOG 0x0A
#define ADSP2_BUS_ERR_ADDR 0x52
#define ADSP2_REGION_LOCK_STATUS 0x64
#define ADSP2_LOCK_REGION_1_LOCK_REGION_0 0x66
#define ADSP2_LOCK_REGION_3_LOCK_REGION_2 0x68
#define ADSP2_LOCK_REGION_5_LOCK_REGION_4 0x6A
#define ADSP2_LOCK_REGION_7_LOCK_REGION_6 0x6C
#define ADSP2_LOCK_REGION_9_LOCK_REGION_8 0x6E
#define ADSP2_LOCK_REGION_CTRL 0x7A
#define ADSP2_PMEM_ERR_ADDR_XMEM_ERR_ADDR 0x7C

#define ADSP2_REGION_LOCK_ERR_MASK 0x8000
#define ADSP2_SLAVE_ERR_MASK 0x4000
#define ADSP2_WDT_TIMEOUT_STS_MASK 0x2000
#define ADSP2_CTRL_ERR_PAUSE_ENA 0x0002
#define ADSP2_CTRL_ERR_EINT 0x0001

#define ADSP2_BUS_ERR_ADDR_MASK 0x00FFFFFF
#define ADSP2_XMEM_ERR_ADDR_MASK 0x0000FFFF
#define ADSP2_PMEM_ERR_ADDR_MASK 0x7FFF0000
#define ADSP2_PMEM_ERR_ADDR_SHIFT 16
#define ADSP2_WDT_ENA_MASK 0xFFFFFFFD

#define ADSP2_LOCK_REGION_SHIFT 16

#define ADSP_MAX_STD_CTRL_SIZE 512

#define WM_ADSP_ACKED_CTL_TIMEOUT_MS 100
#define WM_ADSP_ACKED_CTL_N_QUICKPOLLS 10
#define WM_ADSP_ACKED_CTL_MIN_VALUE 0
#define WM_ADSP_ACKED_CTL_MAX_VALUE 0xFFFFFF

/*
 * Event control messages
 */
#define WM_ADSP_FW_EVENT_SHUTDOWN 0x000001

/*
 * HALO system info
 */
#define HALO_SYS_INFO_XM_SRAM_SIZE 0x00010
#define HALO_SYS_INFO_YM_SRAM_SIZE 0x00018
#define HALO_SYS_INFO_XM_BANK_SIZE 0x00038
#define HALO_SYS_INFO_YM_BANK_SIZE 0x0003c
#define HALO_AHBM_WINDOW_DEBUG_0 0x02040
#define HALO_AHBM_WINDOW_DEBUG_1 0x02044

/*
 * HALO core
 */
#define HALO_SAMPLE_RATE_RX1 0x00080
#define HALO_SAMPLE_RATE_TX1 0x00280
#define HALO_SCRATCH1 0x005c0
#define HALO_CCM_CORE_CONTROL 0x41000

#define HALO_WDT_CONTROL 0x47000
/*
 * HALO Lock support
 */
#define HALO_MPU_UNLOCK_CODE_0 0x5555
#define HALO_MPU_UNLOCK_CODE_1 0xaaaa

/*
 * HALO MPU banks
 */
#define HALO_MPU_XMEM_ACCESS_0 0x43000
#define HALO_MPU_YMEM_ACCESS_0 0x43004
#define HALO_MPU_WINDOW_ACCESS_0 0x43008
#define HALO_MPU_XREG_ACCESS_0 0x4300C
#define HALO_MPU_YREG_ACCESS_0 0x43014
#define HALO_MPU_XMEM_ACCESS_1 0x43018
#define HALO_MPU_YMEM_ACCESS_1 0x4301C
#define HALO_MPU_WINDOW_ACCESS_1 0x43020
#define HALO_MPU_XREG_ACCESS_1 0x43024
#define HALO_MPU_YREG_ACCESS_1 0x4302C
#define HALO_MPU_XMEM_ACCESS_2 0x43030
#define HALO_MPU_YMEM_ACCESS_2 0x43034
#define HALO_MPU_WINDOW_ACCESS_2 0x43038
#define HALO_MPU_XREG_ACCESS_2 0x4303C
#define HALO_MPU_YREG_ACCESS_2 0x43044
#define HALO_MPU_XMEM_ACCESS_3 0x43048
#define HALO_MPU_YMEM_ACCESS_3 0x4304C
#define HALO_MPU_WINDOW_ACCESS_3 0x43050
#define HALO_MPU_XREG_ACCESS_3 0x43054
#define HALO_MPU_YREG_ACCESS_3 0x4305C
#define HALO_MPU_XM_VIO_ADDR 0x43100
#define HALO_MPU_XM_VIO_STATUS 0x43104
#define HALO_MPU_YM_VIO_ADDR 0x43108
#define HALO_MPU_YM_VIO_STATUS 0x4310C
#define HALO_MPU_PM_VIO_ADDR 0x43110
#define HALO_MPU_PM_VIO_STATUS 0x43114
#define HALO_MPU_LOCK_CONFIG 0x43140

/*
 * HALO stream arb
 */
#define HALO_STREAM_ARB_MSTR0_CONFIG_0 0x45000
#define HALO_STREAM_ARB_MSTR0_CONFIG_1 0x45004
#define HALO_STREAM_ARB_MSTR0_CONFIG_2 0x45008
#define HALO_STREAM_ARB_MSTR1_CONFIG_0 0x45010
#define HALO_STREAM_ARB_MSTR1_CONFIG_1 0x45014
#define HALO_STREAM_ARB_MSTR1_CONFIG_2 0x45018
#define HALO_STREAM_ARB_MSTR2_CONFIG_0 0x45020
#define HALO_STREAM_ARB_MSTR2_CONFIG_1 0x45024
#define HALO_STREAM_ARB_MSTR2_CONFIG_2 0x45028
#define HALO_STREAM_ARB_MSTR3_CONFIG_0 0x45030
#define HALO_STREAM_ARB_MSTR3_CONFIG_1 0x45034
#define HALO_STREAM_ARB_MSTR3_CONFIG_2 0x45038
#define HALO_STREAM_ARB_MSTR4_CONFIG_0 0x45040
#define HALO_STREAM_ARB_MSTR4_CONFIG_1 0x45044
#define HALO_STREAM_ARB_MSTR4_CONFIG_2 0x45048
#define HALO_STREAM_ARB_MSTR5_CONFIG_0 0x45050
#define HALO_STREAM_ARB_MSTR5_CONFIG_1 0x45054
#define HALO_STREAM_ARB_MSTR5_CONFIG_2 0x45058

#define HALO_STREAM_ARB_TX1_CONFIG_0 0x45200
#define HALO_STREAM_ARB_TX1_CONFIG_1 0x45204
#define HALO_STREAM_ARB_TX2_CONFIG_0 0x45208
#define HALO_STREAM_ARB_TX2_CONFIG_1 0x4520C
#define HALO_STREAM_ARB_TX3_CONFIG_0 0x45210
#define HALO_STREAM_ARB_TX3_CONFIG_1 0x45214
#define HALO_STREAM_ARB_TX4_CONFIG_0 0x45218
#define HALO_STREAM_ARB_TX4_CONFIG_1 0x4521C
#define HALO_STREAM_ARB_TX5_CONFIG_0 0x45220
#define HALO_STREAM_ARB_TX5_CONFIG_1 0x45224
#define HALO_STREAM_ARB_TX6_CONFIG_0 0x45228
#define HALO_STREAM_ARB_TX6_CONFIG_1 0x4522C
#define HALO_STREAM_ARB_TX7_CONFIG_0 0x45230
#define HALO_STREAM_ARB_TX7_CONFIG_1 0x45234
#define HALO_STREAM_ARB_TX8_CONFIG_0 0x45238
#define HALO_STREAM_ARB_TX8_CONFIG_1 0x4523C
#define HALO_STREAM_ARB_RX1_CONFIG_0 0x45400
#define HALO_STREAM_ARB_RX1_CONFIG_1 0x45404
#define HALO_STREAM_ARB_RX2_CONFIG_0 0x45408
#define HALO_STREAM_ARB_RX2_CONFIG_1 0x4540C
#define HALO_STREAM_ARB_RX3_CONFIG_0 0x45410
#define HALO_STREAM_ARB_RX3_CONFIG_1 0x45414
#define HALO_STREAM_ARB_RX4_CONFIG_0 0x45418
#define HALO_STREAM_ARB_RX4_CONFIG_1 0x4541C
#define HALO_STREAM_ARB_RX5_CONFIG_0 0x45420
#define HALO_STREAM_ARB_RX5_CONFIG_1 0x45424
#define HALO_STREAM_ARB_RX6_CONFIG_0 0x45428
#define HALO_STREAM_ARB_RX6_CONFIG_1 0x4542C
#define HALO_STREAM_ARB_RX7_CONFIG_0 0x45430
#define HALO_STREAM_ARB_RX7_CONFIG_1 0x45434
#define HALO_STREAM_ARB_RX8_CONFIG_0 0x45438
#define HALO_STREAM_ARB_RX8_CONFIG_1 0x4543C

#define HALO_STREAM_ARB_IRQ0_CONFIG_0 0x45600
#define HALO_STREAM_ARB_IRQ0_CONFIG_1 0x45604
#define HALO_STREAM_ARB_IRQ0_CONFIG_2 0x45608
#define HALO_STREAM_ARB_IRQ1_CONFIG_0 0x45610
#define HALO_STREAM_ARB_IRQ1_CONFIG_1 0x45614
#define HALO_STREAM_ARB_IRQ1_CONFIG_2 0x45618
#define HALO_STREAM_ARB_IRQ2_CONFIG_0 0x45620
#define HALO_STREAM_ARB_IRQ2_CONFIG_1 0x45624
#define HALO_STREAM_ARB_IRQ2_CONFIG_2 0x45628
#define HALO_STREAM_ARB_IRQ3_CONFIG_0 0x45630
#define HALO_STREAM_ARB_IRQ3_CONFIG_1 0x45634
#define HALO_STREAM_ARB_IRQ3_CONFIG_2 0x45638
#define HALO_STREAM_ARB_IRQ4_CONFIG_0 0x45640
#define HALO_STREAM_ARB_IRQ4_CONFIG_1 0x45644
#define HALO_STREAM_ARB_IRQ4_CONFIG_2 0x45648
#define HALO_STREAM_ARB_IRQ5_CONFIG_0 0x45650
#define HALO_STREAM_ARB_IRQ5_CONFIG_1 0x45654
#define HALO_STREAM_ARB_IRQ5_CONFIG_2 0x45658
#define HALO_STREAM_ARB_IRQ6_CONFIG_0 0x45660
#define HALO_STREAM_ARB_IRQ6_CONFIG_1 0x45664
#define HALO_STREAM_ARB_IRQ6_CONFIG_2 0x45668
#define HALO_STREAM_ARB_IRQ7_CONFIG_0 0x45670
#define HALO_STREAM_ARB_IRQ7_CONFIG_1 0x45674
#define HALO_STREAM_ARB_IRQ7_CONFIG_2 0x45678

#define HALO_INTP_CTL_NMI_CONTROL 0x46008
#define HALO_INTP_CTL_IRQ_FLUSH 0x46020

/*
 * HALO_AHBM_WINDOW_DEBUG_1
 */
#define HALO_AHBM_CORE_ERR_ADDR_MASK 0x0fffff00
#define HALO_AHBM_CORE_ERR_ADDR_SHIFT 8
#define HALO_AHBM_ADDR_ERR_MASK 0x00000080
#define HALO_AHBM_LOCKED_ERR_MASK 0x00000040
#define HALO_AHBM_SIZE_ERR_MASK 0x00000020
#define HALO_AHBM_MODE_ERR_MASK 0x00000010
#define HALO_AHBM_AHB_ERR_MASK 0x00000001

/*
 * HALO_SAMPLE_RATE_[RX|TX]n
 */
#define HALO_DSP_RATE_SHIFT 0
#define HALO_DSP_RATE_MASK 0x1f

/*
 * HALO_CCM_CORE_CONTROL
 */
#define HALO_CORE_EN 0x00000001
#define HALO_CORE_EN_MASK 0x00000001
#define HALO_CORE_EN_SHIFT 0
#define HALO_CORE_EN_WIDTH 1
#define HALO_CORE_RESET 0x00000200
/*
 * HALO_WDT_CONTROL
 */
#define HALO_WDT_EN_MASK 0x00000001
/*
 * HALO_MPU_?M_VIO_STATUS
 */
#define HALO_MPU_VIO_STS_MASK 0x007e0000
#define HALO_MPU_VIO_STS_SHIFT 17
#define HALO_MPU_VIO_ERR_MASK 0x00010000
#define HALO_MPU_VIO_ERR_SHIFT 16
#define HALO_MPU_VIO_ERR_WR_MASK 0x00008000
#define HALO_MPU_VIO_ERR_WR_SHIFT 15
#define HALO_MPU_VIO_ERR_SRC_MASK 0x00007fff
#define HALO_MPU_VIO_ERR_SRC_SHIFT 0

#define HALO_MPU_VIO_SRAM 0x01
#define HALO_MPU_VIO_REG 0x02
#define HALO_MPU_VIO_AHB 0x04
#define HALO_MPU_VIO_EREG 0x08
#define HALO_MPU_VIO_EXTERNAL_MEM 0x10
#define HALO_MPU_VIO_NON_EXIST 0x20

/*
 * HALO_STREAM_ARB_MSTRn_CONFIG_0
 */
#define HALO_STREAM_ARB_MSTR_EN_MASK 0x1

/*
 * HALO_STREAM_ARB_[TX|RX]n_CONFIG_0
 * HALO_STREAM_ARB_IRQn_CONFIG_0
 */
#define HALO_STREAM_ARB_MSTR_SEL_DEFAULT 0xfc

/* HALO MPU bank access registers are configured by the fixed 23-entry
 * sequence in wm_halo_configure_mpu() (recovered from the stock
 * audio_cirrus_wm_adsp.ko wm_halo_event); the old halo_mpu_access[]
 * dynamic table is no longer used.
 */

struct wm_adsp_buf {
	struct list_head list;
	void *buf;
};

static struct wm_adsp_buf *wm_adsp_buf_alloc(const void *src, size_t len,
					     struct list_head *list)
{
	struct wm_adsp_buf *buf = kzalloc(sizeof(*buf), GFP_KERNEL);

	if (buf == NULL)
		return NULL;

	buf->buf = kmalloc(len, GFP_KERNEL | GFP_DMA);
	if (!buf->buf) {
		kfree(buf);
		return NULL;
	}
	memcpy(buf->buf, src, len);

	if (list)
		list_add_tail(&buf->list, list);

	return buf;
}

static void wm_adsp_buf_free(struct list_head *list)
{
	while (!list_empty(list)) {
		struct wm_adsp_buf *buf =
			list_first_entry(list, struct wm_adsp_buf, list);
		list_del(&buf->list);
		kfree(buf->buf);
		kfree(buf);
	}
}

#define WM_ADSP_FW_MBC_VSS 0
#define WM_ADSP_FW_HIFI 1
#define WM_ADSP_FW_TX 2
#define WM_ADSP_FW_TX_SPK 3
#define WM_ADSP_FW_RX 4
#define WM_ADSP_FW_RX_ANC 5
#define WM_ADSP_FW_CTRL 6
#define WM_ADSP_FW_ASR 7
#define WM_ADSP_FW_TRACE 8
#define WM_ADSP_FW_SPK_PROT 9
#define WM_ADSP_FW_DIAG 10
#define WM_ADSP_FW_CALIB 11
#define WM_ADSP_FW_MISC 12

#define WM_ADSP_NUM_FW 13

#define WM_VPU_FW_MISC 0
#define WM_VPU_NUM_FW 1

static const char *wm_vpu_fw_text[WM_VPU_NUM_FW] = {
	[WM_VPU_FW_MISC] = "Misc",
};

/*
 * No CAL_R/ambient defaults are seeded in wm_halo_init(): stock
 * wm_halo_init() contains no calibration initialisation at all.
 * This constant is only the stock HAL checksum rule
 * (CAL_CHECKSUM = CAL_R + 1) used when CAL_Z is explicitly set.
 */
#define CAL_STATUS_DEFAULT 1

static const char *wm_adsp_fw_text[WM_ADSP_NUM_FW] = {
	[WM_ADSP_FW_MBC_VSS] = "MBC/VSS", [WM_ADSP_FW_HIFI] = "MasterHiFi",
	[WM_ADSP_FW_TX] = "Tx",		  [WM_ADSP_FW_TX_SPK] = "Tx Speaker",
	[WM_ADSP_FW_RX] = "Rx",		  [WM_ADSP_FW_RX_ANC] = "Rx ANC",
	[WM_ADSP_FW_CTRL] = "Voice Ctrl", [WM_ADSP_FW_ASR] = "ASR Assist",
	[WM_ADSP_FW_TRACE] = "Dbg Trace", [WM_ADSP_FW_SPK_PROT] = "Protection",
	[WM_ADSP_FW_DIAG] = "Diag",	  [WM_ADSP_FW_CALIB] = "Diag Z",
	[WM_ADSP_FW_MISC] = "Misc",
};

static const char *wm_adsp_arch_text_lower(unsigned int type)
{
	switch (type) {
	case WMFW_ADSP1:
	case WMFW_ADSP2:
	case WMFW_HALO:
		return "dsp";
	case WMFW_VPU:
		return "vpu";
	default:
		return NULL;
	}
}

static const char *wm_adsp_arch_text(unsigned int type)
{
	switch (type) {
	case WMFW_ADSP1:
	case WMFW_ADSP2:
	case WMFW_HALO:
		return "DSP";
	case WMFW_VPU:
		return "VPU";
	default:
		return NULL;
	}
}

struct wm_adsp_system_config_xm_hdr {
	__be32 sys_enable;
	__be32 fw_id;
	__be32 fw_rev;
	__be32 boot_status;
	__be32 watchdog;
	__be32 dma_buffer_size;
	__be32 rdma[6];
	__be32 wdma[8];
	__be32 build_job_name[3];
	__be32 build_job_number;
};

struct wm_halo_system_config_xm_hdr {
	__be32 halo_heartbeat;
	__be32 build_job_name[3];
	__be32 build_job_number;
};

struct wm_adsp_alg_xm_struct {
	__be32 magic;
	__be32 smoothing;
	__be32 threshold;
	__be32 host_buf_ptr;
	__be32 start_seq;
	__be32 high_water_mark;
	__be32 low_water_mark;
	__be64 smoothed_power;
};

struct wm_adsp_buffer {
	__be32 X_buf_base; /* XM base addr of first X area */
	__be32 X_buf_size; /* Size of 1st X area in words */
	__be32 X_buf_base2; /* XM base addr of 2nd X area */
	__be32 X_buf_brk; /* Total X size in words */
	__be32 Y_buf_base; /* YM base addr of Y area */
	__be32 wrap; /* Total size X and Y in words */
	__be32 high_water_mark; /* Point at which IRQ is asserted */
	__be32 irq_count; /* bits 1-31 count IRQ assertions */
	__be32 irq_ack; /* acked IRQ count, bit 0 enables IRQ */
	__be32 next_write_index; /* word index of next write */
	__be32 next_read_index; /* word index of next read */
	__be32 error; /* error if any */
	__be32 oldest_block_index; /* word index of oldest surviving */
	__be32 requested_rewind; /* how many blocks rewind was done */
	__be32 reserved_space; /* internal */
	__be32 min_free; /* min free space since stream start */
	__be32 blocks_written[2]; /* total blocks written (64 bit) */
	__be32 words_written[2]; /* total words written (64 bit) */
};

struct wm_adsp_compr;

struct wm_adsp_compr_buf {
	struct wm_adsp *dsp;
	struct wm_adsp_compr *compr;

	struct wm_adsp_buffer_region *regions;
	u32 host_buf_ptr;

	u32 error;
	u32 irq_count;
	int read_index;
	int avail;
};

struct wm_adsp_compr {
	struct wm_adsp *dsp;
	struct wm_adsp_compr_buf *buf;

	struct snd_compr_stream *stream;
	struct snd_compressed_buffer size;

	u32 *raw_buf;
	unsigned int copied_total;

	unsigned int sample_rate;
};

#define WM_ADSP_DATA_WORD_SIZE 3

#define WM_ADSP_MIN_FRAGMENTS 1
#define WM_ADSP_MAX_FRAGMENTS 256
#define WM_ADSP_MIN_FRAGMENT_SIZE (64 * WM_ADSP_DATA_WORD_SIZE)
#define WM_ADSP_MAX_FRAGMENT_SIZE (4096 * WM_ADSP_DATA_WORD_SIZE)

#define WM_ADSP_ALG_XM_STRUCT_MAGIC 0x49aec7

#define HOST_BUFFER_FIELD(field)                                               \
	(offsetof(struct wm_adsp_buffer, field) / sizeof(__be32))

#define ALG_XM_FIELD(field)                                                    \
	(offsetof(struct wm_adsp_alg_xm_struct, field) / sizeof(__be32))

static int wm_adsp_buffer_init(struct wm_adsp *dsp);
static int wm_adsp_buffer_free(struct wm_adsp *dsp);

struct wm_adsp_buffer_region {
	unsigned int offset;
	unsigned int cumulative_size;
	unsigned int mem_type;
	unsigned int base_addr;
};

static struct wm_adsp_buffer_region_def default_regions[] = {
	{
		.mem_type = WMFW_ADSP2_XM,
		.base_offset = HOST_BUFFER_FIELD(X_buf_base),
		.size_offset = HOST_BUFFER_FIELD(X_buf_size),
	},
	{
		.mem_type = WMFW_ADSP2_XM,
		.base_offset = HOST_BUFFER_FIELD(X_buf_base2),
		.size_offset = HOST_BUFFER_FIELD(X_buf_brk),
	},
	{
		.mem_type = WMFW_ADSP2_YM,
		.base_offset = HOST_BUFFER_FIELD(Y_buf_base),
		.size_offset = HOST_BUFFER_FIELD(wrap),
	},
};

static struct wm_adsp_fw_caps ctrl_caps[] = {
	{
		.id = SND_AUDIOCODEC_BESPOKE,
		.desc = {
			.max_ch = 8,
			.sample_rates = { 16000 },
			.num_sample_rates = 1,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.num_regions = ARRAY_SIZE(default_regions),
		.region_defs = default_regions,
	},
};

static struct wm_adsp_fw_caps trace_caps[] = {
	{
		.id = SND_AUDIOCODEC_BESPOKE,
		.desc = {
			.max_ch = 8,
			.sample_rates = {
				4000, 8000, 11025, 12000, 16000, 22050,
				24000, 32000, 44100, 48000, 64000, 88200,
				96000, 176400, 192000
			},
			.num_sample_rates = 15,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.num_regions = ARRAY_SIZE(default_regions),
		.region_defs = default_regions,
	},
};

static struct wm_adsp_fw_defs wm_adsp_fw[WM_ADSP_NUM_FW] = {
	[WM_ADSP_FW_MBC_VSS] =  { .file = "mbc-vss" },
	[WM_ADSP_FW_HIFI] =     { .file = "hifi" },
	[WM_ADSP_FW_TX] =       { .file = "tx" },
	[WM_ADSP_FW_TX_SPK] =   { .file = "tx-spk" },
	[WM_ADSP_FW_RX] =       { .file = "rx" },
	[WM_ADSP_FW_RX_ANC] =   { .file = "rx-anc" },
	[WM_ADSP_FW_CTRL] =     {
		.file = "ctrl",
		.compr_direction = SND_COMPRESS_CAPTURE,
		.num_caps = ARRAY_SIZE(ctrl_caps),
		.caps = ctrl_caps,
		.voice_trigger = true,
	},
	[WM_ADSP_FW_ASR] =      { .file = "asr" },
	[WM_ADSP_FW_TRACE] =    {
		.file = "trace",
		.compr_direction = SND_COMPRESS_CAPTURE,
		.num_caps = ARRAY_SIZE(trace_caps),
		.caps = trace_caps,
	},
	[WM_ADSP_FW_SPK_PROT] = { .file = "spk-prot" },
	[WM_ADSP_FW_DIAG] =     { .file = "diag" },
	[WM_ADSP_FW_CALIB] =     { .file = "diag-z" },
	[WM_ADSP_FW_MISC] =     { .file = "misc" },
};

static const struct {
	const char *file;
} wm_vpu_fw[WM_VPU_NUM_FW] = {
	[WM_VPU_FW_MISC] = { .file = "misc" },
};

struct wm_coeff_ctl_ops {
	int (*xget)(struct snd_kcontrol *kcontrol,
		    struct snd_ctl_elem_value *ucontrol);
	int (*xput)(struct snd_kcontrol *kcontrol,
		    struct snd_ctl_elem_value *ucontrol);
};

struct wm_coeff_ctl {
	const char *name;
	const char *fw_name;
	/* Subname is needed to match with firmwanre */
	const char *subname;
	unsigned int subname_len;
	struct wm_adsp_alg_region alg_region;
	struct wm_coeff_ctl_ops ops;
	struct wm_adsp *dsp;
	unsigned int enabled : 1;
	struct list_head list;
	void *cache;
	unsigned int offset;
	size_t len;
	unsigned int set : 1;
	struct soc_bytes_ext bytes_ext;
	unsigned int flags;
	unsigned int type;
};

static const char *wm_adsp_mem_region_name(unsigned int type)
{
	switch (type) {
	case WMFW_ADSP1_PM:
		return "PM";
	case WMFW_HALO_PM_PACKED:
		return "PM_PACKED";
	case WMFW_ADSP1_DM:
		return "DM";
	case WMFW_ADSP2_XM:
		return "XM";
	case WMFW_HALO_XM_PACKED:
		return "XM_PACKED";
	case WMFW_ADSP2_YM:
		return "YM";
	case WMFW_HALO_YM_PACKED:
		return "YM_PACKED";
	case WMFW_ADSP1_ZM:
		return "ZM";
	case WMFW_VPU_DM:
		return "DM";
	default:
		return NULL;
	}
}
static int wm_halo_apply_calibration(struct snd_soc_dapm_widget *w);
static int wm_adsp_k_ctl_put(struct wm_adsp *dsp, const char *name, int value);
#ifdef CONFIG_DEBUG_FS
static void wm_adsp_debugfs_save_wmfwname(struct wm_adsp *dsp, const char *s)
{
	char *tmp = kasprintf(GFP_KERNEL, "%s\n", s);

	kfree(dsp->wmfw_file_name);
	dsp->wmfw_file_name = tmp;
}

static void wm_adsp_debugfs_save_binname(struct wm_adsp *dsp, const char *s)
{
	char *tmp = kasprintf(GFP_KERNEL, "%s\n", s);

	kfree(dsp->bin_file_name);
	dsp->bin_file_name = tmp;
}

static void wm_adsp_debugfs_clear(struct wm_adsp *dsp)
{
	kfree(dsp->wmfw_file_name);
	kfree(dsp->bin_file_name);
	dsp->wmfw_file_name = NULL;
	dsp->bin_file_name = NULL;
}

static ssize_t wm_adsp_debugfs_wmfw_read(struct file *file,
					 char __user *user_buf, size_t count,
					 loff_t *ppos)
{
	struct wm_adsp *dsp = file->private_data;
	ssize_t ret;

	mutex_lock(&dsp->pwr_lock);

	if (!dsp->wmfw_file_name || !dsp->booted)
		ret = 0;
	else
		ret = simple_read_from_buffer(user_buf, count, ppos,
					      dsp->wmfw_file_name,
					      strlen(dsp->wmfw_file_name));

	mutex_unlock(&dsp->pwr_lock);
	return ret;
}

static ssize_t wm_adsp_debugfs_bin_read(struct file *file,
					char __user *user_buf, size_t count,
					loff_t *ppos)
{
	struct wm_adsp *dsp = file->private_data;
	ssize_t ret;

	mutex_lock(&dsp->pwr_lock);

	if (!dsp->bin_file_name || !dsp->booted)
		ret = 0;
	else
		ret = simple_read_from_buffer(user_buf, count, ppos,
					      dsp->bin_file_name,
					      strlen(dsp->bin_file_name));

	mutex_unlock(&dsp->pwr_lock);
	return ret;
}

static const struct {
	const char *name;
	const struct file_operations fops;
} wm_adsp_debugfs_fops[] = {
	{
		.name = "wmfw_file_name",
		.fops = {
			.open = simple_open,
			.read = wm_adsp_debugfs_wmfw_read,
		},
	},
	{
		.name = "bin_file_name",
		.fops = {
			.open = simple_open,
			.read = wm_adsp_debugfs_bin_read,
		},
	},
};

static void wm_adsp2_init_debugfs(struct wm_adsp *dsp,
				  struct snd_soc_component *component)
{
	struct dentry *root = NULL;
	int i;

	if (!component->debugfs_root) {
		adsp_err(dsp, "No codec debugfs root\n");
		goto err;
	}

	root = debugfs_create_dir(dsp->name, component->debugfs_root);

	if (!root)
		goto err;

	if (!debugfs_create_bool("booted", 0444, root, &dsp->booted))
		goto err;

	if (!debugfs_create_bool("running", 0444, root, &dsp->running))
		goto err;

	if (!debugfs_create_x32("fw_id", 0444, root, &dsp->fw_id))
		goto err;

	if (!debugfs_create_x32("fw_version", 0444, root, &dsp->fw_id_version))
		goto err;

	for (i = 0; i < ARRAY_SIZE(wm_adsp_debugfs_fops); ++i) {
		if (!debugfs_create_file(wm_adsp_debugfs_fops[i].name, 0444,
					 root, dsp,
					 &wm_adsp_debugfs_fops[i].fops))
			goto err;
	}

	dsp->debugfs_root = root;
	return;

err:
	debugfs_remove_recursive(root);
	adsp_err(dsp, "Failed to create debugfs\n");
}

static void wm_adsp2_cleanup_debugfs(struct wm_adsp *dsp)
{
	wm_adsp_debugfs_clear(dsp);
	debugfs_remove_recursive(dsp->debugfs_root);
}
#else
static inline void wm_adsp2_init_debugfs(struct wm_adsp *dsp,
					 struct snd_soc_component *component)
{
}

static inline void wm_adsp2_cleanup_debugfs(struct wm_adsp *dsp)
{
}

static inline void wm_adsp_debugfs_save_wmfwname(struct wm_adsp *dsp,
						 const char *s)
{
}

static inline void wm_adsp_debugfs_save_binname(struct wm_adsp *dsp,
						const char *s)
{
}

static inline void wm_adsp_debugfs_clear(struct wm_adsp *dsp)
{
}
#endif

int wm_adsp_fw_get(struct snd_kcontrol *kcontrol,
		   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp[e->shift_l].fw;

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp_fw_get);

int wm_adsp_fw_put(struct snd_kcontrol *kcontrol,
		   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);
	int ret = 0;

	if (ucontrol->value.enumerated.item[0] == dsp[e->shift_l].fw) {
		if (dsp[e->shift_l].virt2_read)
			dev_info(dsp[e->shift_l].dev,
				 "DSPINITDIAG fw_put ctl=%s req=%u cur=%d ret=0\n",
				 kcontrol->id.name,
				 ucontrol->value.enumerated.item[0],
				 dsp[e->shift_l].fw);
		return 0;
	}

	/* Bound by this instance's firmware list, not the global
	 * table size: DT platforms have num_firmwares entries
	 * (e.g. protection/calibration) backing dsp->firmwares[],
	 * while the static fallback sets num_firmwares to
	 * ARRAY_SIZE(wm_adsp_fw), preserving the old bound there.
	 */
	if (ucontrol->value.enumerated.item[0] >=
	    dsp[e->shift_l].num_firmwares) {
		if (dsp[e->shift_l].virt2_read)
			dev_info(dsp[e->shift_l].dev,
				 "DSPINITDIAG fw_put ctl=%s req=%u cur=%d ret=-EINVAL\n",
				 kcontrol->id.name,
				 ucontrol->value.enumerated.item[0],
				 dsp[e->shift_l].fw);
		return -EINVAL;
	}

	mutex_lock(&dsp[e->shift_l].pwr_lock);

	if (dsp[e->shift_l].booted || dsp[e->shift_l].compr)
		ret = -EBUSY;
	else
		dsp[e->shift_l].fw = ucontrol->value.enumerated.item[0];

	mutex_unlock(&dsp[e->shift_l].pwr_lock);

	if (dsp[e->shift_l].virt2_read)
		dev_info(dsp[e->shift_l].dev,
			 "DSPINITDIAG fw_put ctl=%s req=%u cur=%d ret=%d\n",
			 kcontrol->id.name,
			 ucontrol->value.enumerated.item[0],
			 dsp[e->shift_l].fw, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_fw_put);

static int wm_adsp_cal_z_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp->cal_z;
	pr_info("get cal_z = %d\n", ucontrol->value.enumerated.item[0]);

	return 0;
}

static int wm_adsp_cal_z_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	dsp->cal_z = ucontrol->value.enumerated.item[0];
	dsp->cal_z_valid = true;
	/* Writing CAL_Z also stages the derived checksum
	 * (CAL_R + 1, the stock HAL rule) for the same one-time
	 * push: a CAL_Z write authorises the CAL_CHECKSUM staging
	 * even without an explicit CAL_CHKSUM write.
	 */
	dsp->cal_chksum = dsp->cal_z + CAL_STATUS_DEFAULT;
	dsp->cal_chksum_valid = true;

	pr_info("put cal_z = %d, cal_checksum = %d\n", dsp->cal_z,
		dsp->cal_chksum);

	return 0;
}

static int wm_adsp_ambient_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp->ambient;
	pr_info("get ambient = %d\n", ucontrol->value.enumerated.item[0]);

	return 0;
}

static int wm_adsp_ambient_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	dsp->ambient = ucontrol->value.enumerated.item[0];
	dsp->ambient_valid = true;

	pr_info("put ambient = %d\n", dsp->ambient);

	return 0;
}

static int wm_adsp_cal_status_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp->cal_status;
	pr_info("get calib status = %d\n", ucontrol->value.enumerated.item[0]);

	return 0;
}

static int wm_adsp_cal_status_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	dsp->cal_status = ucontrol->value.enumerated.item[0];
	dsp->cal_status_valid = true;

	pr_info("put calib status = %d\n", dsp->cal_status);

	return 0;
}

static int wm_adsp_cal_chksum_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp->cal_chksum;
	pr_info("get calib checksum = %d\n",
		ucontrol->value.enumerated.item[0]);

	return 0;
}

static int wm_adsp_cal_chksum_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	dsp->cal_chksum = ucontrol->value.enumerated.item[0];
	dsp->cal_chksum_valid = true;

	pr_info("put calib checksum = %d\n", dsp->cal_chksum);

	return 0;
}
static int wm_adsp_block_bypass_get(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	ucontrol->value.enumerated.item[0] = dsp->block_bypass;

	return 0;
}

static int wm_adsp_block_bypass_put(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsp = snd_soc_component_get_drvdata(component);

	dsp->block_bypass = ucontrol->value.enumerated.item[0];

	switch (dsp->block_bypass) {
	case 0:
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_IN_ENH",
				  0x00000000);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_EQ",
				  0x00000000);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_ACTI",
				  0x00000000);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_MBL",
				  0x00000000);
		break;
	case 1:
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_IN_ENH",
				  0x00400001);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_EQ",
				  0x00400001);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_ACTI",
				  0x00400001);
		wm_adsp_k_ctl_put(dsp, "DSP1X Protection cd BYPASS_MBL",
				  0x00400001);
		break;
	default:
		break;
	}

	pr_info("block_bypass = %d\n", dsp->block_bypass);

	return 0;
}

static const struct soc_enum wm_adsp_fw_enum[] = {
	SOC_ENUM_SINGLE(0, 0, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 1, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 2, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 3, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 4, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 5, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
	SOC_ENUM_SINGLE(0, 6, ARRAY_SIZE(wm_adsp_fw_text), wm_adsp_fw_text),
};
static const char *wm_adsp_block_bypass_text[2] = { "Off", "On" };
static const struct soc_enum wm_adsp_block_bypass_enum[] = {
	SOC_ENUM_SINGLE(0, 0, ARRAY_SIZE(wm_adsp_block_bypass_text),
			wm_adsp_block_bypass_text),
};
const struct snd_kcontrol_new wm_adsp_fw_controls[] = {
	SOC_ENUM_EXT("DSP1 Firmware", wm_adsp_fw_enum[0], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP2 Firmware", wm_adsp_fw_enum[1], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP3 Firmware", wm_adsp_fw_enum[2], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP4 Firmware", wm_adsp_fw_enum[3], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP5 Firmware", wm_adsp_fw_enum[4], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP6 Firmware", wm_adsp_fw_enum[5], wm_adsp_fw_get,
		     wm_adsp_fw_put),
	SOC_ENUM_EXT("DSP7 Firmware", wm_adsp_fw_enum[6], wm_adsp_fw_get,
		     wm_adsp_fw_put),
};
EXPORT_SYMBOL_GPL(wm_adsp_fw_controls);

const struct snd_kcontrol_new wm_adsp_cal_controls[] = {
	/* In Halo DSP, values are 24-bit */
	SOC_SINGLE_EXT("DSP Set CAL_Z", SND_SOC_NOPM, 0, 0xFFFFFF, 0,
		       wm_adsp_cal_z_get, wm_adsp_cal_z_put),
	SOC_SINGLE_EXT("DSP Set AMBIENT", SND_SOC_NOPM, 0, 0xFFFFFF, 0,
		       wm_adsp_ambient_get, wm_adsp_ambient_put),
	SOC_SINGLE_EXT("DSP Set CAL_STATUS", SND_SOC_NOPM, 0, 0xFFFFFF, 0,
		       wm_adsp_cal_status_get, wm_adsp_cal_status_put),
	SOC_SINGLE_EXT("DSP Set CAL_CHKSUM", SND_SOC_NOPM, 0, 0xFFFFFF, 0,
		       wm_adsp_cal_chksum_get, wm_adsp_cal_chksum_put),
	SOC_ENUM_EXT("DSP Block Bypass", wm_adsp_block_bypass_enum[0],
		     wm_adsp_block_bypass_get, wm_adsp_block_bypass_put),
};
EXPORT_SYMBOL_GPL(wm_adsp_cal_controls);
static const struct snd_kcontrol_new wm_adsp_ao_fw_controls[] = {
	SOC_ENUM_EXT("DSP1AO Firmware", wm_adsp_fw_enum[0], wm_adsp_fw_get,
		     wm_adsp_fw_put),
};
static struct wm_adsp_region const *wm_adsp_find_region(struct wm_adsp *dsp,
							int type)
{
	int i;

	for (i = 0; i < dsp->num_mems; i++)
		if (dsp->mem[i].type == type)
			return &dsp->mem[i];

	return NULL;
}

static unsigned int wm_adsp_region_to_reg(struct wm_adsp *dsp,
					  struct wm_adsp_region const *mem,
					  unsigned int offset)
{
	if (WARN_ON(!mem))
		return offset;
	switch (dsp->type) {
	case WMFW_ADSP1:
	case WMFW_ADSP2:
		switch (mem->type) {
		case WMFW_ADSP1_PM:
			return mem->base + (offset * 3);
		case WMFW_ADSP1_DM:
			return mem->base + (offset * 2);
		case WMFW_ADSP2_XM:
			return mem->base + (offset * 2);
		case WMFW_ADSP2_YM:
			return mem->base + (offset * 2);
		case WMFW_ADSP1_ZM:
			return mem->base + (offset * 2);
		default:
			WARN(1, "Unknown memory region type");
			return offset;
		}
	case WMFW_HALO:
		switch (mem->type) {
		case WMFW_ADSP2_XM:
			return mem->base + (offset * 4);
		case WMFW_ADSP2_YM:
			return mem->base + (offset * 4);
		case WMFW_HALO_XM_PACKED:
			return (mem->base + (offset * 3)) & ~0x3;
		case WMFW_HALO_YM_PACKED:
			return (mem->base + (offset * 3)) & ~0x3;
		case WMFW_HALO_PM_PACKED:
			return mem->base + (offset * 5);
		default:
			WARN(1, "Unknown memory region type");
			return offset;
		}
	case WMFW_VPU:
		switch (mem->type) {
		case WMFW_VPU_DM:
			return mem->base + (offset * 4);
		default:
			WARN(1, "Unknown memory region type");
			return offset;
		}
	default:
		WARN(1, "Unknown DSP type");
		return offset;
	}
}
static int wm_adsp2_raw_read(size_t maxbulk, struct regmap *map,
			     unsigned int reg, void *val, size_t len)
{
	int ret;
	size_t read_len = 0;
	size_t toread_len;

	while ((len - read_len) > 0) {
		toread_len =
			(len - read_len) > maxbulk ? maxbulk : (len - read_len);
		ret = regmap_raw_read(map, reg + read_len, val + read_len,
				      toread_len);
		if (ret < 0)
			return ret;
		read_len += toread_len;
	}

	return 0;
}

static void wm_adsp2_show_fw_status(struct wm_adsp *dsp)
{
	u16 scratch[4];
	int ret;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap,
				dsp->base + ADSP2_SCRATCH0, scratch,
				sizeof(scratch));
	if (ret) {
		adsp_err(dsp, "Failed to read SCRATCH regs: %d\n", ret);
		return;
	}

	adsp_dbg(dsp, "FW SCRATCH 0:0x%x 1:0x%x 2:0x%x 3:0x%x\n",
		 be16_to_cpu(scratch[0]), be16_to_cpu(scratch[1]),
		 be16_to_cpu(scratch[2]), be16_to_cpu(scratch[3]));
}

static void wm_adsp2v2_show_fw_status(struct wm_adsp *dsp)
{
	u32 scratch[2];
	int ret;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap,
				dsp->base + ADSP2V2_SCRATCH0_1, scratch,
				sizeof(scratch));

	if (ret) {
		adsp_err(dsp, "Failed to read SCRATCH regs: %d\n", ret);
		return;
	}

	scratch[0] = be32_to_cpu(scratch[0]);
	scratch[1] = be32_to_cpu(scratch[1]);

	adsp_dbg(dsp, "FW SCRATCH 0:0x%x 1:0x%x 2:0x%x 3:0x%x\n",
		 scratch[0] & 0xFFFF, scratch[0] >> 16, scratch[1] & 0xFFFF,
		 scratch[1] >> 16);
}

static void wm_halo_show_fw_status(struct wm_adsp *dsp)
{
	u32 scratch[4];
	int ret;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, dsp->base + HALO_SCRATCH1,
				scratch, sizeof(scratch));
	if (ret) {
		adsp_err(dsp, "Failed to read SCRATCH regs: %d\n", ret);
		return;
	}

	adsp_dbg(dsp, "FW SCRATCH 1:0x%x 2:0x%x 3:0x%x 4:0x%x\n",
		 be32_to_cpu(scratch[0]), be32_to_cpu(scratch[1]),
		 be32_to_cpu(scratch[2]), be32_to_cpu(scratch[3]));
}

static inline struct wm_coeff_ctl *bytes_ext_to_ctl(struct soc_bytes_ext *ext)
{
	return container_of(ext, struct wm_coeff_ctl, bytes_ext);
}

static int wm_coeff_base_reg(struct wm_coeff_ctl *ctl, unsigned int *reg)
{
	const struct wm_adsp_alg_region *alg_region = &ctl->alg_region;
	struct wm_adsp *dsp = ctl->dsp;
	const struct wm_adsp_region *mem;

	mem = wm_adsp_find_region(dsp, alg_region->type);
	if (!mem) {
		adsp_err(dsp, "No base for region %x\n", alg_region->type);
		return -EINVAL;
	}

	*reg = wm_adsp_region_to_reg(dsp, mem,
				     ctl->alg_region.base + ctl->offset);

	return 0;
}

static int wm_coeff_info(struct snd_kcontrol *kctl,
			 struct snd_ctl_elem_info *uinfo)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);

	switch (ctl->type) {
	case WMFW_CTL_TYPE_ACKED:
		uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
		uinfo->value.integer.min = WM_ADSP_ACKED_CTL_MIN_VALUE;
		uinfo->value.integer.max = WM_ADSP_ACKED_CTL_MAX_VALUE;
		uinfo->value.integer.step = 1;
		uinfo->count = 1;
		break;
	default:
		uinfo->type = SNDRV_CTL_ELEM_TYPE_BYTES;
		uinfo->count = ctl->len;
		break;
	}

	return 0;
}

static int wm_coeff_write_acked_control(struct wm_coeff_ctl *ctl,
					unsigned int event_id)
{
	struct wm_adsp *dsp = ctl->dsp;
	u32 val = cpu_to_be32(event_id);
	unsigned int reg;
	int i, ret;

	ret = wm_coeff_base_reg(ctl, &reg);
	if (ret)
		return ret;

	adsp_dbg(dsp, "Sending 0x%x to acked control alg 0x%x %s:0x%x\n",
		 event_id, ctl->alg_region.alg,
		 wm_adsp_mem_region_name(ctl->alg_region.type), ctl->offset);

	ret = regmap_raw_write(dsp->regmap, reg, &val, sizeof(val));
	if (ret) {
		adsp_err(dsp, "Failed to write %x: %d\n", reg, ret);
		return ret;
	}

	/*
	 * Poll for ack, we initially poll at ~1ms intervals for firmwares
	 * that respond quickly, then go to ~10ms polls. A firmware is unlikely
	 * to ack instantly so we do the first 1ms delay before reading the
	 * control to avoid a pointless bus transaction
	 */
	for (i = 0; i < WM_ADSP_ACKED_CTL_TIMEOUT_MS;) {
		switch (i) {
		case 0 ... WM_ADSP_ACKED_CTL_N_QUICKPOLLS - 1:
			usleep_range(1000, 2000);
			i++;
			break;
		default:
			usleep_range(10000, 20000);
			i += 10;
			break;
		}

		ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, reg, &val,
					sizeof(val));
		if (ret) {
			adsp_err(dsp, "Failed to read %x: %d\n", reg, ret);
			return ret;
		}

		if (val == 0) {
			adsp_dbg(dsp, "Acked control ACKED at poll %u\n", i);
			return 0;
		}
	}

	adsp_warn(dsp, "Acked control @0x%x alg:0x%x %s:0x%x timed out\n", reg,
		  ctl->alg_region.alg,
		  wm_adsp_mem_region_name(ctl->alg_region.type), ctl->offset);

	return -ETIMEDOUT;
}

/* R4.9 DSPINITDIAG: coeff subnames whose bus writes are logged
 * (read-only observation, only when virt2_read is on) at stream
 * start: HAL calibration, channel balance and the fast-switch
 * delta download.  CH_BAL is the subname the protection firmware
 * publishes; CSPL_CHANNEL_BALANCE is kept for completeness. */
static bool wm_adsp_dspinitdiag_watched(const char *subname)
{
	if (!subname)
		return false;
	return !strcmp(subname, "CAL_R") ||
		!strcmp(subname, "CAL_AMBIENT") ||
		!strcmp(subname, "CAL_STATUS") ||
		!strcmp(subname, "CAL_CHECKSUM") ||
		!strcmp(subname, "CH_BAL") ||
		!strcmp(subname, "CSPL_CHANNEL_BALANCE") ||
		!strcmp(subname, "CSPL_UPDATE_PARAMS_CONFIG") ||
		!strcmp(subname, "CSPL_COMMAND");
}

static int wm_coeff_write_control(struct wm_coeff_ctl *ctl, const void *buf,
				  size_t len)
{
	struct wm_adsp *dsp = ctl->dsp;
	void *scratch;
	int ret;
	unsigned int reg;

	ret = wm_coeff_base_reg(ctl, &reg);
	if (ret)
		return ret;

	scratch = kmemdup(buf, len, GFP_KERNEL | GFP_DMA);
	if (!scratch)
		return -ENOMEM;

	ret = regmap_raw_write(dsp->regmap, reg, scratch, len);
	/* R4.9 DSPINITDIAG: this funnel covers wm_adsp_write_ctl(),
	 * wm_coeff_put/tlv puts while running, wm_coeff_k_put() and
	 * the wm_coeff_sync_controls() flush of HAL-cached puts at
	 * POST_PMU, so the logged ret is the actual bus-write result. */
	if (dsp->virt2_read && wm_adsp_dspinitdiag_watched(ctl->subname))
		adsp_info(dsp, "DSPINITDIAG coeff=%s len=%zu ret=%d\n",
			  ctl->subname, len, ret);
	if (ret) {
		adsp_err(dsp, "Failed to write %zu bytes to %x: %d\n", len, reg,
			 ret);
		kfree(scratch);
		return ret;
	}
	adsp_dbg(dsp, "Wrote %zu bytes to %x\n", len, reg);

	kfree(scratch);

	return 0;
}

static int wm_coeff_put(struct snd_kcontrol *kctl,
			struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	char *p = ucontrol->value.bytes.data;
	int ret = 0;

	mutex_lock(&ctl->dsp->pwr_lock);

	if (ctl->flags & WMFW_CTL_FLAG_VOLATILE)
		ret = -EPERM;
	else
		memcpy(ctl->cache, p, ctl->len);

	ctl->set = 1;
	if (ctl->enabled && ctl->dsp->running)
		ret = wm_coeff_write_control(ctl, p, ctl->len);

	mutex_unlock(&ctl->dsp->pwr_lock);

	return ret;
}

static int wm_coeff_tlv_put(struct snd_kcontrol *kctl,
			    const unsigned int __user *bytes, unsigned int size)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	int ret = 0;

	mutex_lock(&ctl->dsp->pwr_lock);

	if (copy_from_user(ctl->cache, bytes, size)) {
		ret = -EFAULT;
	} else {
		ctl->set = 1;
		if (ctl->enabled && ctl->dsp->running)
			ret = wm_coeff_write_control(ctl, ctl->cache, size);
		else if (ctl->flags & WMFW_CTL_FLAG_VOLATILE)
			ret = -EPERM;
	}

	mutex_unlock(&ctl->dsp->pwr_lock);

	return ret;
}

static int wm_coeff_put_acked(struct snd_kcontrol *kctl,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	unsigned int val = ucontrol->value.integer.value[0];
	int ret;

	if (val == 0)
		return 0; /* 0 means no event */

	mutex_lock(&ctl->dsp->pwr_lock);

	if (ctl->enabled && ctl->dsp->running)
		ret = wm_coeff_write_acked_control(ctl, val);
	else
		ret = -EPERM;

	mutex_unlock(&ctl->dsp->pwr_lock);

	if (ctl->dsp->virt2_read && wm_adsp_dspinitdiag_watched(ctl->subname))
		adsp_info(ctl->dsp, "DSPINITDIAG acked coeff=%s val=%u ret=%d\n",
			  ctl->subname, val, ret);
	return ret;
}

static int wm_coeff_read_control(struct wm_coeff_ctl *ctl, void *buf,
				 size_t len)
{
	struct wm_adsp *dsp = ctl->dsp;
	void *scratch;
	int ret;
	unsigned int reg;

	ret = wm_coeff_base_reg(ctl, &reg);
	if (ret)
		return ret;

	scratch = kmalloc(len, GFP_KERNEL | GFP_DMA);
	if (!scratch)
		return -ENOMEM;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, reg, scratch, len);
	if (ret) {
		adsp_err(dsp, "Failed to read %zu bytes from %x: %d\n", len,
			 reg, ret);
		kfree(scratch);
		return ret;
	}
	adsp_dbg(dsp, "Read %zu bytes from %x\n", len, reg);

	memcpy(buf, scratch, len);
	kfree(scratch);

	return 0;
}

static int wm_coeff_get(struct snd_kcontrol *kctl,
			struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	char *p = ucontrol->value.bytes.data;
	int ret = 0;

	mutex_lock(&ctl->dsp->pwr_lock);

	if (ctl->flags & WMFW_CTL_FLAG_VOLATILE) {
		if (ctl->enabled && ctl->dsp->running)
			ret = wm_coeff_read_control(ctl, p, ctl->len);
		else
			ret = -EPERM;
	} else {
		if (!ctl->flags && ctl->enabled && ctl->dsp->running)
			ret = wm_coeff_read_control(ctl, ctl->cache, ctl->len);

		memcpy(p, ctl->cache, ctl->len);
	}

	mutex_unlock(&ctl->dsp->pwr_lock);

	return ret;
}

static int wm_coeff_tlv_get(struct snd_kcontrol *kctl,
			    unsigned int __user *bytes, unsigned int size)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	int ret = 0;

	mutex_lock(&ctl->dsp->pwr_lock);

	if (ctl->flags & WMFW_CTL_FLAG_VOLATILE) {
		if (ctl->enabled && ctl->dsp->running)
			ret = wm_coeff_read_control(ctl, ctl->cache, size);
		else
			ret = -EPERM;
	} else {
		if (!ctl->flags && ctl->enabled && ctl->dsp->running)
			ret = wm_coeff_read_control(ctl, ctl->cache, size);
	}

	if (!ret && copy_to_user(bytes, ctl->cache, size))
		ret = -EFAULT;

	mutex_unlock(&ctl->dsp->pwr_lock);

	return ret;
}

static int wm_coeff_get_acked(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	/*
	 * Although it's not useful to read an acked control, we must satisfy
	 * user-side assumptions that all controls are readable and that a
	 * write of the same value should be filtered out (it's valid to send
	 * the same event number again to the firmware). We therefore return 0,
	 * meaning "no event" so valid event numbers will always be a change
	 */
	ucontrol->value.integer.value[0] = 0;

	return 0;
}

struct wmfw_ctl_work {
	struct wm_adsp *dsp;
	struct wm_coeff_ctl *ctl;
	struct work_struct work;
};

static unsigned int wmfw_convert_flags(unsigned int in, unsigned int len)
{
	unsigned int out, rd, wr, vol;

	if (len > ADSP_MAX_STD_CTRL_SIZE) {
		rd = SNDRV_CTL_ELEM_ACCESS_TLV_READ;
		wr = SNDRV_CTL_ELEM_ACCESS_TLV_WRITE;
		vol = SNDRV_CTL_ELEM_ACCESS_VOLATILE;

		out = SNDRV_CTL_ELEM_ACCESS_TLV_CALLBACK;
	} else {
		rd = SNDRV_CTL_ELEM_ACCESS_READ;
		wr = SNDRV_CTL_ELEM_ACCESS_WRITE;
		vol = SNDRV_CTL_ELEM_ACCESS_VOLATILE;

		out = 0;
	}

	if (in) {
		if (in & WMFW_CTL_FLAG_READABLE)
			out |= rd;
		if (in & WMFW_CTL_FLAG_WRITEABLE)
			out |= wr;
		if (in & WMFW_CTL_FLAG_VOLATILE)
			out |= vol;
	} else {
		out |= rd | wr | vol;
	}

	return out;
}

static int wmfw_add_ctl(struct wm_adsp *dsp, struct wm_coeff_ctl *ctl)
{
	struct snd_kcontrol_new *kcontrol;
	int ret;

	if (!ctl || !ctl->name)
		return -EINVAL;

	kcontrol = kzalloc(sizeof(*kcontrol), GFP_KERNEL);
	if (!kcontrol)
		return -ENOMEM;

	kcontrol->name = ctl->name;
	kcontrol->info = wm_coeff_info;
	kcontrol->iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	kcontrol->tlv.c = snd_soc_bytes_tlv_callback;
	kcontrol->private_value = (unsigned long)&ctl->bytes_ext;
	kcontrol->access = wmfw_convert_flags(ctl->flags, ctl->len);

	switch (ctl->type) {
	case WMFW_CTL_TYPE_ACKED:
		kcontrol->get = wm_coeff_get_acked;
		kcontrol->put = wm_coeff_put_acked;
		break;
	default:
		if (kcontrol->access & SNDRV_CTL_ELEM_ACCESS_TLV_CALLBACK) {
			ctl->bytes_ext.max = ctl->len;
			ctl->bytes_ext.get = wm_coeff_tlv_get;
			ctl->bytes_ext.put = wm_coeff_tlv_put;
		} else {
			kcontrol->get = wm_coeff_get;
			kcontrol->put = wm_coeff_put;
		}
		break;
	}

	ret = snd_soc_add_component_controls(dsp->component, kcontrol, 1);
	if (ret < 0)
		goto err_kcontrol;

	kfree(kcontrol);

	return 0;

err_kcontrol:
	kfree(kcontrol);
	return ret;
}

static int wm_coeff_init_control_caches(struct wm_adsp *dsp)
{
	struct wm_coeff_ctl *ctl;
	int ret;

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (!ctl->enabled || ctl->set)
			continue;
		if (ctl->flags & WMFW_CTL_FLAG_VOLATILE)
			continue;

		/*
		 * For readable controls populate the cache from the DSP memory.
		 * For non-readable controls the cache was zero-filled when
		 * created so we don't need to do anything.
		 */
		if (!ctl->flags || (ctl->flags & WMFW_CTL_FLAG_READABLE)) {
			ret = wm_coeff_read_control(ctl, ctl->cache, ctl->len);
			if (ret < 0)
				return ret;
		}
	}

	return 0;
}

static int wm_coeff_sync_controls(struct wm_adsp *dsp)
{
	struct wm_coeff_ctl *ctl;
	int ret;

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (!ctl->enabled)
			continue;
		if (ctl->set && !(ctl->flags & WMFW_CTL_FLAG_VOLATILE)) {
			ret = wm_coeff_write_control(ctl, ctl->cache, ctl->len);
			if (ret < 0)
				return ret;
		}
	}

	return 0;
}

static void wm_adsp_signal_event_controls(struct wm_adsp *dsp,
					  unsigned int event)
{
	struct wm_coeff_ctl *ctl;
	int ret;

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (ctl->type != WMFW_CTL_TYPE_HOSTEVENT)
			continue;

		if (!ctl->enabled)
			continue;

		ret = wm_coeff_write_acked_control(ctl, event);
		if (ret)
			adsp_warn(
				dsp,
				"Failed to send 0x%x event to alg 0x%x (%d)\n",
				event, ctl->alg_region.alg, ret);
	}
}

static void wm_adsp_ctl_work(struct work_struct *work)
{
	struct wmfw_ctl_work *ctl_work =
		container_of(work, struct wmfw_ctl_work, work);

	wmfw_add_ctl(ctl_work->dsp, ctl_work->ctl);
	kfree(ctl_work);
}

static void wm_adsp_free_ctl_blk(struct wm_coeff_ctl *ctl)
{
	kfree(ctl->cache);
	kfree(ctl->name);
	kfree(ctl->subname);
	kfree(ctl);
}

/*
 * Firmware name for control naming: prefer the DT-provided enum text
 * (e.g. "protection"/"calibration" from wm_adsp_of_parse_firmware,
 * whose index is what dsp->fw holds on this platform) and fall back
 * to the static wm_adsp_fw_text[] table.  Using the static table
 * unconditionally named DT-loaded controls e.g. "MBC/VSS" for
 * protection firmware, which broke both wm_adsp_ctl_fixup_base()
 * (pointer comparison against fw_enum.texts) and any HAL looking
 * for "SPKn DSP1X protection cd <ctl>".
 */
static const char *wm_adsp_get_fw_name(struct wm_adsp *dsp)
{
	if (dsp->fw_enum.texts && dsp->fw >= 0 &&
	    dsp->fw < dsp->fw_enum.items)
		return dsp->fw_enum.texts[dsp->fw];
	if (dsp->fw >= 0 && dsp->fw < WM_ADSP_NUM_FW)
		return wm_adsp_fw_text[dsp->fw];
	return "Unknown";
}

static int wm_adsp_create_control(struct wm_adsp *dsp,
				  const struct wm_adsp_alg_region *alg_region,
				  unsigned int offset, unsigned int len,
				  const char *subname, unsigned int subname_len,
				  unsigned int flags, unsigned int type)
{
	struct wm_coeff_ctl *ctl;
	struct wmfw_ctl_work *ctl_work;
	char name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	const char *region_name;
	int ret;

	region_name = wm_adsp_mem_region_name(alg_region->type);
	if (!region_name) {
		adsp_err(dsp, "Unknown region type: %d\n", alg_region->type);
		return -EINVAL;
	}

	switch (dsp->fw_ver) {
	case 0:
	case 1:
		snprintf(name, SNDRV_CTL_ELEM_ID_NAME_MAXLEN, "DSP%d %s %x",
			 dsp->num, region_name, alg_region->alg);
		break;
	default:
		ret = snprintf(name, SNDRV_CTL_ELEM_ID_NAME_MAXLEN,
			       "DSP%d%c %.12s %x", dsp->num, *region_name,
			       wm_adsp_get_fw_name(dsp), alg_region->alg);
		break;
	}
	/* Truncate the subname from the start if it is too long */
	if (subname) {
		int avail = SNDRV_CTL_ELEM_ID_NAME_MAXLEN - ret - 2;
		int skip = 0;

		if (dsp->component->name_prefix)
			avail -= strlen(dsp->component->name_prefix) + 1;

		/* Truncate the subname from the start if it is too long */
		if (subname_len > avail)
			skip = subname_len - avail;

		snprintf(name + ret, SNDRV_CTL_ELEM_ID_NAME_MAXLEN - ret,
			 " %.*s", subname_len - skip, subname + skip);
	}

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (!strcmp(ctl->name, name)) {
			if (!ctl->enabled)
				ctl->enabled = 1;
			return 0;
		}
	}

	ctl = kzalloc(sizeof(*ctl), GFP_KERNEL);
	if (!ctl)
		return -ENOMEM;
	ctl->fw_name = wm_adsp_get_fw_name(dsp);
	ctl->alg_region = *alg_region;
	ctl->name = kmemdup(name, strlen(name) + 1, GFP_KERNEL);
	if (!ctl->name) {
		ret = -ENOMEM;
		goto err_ctl;
	}
	ctl->subname_len = subname_len;
	//Fix potential NULL pointer dereferencing for subname.
	if (subname)
		ctl->subname =
			kmemdup(subname, strlen(subname) + 1, GFP_KERNEL);
	else
		ctl->subname = NULL;
	if (!ctl->subname) {
		ret = -ENOMEM;
		goto err_ctl;
	}
	ctl->enabled = 1;
	ctl->set = 0;
	ctl->ops.xget = wm_coeff_get;
	ctl->ops.xput = wm_coeff_put;
	ctl->dsp = dsp;

	ctl->flags = flags;
	ctl->type = type;
	ctl->offset = offset;
	ctl->len = len;
	ctl->cache = kzalloc(ctl->len, GFP_KERNEL);
	if (!ctl->cache) {
		ret = -ENOMEM;
		goto err_ctl_name;
	}

	list_add(&ctl->list, &dsp->ctl_list);

	if (flags & WMFW_CTL_FLAG_SYS)
		return 0;

	ctl_work = kzalloc(sizeof(*ctl_work), GFP_KERNEL);
	if (!ctl_work) {
		ret = -ENOMEM;
		goto err_ctl_cache;
	}

	ctl_work->dsp = dsp;
	ctl_work->ctl = ctl;
	INIT_WORK(&ctl_work->work, wm_adsp_ctl_work);
	schedule_work(&ctl_work->work);

	return 0;

err_ctl_cache:
	kfree(ctl->cache);
err_ctl_name:
	kfree(ctl->name);
err_ctl:
	kfree(ctl->subname);
	kfree(ctl);

	return ret;
}

struct wm_coeff_parsed_alg {
	int id;
	const u8 *name;
	int name_len;
	int ncoeff;
};

struct wm_coeff_parsed_coeff {
	int offset;
	int mem_type;
	const u8 *name;
	int name_len;
	int ctl_type;
	int flags;
	int len;
};

static int wm_coeff_parse_string(int bytes, const u8 **pos, const u8 **str)
{
	int length;

	switch (bytes) {
	case 1:
		length = **pos;
		break;
	case 2:
		length = le16_to_cpu(*((__le16 *)*pos));
		break;
	default:
		return 0;
	}

	if (str)
		*str = *pos + bytes;

	*pos += ((length + bytes) + 3) & ~0x03;

	return length;
}

static int wm_coeff_parse_int(int bytes, const u8 **pos)
{
	int val = 0;

	switch (bytes) {
	case 2:
		val = le16_to_cpu(*((__le16 *)*pos));
		break;
	case 4:
		val = le32_to_cpu(*((__le32 *)*pos));
		break;
	default:
		break;
	}

	*pos += bytes;

	return val;
}

static inline void wm_coeff_parse_alg(struct wm_adsp *dsp, const u8 **data,
				      struct wm_coeff_parsed_alg *blk)
{
	const struct wmfw_adsp_alg_data *raw;

	switch (dsp->fw_ver) {
	case 0:
	case 1:
		raw = (const struct wmfw_adsp_alg_data *)*data;
		*data = raw->data;

		blk->id = le32_to_cpu(raw->id);
		blk->name = raw->name;
		blk->name_len = strlen(raw->name);
		blk->ncoeff = le32_to_cpu(raw->ncoeff);
		break;
	default:
		blk->id = wm_coeff_parse_int(sizeof(raw->id), data);
		blk->name_len =
			wm_coeff_parse_string(sizeof(u8), data, &blk->name);
		wm_coeff_parse_string(sizeof(u16), data, NULL);
		blk->ncoeff = wm_coeff_parse_int(sizeof(raw->ncoeff), data);
		break;
	}

	adsp_dbg(dsp, "Algorithm ID: %#x\n", blk->id);
	adsp_dbg(dsp, "Algorithm name: %.*s\n", blk->name_len, blk->name);
	adsp_dbg(dsp, "# of coefficient descriptors: %#x\n", blk->ncoeff);
}

static inline void wm_coeff_parse_coeff(struct wm_adsp *dsp, const u8 **data,
					struct wm_coeff_parsed_coeff *blk)
{
	const struct wmfw_adsp_coeff_data *raw;
	const u8 *tmp;
	int length;

	switch (dsp->fw_ver) {
	case 0:
	case 1:
		raw = (const struct wmfw_adsp_coeff_data *)*data;
		*data = *data + sizeof(raw->hdr) + le32_to_cpu(raw->hdr.size);

		blk->offset = le16_to_cpu(raw->hdr.offset);
		blk->mem_type = le16_to_cpu(raw->hdr.type);
		blk->name = raw->name;
		blk->name_len = strlen(raw->name);
		blk->ctl_type = le16_to_cpu(raw->ctl_type);
		blk->flags = le16_to_cpu(raw->flags);
		blk->len = le32_to_cpu(raw->len);
		break;
	default:
		tmp = *data;
		blk->offset = wm_coeff_parse_int(sizeof(raw->hdr.offset), &tmp);
		blk->mem_type = wm_coeff_parse_int(sizeof(raw->hdr.type), &tmp);
		length = wm_coeff_parse_int(sizeof(raw->hdr.size), &tmp);
		blk->name_len =
			wm_coeff_parse_string(sizeof(u8), &tmp, &blk->name);
		wm_coeff_parse_string(sizeof(u8), &tmp, NULL);
		wm_coeff_parse_string(sizeof(u16), &tmp, NULL);
		blk->ctl_type = wm_coeff_parse_int(sizeof(raw->ctl_type), &tmp);
		blk->flags = wm_coeff_parse_int(sizeof(raw->flags), &tmp);
		blk->len = wm_coeff_parse_int(sizeof(raw->len), &tmp);

		*data = *data + sizeof(raw->hdr) + length;
		break;
	}

	adsp_dbg(dsp, "\tCoefficient type: %#x\n", blk->mem_type);
	adsp_dbg(dsp, "\tCoefficient offset: %#x\n", blk->offset);
	adsp_dbg(dsp, "\tCoefficient name: %.*s\n", blk->name_len, blk->name);
	adsp_dbg(dsp, "\tCoefficient flags: %#x\n", blk->flags);
	adsp_dbg(dsp, "\tALSA control type: %#x\n", blk->ctl_type);
	adsp_dbg(dsp, "\tALSA control len: %#x\n", blk->len);
}

static int
wm_adsp_check_coeff_flags(struct wm_adsp *dsp,
			  const struct wm_coeff_parsed_coeff *coeff_blk,
			  unsigned int f_required, unsigned int f_illegal)
{
	if ((coeff_blk->flags & f_illegal) ||
	    ((coeff_blk->flags & f_required) != f_required)) {
		adsp_err(dsp, "Illegal flags 0x%x for control type 0x%x\n",
			 coeff_blk->flags, coeff_blk->ctl_type);
		return -EINVAL;
	}

	return 0;
}

static int wm_adsp_parse_coeff(struct wm_adsp *dsp,
			       const struct wmfw_region *region)
{
	struct wm_adsp_alg_region alg_region = {};
	struct wm_coeff_parsed_alg alg_blk;
	struct wm_coeff_parsed_coeff coeff_blk;
	const u8 *data = region->data;
	int i, ret;

	wm_coeff_parse_alg(dsp, &data, &alg_blk);
	for (i = 0; i < alg_blk.ncoeff; i++) {
		wm_coeff_parse_coeff(dsp, &data, &coeff_blk);

		switch (coeff_blk.ctl_type) {
		case SNDRV_CTL_ELEM_TYPE_BYTES:
			break;
		case WMFW_CTL_TYPE_ACKED:
			if (coeff_blk.flags & WMFW_CTL_FLAG_SYS)
				continue; /* ignore */

			ret = wm_adsp_check_coeff_flags(
				dsp, &coeff_blk,
				WMFW_CTL_FLAG_VOLATILE |
					WMFW_CTL_FLAG_WRITEABLE |
					WMFW_CTL_FLAG_READABLE,
				0);
			if (ret)
				return -EINVAL;
			break;
		case WMFW_CTL_TYPE_HOSTEVENT:
			ret = wm_adsp_check_coeff_flags(
				dsp, &coeff_blk,
				WMFW_CTL_FLAG_SYS | WMFW_CTL_FLAG_VOLATILE |
					WMFW_CTL_FLAG_WRITEABLE |
					WMFW_CTL_FLAG_READABLE,
				0);
			if (ret)
				return -EINVAL;
			break;
		case WMFW_CTL_TYPE_HOST_BUFFER:
			ret = wm_adsp_check_coeff_flags(
				dsp, &coeff_blk,
				WMFW_CTL_FLAG_SYS | WMFW_CTL_FLAG_VOLATILE |
					WMFW_CTL_FLAG_READABLE,
				0);
			if (ret)
				return -EINVAL;
			break;
		default:
			adsp_err(dsp, "Unknown control type: %d\n",
				 coeff_blk.ctl_type);
			return -EINVAL;
		}

		alg_region.type = coeff_blk.mem_type;
		alg_region.alg = alg_blk.id;

		ret = wm_adsp_create_control(dsp, &alg_region, coeff_blk.offset,
					     coeff_blk.len, coeff_blk.name,
					     coeff_blk.name_len,
					     coeff_blk.flags,
					     coeff_blk.ctl_type);
		if (ret < 0)
			adsp_err(dsp, "Failed to create control: %.*s, %d\n",
				 coeff_blk.name_len, coeff_blk.name, ret);
	}

	return 0;
}

static int wm_adsp_write_blocks(struct wm_adsp *dsp, const u8 *data, size_t len,
				unsigned int reg, struct list_head *list,
				size_t burst_multiple)

{
	size_t to_write = PAGE_SIZE - (PAGE_SIZE % burst_multiple);
	size_t remain = len;
	struct wm_adsp_buf *buf;
	unsigned int addr_div;
	int ret;

	switch (dsp->type) {
	case WMFW_ADSP1:
	case WMFW_ADSP2:
		addr_div = 2;
		break;
	default:
		addr_div = 1;
		break;
	}

	while (remain > 0) {
		if (remain < to_write)
			to_write = remain;

		buf = wm_adsp_buf_alloc(data, to_write, list);
		if (!buf) {
			adsp_err(dsp, "Out of memory\n");
			return -ENOMEM;
		}

		ret = regmap_raw_write_async(dsp->regmap, reg, buf->buf,
					     to_write);
		if (ret != 0) {
			adsp_err(dsp, "Failed to write %zd bytes at %d\n",
				 to_write, reg);

			return ret;
		}

		data += to_write;
		reg += to_write / addr_div;
		remain -= to_write;
	}

	return 0;
}

static int wm_adsp_load(struct wm_adsp *dsp)
{
	LIST_HEAD(buf_list);
	const struct firmware *firmware;
	struct regmap *regmap = dsp->regmap;
	unsigned int pos = 0;
	const struct wmfw_header *header;
	const struct wmfw_adsp1_sizes *adsp1_sizes;
	const struct wmfw_adsp2_sizes *adsp2_sizes;
	const struct wmfw_vpu_sizes *vpu_sizes;
	const struct wmfw_footer *footer;
	const struct wmfw_region *region;
	const struct wm_adsp_region *mem;
	const char *region_name;
	char *file, *text = NULL;
	unsigned int reg;
	int regions = 0;
	int ret, offset, type, sizes;
	unsigned int burst_multiple;

	file = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (file == NULL)
		return -ENOMEM;

	switch (dsp->type) {
	case WMFW_VPU:
		snprintf(file, PAGE_SIZE, "%s-%s%d-%s.wmfw", dsp->part,
			 wm_adsp_arch_text_lower(dsp->type), dsp->num,
			 wm_vpu_fw[dsp->fw].file);
		break;
	case WMFW_ADSP1:
	case WMFW_ADSP2:
	case WMFW_HALO:
		if (dsp->firmwares[dsp->fw].fullname)
			snprintf(file, PAGE_SIZE, "%s",
				 dsp->firmwares[dsp->fw].file);
		else {
#ifdef CONFIG_AUDIO_SMARTPA_STEREO
			if (dsp->chip_revid == 0xB2) {
				snprintf(file, PAGE_SIZE,
					 "%s-%s%d-%s-revb2.wmfw", dsp->part,
					 wm_adsp_arch_text_lower(dsp->type),
					 dsp->num,
					 dsp->firmwares[dsp->fw].file);
			} else {
				snprintf(file, PAGE_SIZE, "%s-%s%d-%s.wmfw",
					 dsp->part,
					 wm_adsp_arch_text_lower(dsp->type),
					 dsp->num,
					 dsp->firmwares[dsp->fw].file);
			}
#else
			snprintf(file, PAGE_SIZE, "%s-%s%d-%s.wmfw", dsp->part,
				 wm_adsp_arch_text_lower(dsp->type), dsp->num,
				 dsp->firmwares[dsp->fw].file);
#endif
		}
		break;
	default:
		adsp_err(dsp, "Unknown Architecture type: %d\n", dsp->type);
		return -EINVAL;
	}

	file[PAGE_SIZE - 1] = '\0';

	ret = request_firmware(&firmware, file, dsp->dev);
	if (ret != 0) {
		adsp_err(dsp, "Failed to request '%s'\n", file);
		goto out;
	}
	ret = -EINVAL;

	pos = sizeof(*header) + sizeof(*adsp1_sizes) + sizeof(*footer);
	if (pos >= firmware->size) {
		adsp_err(dsp, "%s: file too short, %zu bytes\n", file,
			 firmware->size);
		goto out_fw;
	}

	header = (void *)&firmware->data[0];

	if (memcmp(&header->magic[0], "WMFW", 4) != 0) {
		adsp_err(dsp, "%s: invalid magic\n", file);
		goto out_fw;
	}

	switch (dsp->type) {
	case WMFW_ADSP1:
	case WMFW_ADSP2:
		switch (header->ver) {
		case 0:
			adsp_warn(dsp, "%s: Deprecated file format %d\n", file,
				  header->ver);
			break;
		case 1:
		case 2:
			break;
		default:
			adsp_err(dsp, "%s: unknown file format %d\n", file,
				 header->ver);
			goto out_fw;
		}
		break;
	case WMFW_HALO:
		switch (header->ver) {
		case 1:
		case 2:
			/*
			 * we are required to load these for testing purposes
			 * but this format is not allowed for production fw
			 */
			adsp_warn(
				dsp,
				"%s: Not a production firmware (deprecated file format %d)\n",
				file, header->ver);
			break;
		case 3:
			break;
		default:
			adsp_err(dsp, "%s: unknown file format %d\n", file,
				 header->ver);
			goto out_fw;
		}
		break;
	case WMFW_VPU:
		switch (header->ver) {
		case 3:
			break;
		default:
			adsp_err(dsp, "%s: unknown file format %d\n", file,
				 header->ver);
			goto out_fw;
		}
		break;
	default:
		WARN(1, "Unknown DSP type");
		goto out_fw;
	}

	adsp_info(dsp, "Firmware version: %d\n", header->ver);
	dsp->fw_ver = header->ver;

	if (header->core != dsp->type) {
		adsp_err(dsp, "%s: invalid core %d != %d\n", file, header->core,
			 dsp->type);
		goto out_fw;
	}

	switch (dsp->type) {
	case WMFW_ADSP1:
		pos = sizeof(*header) + sizeof(*adsp1_sizes) + sizeof(*footer);
		adsp1_sizes = (void *)&(header[1]);
		footer = (void *)&(adsp1_sizes[1]);
		sizes = sizeof(*adsp1_sizes);

		adsp_dbg(dsp, "%s: %d DM, %d PM, %d ZM\n", file,
			 le32_to_cpu(adsp1_sizes->dm),
			 le32_to_cpu(adsp1_sizes->pm),
			 le32_to_cpu(adsp1_sizes->zm));
		break;

	case WMFW_HALO:
	case WMFW_ADSP2:
		pos = sizeof(*header) + sizeof(*adsp2_sizes) + sizeof(*footer);
		adsp2_sizes = (void *)&(header[1]);
		footer = (void *)&(adsp2_sizes[1]);
		sizes = sizeof(*adsp2_sizes);

		adsp_dbg(dsp, "%s: %d XM, %d YM %d PM, %d ZM\n", file,
			 le32_to_cpu(adsp2_sizes->xm),
			 le32_to_cpu(adsp2_sizes->ym),
			 le32_to_cpu(adsp2_sizes->pm),
			 le32_to_cpu(adsp2_sizes->zm));
		break;
	case WMFW_VPU:
		pos = sizeof(*header) + sizeof(*vpu_sizes) + sizeof(*footer);
		vpu_sizes = (void *)&(header[1]);
		footer = (void *)&(vpu_sizes[1]);
		sizes = sizeof(*vpu_sizes);
		break;
	default:
		WARN(1, "Unknown DSP type");
		goto out_fw;
	}

	if (le32_to_cpu(header->len) !=
	    sizeof(*header) + sizes + sizeof(*footer)) {
		adsp_err(dsp, "%s: unexpected header length %d\n", file,
			 le32_to_cpu(header->len));
		goto out_fw;
	}

	adsp_dbg(dsp, "%s: timestamp %llu\n", file,
		 le64_to_cpu(footer->timestamp));

	while (pos < firmware->size && sizeof(*region) < firmware->size - pos) {
		region = (void *)&(firmware->data[pos]);
		region_name = "Unknown";
		reg = 0;
		burst_multiple = 4;
		text = NULL;
		offset = le32_to_cpu(region->offset) & 0xffffff;
		type = be32_to_cpu(region->type) & 0xff;
		mem = wm_adsp_find_region(dsp, type);

		switch (type) {
		case WMFW_NAME_TEXT:
			region_name = "Firmware name";
			text = kzalloc(le32_to_cpu(region->len) + 1,
				       GFP_KERNEL);
			break;
		case WMFW_ALGORITHM_DATA:
			region_name = "Algorithm";
			ret = wm_adsp_parse_coeff(dsp, region);
			if (ret != 0)
				goto out_fw;
			break;
		case WMFW_INFO_TEXT:
			region_name = "Information";
			text = kzalloc(le32_to_cpu(region->len) + 1,
				       GFP_KERNEL);
			break;
		case WMFW_ABSOLUTE:
			region_name = "Absolute";
			reg = offset;
			break;
		case WMFW_ADSP1_PM:
		case WMFW_ADSP1_DM:
		case WMFW_ADSP2_XM:
		case WMFW_ADSP2_YM:
		case WMFW_ADSP1_ZM:
			region_name = wm_adsp_mem_region_name(type);
			reg = wm_adsp_region_to_reg(dsp, mem, offset);
			break;
		case WMFW_HALO_PM_PACKED:
			region_name = wm_adsp_mem_region_name(type);
			reg = wm_adsp_region_to_reg(dsp, mem, offset);
			burst_multiple = 20;
			break;
		case WMFW_HALO_XM_PACKED:
		case WMFW_HALO_YM_PACKED:
			region_name = wm_adsp_mem_region_name(type);
			reg = wm_adsp_region_to_reg(dsp, mem, offset);
			burst_multiple = 12;
			break;
		default:
			adsp_warn(dsp,
				  "%s.%d: Unknown region type %x at %d(%x)\n",
				  file, regions, type, pos, pos);
			break;
		}

		adsp_dbg(dsp, "%s.%d: %d bytes at %d in %s\n", file, regions,
			 le32_to_cpu(region->len), offset, region_name);

		if (le32_to_cpu(region->len) >
		    firmware->size - pos - sizeof(*region)) {
			adsp_err(
				dsp,
				"%s.%d: %s region len %d bytes exceeds file length %zu\n",
				file, regions, region_name,
				le32_to_cpu(region->len), firmware->size);
			ret = -EINVAL;
			goto out_fw;
		}

		if (text) {
			memcpy(text, region->data, le32_to_cpu(region->len));
			adsp_info(dsp, "%s: %s\n", file, text);
			kfree(text);
			text = NULL;
		}

		if (reg) {
			ret = wm_adsp_write_blocks(dsp, region->data,
						   le32_to_cpu(region->len),
						   reg, &buf_list,
						   burst_multiple);
			if (ret != 0) {
				adsp_err(
					dsp,
					"%s.%d: Failed writing data at %d in %s: %d\n",
					file, regions, offset, region_name,
					ret);
				goto out_fw;
			}
		}

		pos += le32_to_cpu(region->len) + sizeof(*region);
		regions++;
	}

	ret = regmap_async_complete(regmap);
	if (ret != 0) {
		adsp_err(dsp, "Failed to complete async write: %d\n", ret);
		goto out_fw;
	}

	if (pos > firmware->size)
		adsp_warn(dsp, "%s.%d: %zu bytes at end of file\n", file,
			  regions, pos - firmware->size);

	wm_adsp_debugfs_save_wmfwname(dsp, file);

out_fw:
	regmap_async_complete(regmap);
	wm_adsp_buf_free(&buf_list);
	release_firmware(firmware);
	kfree(text);
out:
	kfree(file);

	return ret;
}

/*
 * Find wm_coeff_ctl with input name as its subname
 * If not found, return NULL
 */
static struct wm_coeff_ctl *wm_adsp_get_ctl(struct wm_adsp *dsp,
					    const char *name)
{
	struct wm_coeff_ctl *pos, *rslt = NULL;

	list_for_each_entry (pos, &dsp->ctl_list, list) {
		if (strncmp(pos->subname, name, pos->subname_len) == 0) {
			rslt = pos;
			break;
		}
	}

	return rslt;
}

int wm_adsp_write_ctl(struct wm_adsp *dsp, const char *name, const void *buf,
		      size_t len)
{
	struct wm_coeff_ctl *ctl;

	ctl = wm_adsp_get_ctl(dsp, name);
	if (!ctl)
		return -EINVAL;

	if (len > ctl->len)
		return -EINVAL;

	return wm_coeff_write_control(ctl, buf, len);
}
EXPORT_SYMBOL_GPL(wm_adsp_write_ctl);

int wm_adsp_read_ctl(struct wm_adsp *dsp, const char *name, void *buf,
		     size_t len)
{
	struct wm_coeff_ctl *ctl;

	ctl = wm_adsp_get_ctl(dsp, name);
	if (!ctl)
		return -EINVAL;

	if (len > ctl->len)
		return -EINVAL;

	return wm_coeff_read_control(ctl, buf, len);
}
/* R4.5 P4 diagnostic: direct DSP RAM readback of CSPL_STATE /
 * CSPL_ERRORNO.  wm_adsp_read_ctl bypasses the coeff cache
 * (both controls are VOLATILE, so this is a bus read of the
 * firmware RAM image); values are valid only when the
 * printed ret is 0.  Sleepable contexts only (DAPM/work). */
static void wm_adsp_diag_cspl(struct wm_adsp *dsp, const char *node)
{
	s32 state = 0, errorno = 0;
	int state_ret, errorno_ret;

	state_ret = wm_adsp_read_ctl(dsp, "CSPL_STATE", &state,
			sizeof(s32));
	errorno_ret = wm_adsp_read_ctl(dsp, "CSPL_ERRORNO",
			&errorno, sizeof(s32));
	adsp_info(dsp,
		"CSPLDIAG node=%s cycle=%u state=0x%x(%d) errorno=0x%x(%d) "
		"running=%d booted=%d fw=%d\n",
		node, 0, be32_to_cpu(state), state_ret,
		be32_to_cpu(errorno), errorno_ret,
		dsp->running, dsp->booted, dsp->fw);
}

EXPORT_SYMBOL_GPL(wm_adsp_read_ctl);

/*
 * R4.6 state_poll diagnostics, R4.10-P1 early anchoring.  When
 * dsp->state_poll is set, cs35l41_dsp_load_ev begins a cycle at
 * POST_PMU entry: wm_halo_event() captures pre/post CORE_EN
 * samples synchronously (pwr_lock held, as the existing N5/N6
 * diag reads), dsp_load_ev captures pre-RESUME and
 * post-RESUME-return samples, and only then is the delayed
 * worker scheduled for RESUME-relative offsets (+5..+150ms,
 * anchored to the actual RESUME command timestamp recorded by
 * the mailbox helper, so a HALO ready-wait inserted between
 * CORE_EN and RESUME shifts the offsets with the RESUME).
 * This fixes the R4.9 artefact where the worker was started
 * only after cs35l41_set_csplmboxcmd() returned -- i.e. after
 * its synchronous ~100-poll late-ACK wait had already consumed
 * ~95ms, putting the first CSPLPOLL sample at +101ms.
 * Each sample reads CSPL_STATE, CSPL_ERRORNO, CSPL_MBOX_STS
 * (DSP_MBOX_2, 0x13004), IRQ1_STATUS2 (ACK sticky bit21,
 * read-only -- never cleared here), PWR_CTRL1 GLOBAL_EN,
 * PLL_CLK_CTRL and CLOCK_DETECT_1 into a fixed cache; R4.7
 * virt2_read adds HALO_HEARTBEAT/HALO_STATE per sample and, on
 * the first bit21 sample of a cycle, DSP_VIRT2_MBOX_1 (0x13040)
 * + DSP_MBOX_1 (0x13000) reads (the async late-ACK observation
 * replacing the removed synchronous wait).  That is 9 bus reads
 * per sample (7 + 2 one-off) x ~15 samples and nothing when the
 * switch is off.  The summary is printed once at window end
 * (or on cancel), including one CSPLPOLL sample line per
 * cached sample with scheduled-vs-actual times and per-read
 * return codes.  CORE_EN / RESUME cmd / ACK poll timestamps are
 * recorded by wm_halo_event() and the mailbox helper.
 *
 * R4.11-P4 runtime extension (additive only): after the
 * unchanged early window prints its summary at the last early
 * offset, the same worker continues into a per-amp runtime ring
 * (300ms..3s at 50ms cadence, 3s..30s at 500ms cadence, per-amp
 * staggered, missed samples skipped after long stalls) while
 * the DSP is active, stopping at the existing cancel/remove
 * lifecycle.  Runtime samples add CAL_SET_STATUS /
 * CSPL_TEMPERATURE / BDLOG_VMON_LOW_FLAG coeff reads and
 * VPBR_STATUS / IRQ1_STATUS1 / DSP1_WDT_STATUS regmap reads
 * (all read-only, per-read rets recorded; see wm_adsp.h).
 * The first sampled CSPL_STATE 0->1 transition in the runtime
 * phase emits one CSPLSNAP block (last 12 ring entries + error
 * sample + up to 5 post-error samples) and stops sampling for
 * the cycle.  Early samples never perform the new reads, so
 * the 0..300ms window is unchanged.
 *
 * R4.12-P5 gap fix: the 250ms early safety bound used to print
 * the summary and stop, so amps whose sampling slipped past
 * 250ms never entered the runtime phase and flips in/near that
 * window got neither a snapshot nor a runtime record (R4.11
 * A-boot1: flipped SPK2/SPK3 had zero CSPLRT lines).  The
 * safety-bound exit (and the other early exits) now transition
 * into the runtime phase -- seeding prev_state from the last
 * valid early sample -- whenever the runtime poll is on; a
 * 0->1 flip already present in the early samples (including
 * one first seen by the last early sample) arms the same
 * snapshot path with the early samples as pre/error entries.
 * Hard stops remain only for an invalid anchor and cancel.
 * Runtime active iff state_poll && state_poll_runtime_poll;
 * with the latter off the early window stops exactly as
 * pre-R4.11.  CSPLRT/CSPLSNAP headers additionally carry
 * boot_id / dev_name / i2c_addr / spk / core_en_seq order-diag
 * fields (all local state, no new bus reads).
 */
static bool wm_adsp_state_poll_ts_unset(ktime_t ts)
{
	return ktime_compare(ts, ktime_set(0, 0)) == 0;
}

static long long wm_adsp_state_poll_rel_ms(ktime_t ts, ktime_t base)
{
	if (wm_adsp_state_poll_ts_unset(ts) ||
	    wm_adsp_state_poll_ts_unset(base))
		return -1;
	return (long long)ktime_to_ms(ktime_sub(ts, base));
}

/* R4.12-P5 order-diag enrichment for CSPLRT/CSPLSNAP headers.
 * boot_id: read once per boot from
 * /proc/sys/kernel/random/boot_id and cached; sleepable
 * contexts only (wm_halo_init probe, state_poll_begin, worker
 * and cancel print paths).  A failed read (e.g. procfs not yet
 * mounted at probe time) leaves "unknown" and is retried at
 * the next first use; it never fails the caller.
 * CORE_EN rank: module-static counter incremented at the
 * HALO_CORE_EN write in wm_halo_event() (the counter must live
 * in this file, which owns that write and is a separate module
 * from cs35l41.c; the rank reaches the sample printers via
 * dsp->state_poll_core_en_seq). */
static char wm_adsp_state_poll_boot_id_str[40] = "unknown";
static bool wm_adsp_state_poll_boot_id_cached;
static DEFINE_MUTEX(wm_adsp_state_poll_boot_id_lock);
static atomic_t wm_adsp_state_poll_core_en_counter = ATOMIC_INIT(0);

static const char *wm_adsp_state_poll_get_boot_id(void)
{
	struct file *f;
	char buf[40];
	loff_t pos = 0;
	ssize_t n;
	unsigned int i;

	mutex_lock(&wm_adsp_state_poll_boot_id_lock);
	if (!wm_adsp_state_poll_boot_id_cached) {
		f = filp_open("/proc/sys/kernel/random/boot_id",
			      O_RDONLY, 0);
		if (!IS_ERR(f)) {
			memset(buf, 0, sizeof(buf));
			n = kernel_read(f, buf, sizeof(buf) - 1, &pos);
			filp_close(f, NULL);
			if (n > 0) {
				for (i = 0; i < sizeof(buf) && buf[i]; i++) {
					if (buf[i] == '\n' || buf[i] == '\r') {
						buf[i] = '\0';
						break;
					}
				}
				if (buf[0]) {
					strscpy(wm_adsp_state_poll_boot_id_str,
						buf,
						sizeof(wm_adsp_state_poll_boot_id_str));
					wm_adsp_state_poll_boot_id_cached = true;
				}
			}
		}
	}
	mutex_unlock(&wm_adsp_state_poll_boot_id_lock);
	return wm_adsp_state_poll_boot_id_str;
}

/* R4.12-P5: I2C address / SPK number from the device name
 * (I2C children are 2-0040..2-0043).  DT mapping source:
 * kona_lenovo_p11_pro_plus.dts cs35l41@40..43 with irq names
 * cs35l41_1..4_irq and labels cs35l41_1..4, i.e.
 * 0x40->SPK1, 0x41->SPK2, 0x42->SPK3, 0x43->SPK4. */
static unsigned int wm_adsp_state_poll_i2c_addr(struct wm_adsp *dsp)
{
	const char *name = dsp->dev ? dev_name(dsp->dev) : NULL;
	const char *dash;
	unsigned int addr = 0;

	if (!name)
		return 0;
	dash = strrchr(name, '-');
	if (dash && !kstrtouint(dash + 1, 16, &addr))
		return addr;
	return 0;
}

static int wm_adsp_state_poll_spk_number(struct wm_adsp *dsp)
{
	unsigned int addr = wm_adsp_state_poll_i2c_addr(dsp);
	const char *name = dsp->dev ? dev_name(dsp->dev) : NULL;
	size_t len;
	char tail;

	if (addr >= 0x40 && addr <= 0x43)
		return (int)(addr - 0x40 + 1);
	if (name) {
		len = strlen(name);
		if (len) {
			tail = name[len - 1];
			if (tail >= '0' && tail <= '3')
				return (int)(tail - '0') + 1;
		}
	}
	return 0;
}

static const char *wm_adsp_state_poll_dev_name(struct wm_adsp *dsp)
{
	return dsp->dev ? dev_name(dsp->dev) : "-";
}

/* R4.10-P1: RESUME-relative worker offsets (ms).  Count must
 * match WM_ADSP_STATE_POLL_NRESUME_OFFSETS. */
static const int wm_adsp_state_poll_resume_offsets_ms[
	WM_ADSP_STATE_POLL_NRESUME_OFFSETS] = {
	5, 10, 15, 20, 30, 50, 75, 90, 100, 120, 150,
};

static void wm_adsp_state_poll_print_summary(struct wm_adsp *dsp,
					     const char *reason)
{
	struct wm_adsp_state_poll_sample *first, *last, *s;
	ktime_t base = dsp->state_poll_core_en_ts;
	ktime_t change_base = dsp->state_poll_resume_cmd_ts;
	long long first_sts_ms = -1, first_state_ms = -1;
	long long first_errorno_ms = -1, first_ack_ms = -1;
	unsigned int i, err_samples = 0;
	unsigned int pwr = 0, pll = 0;
	int pwr_ret, pll_ret;
	/* R4.7 virt2_read window-end reads (only performed when
	 * virt2_read is on; the fields are still appended to the
	 * summary line below, flagged by virt2=0 when off). */
	unsigned int virt2_wdt_status = 0, virt2_timestamp = 0;
	unsigned int virt2_clock_detect1 = 0;
	int virt2_wdt_ret = 0, virt2_timestamp_ret = 0;
	int virt2_clock_detect1_ret = 0;

	if (!dsp->state_poll_nsamples || dsp->state_poll_summary_done)
		return;
	dsp->state_poll_summary_done = true;

	if (wm_adsp_state_poll_ts_unset(base))
		base = dsp->state_poll_resume_cmd_ts;
	if (wm_adsp_state_poll_ts_unset(base))
		base = dsp->state_poll_start_ts;
	if (wm_adsp_state_poll_ts_unset(change_base))
		change_base = base;

	first = &dsp->state_poll_samples[0];
	last = &dsp->state_poll_samples[dsp->state_poll_nsamples - 1];

	for (i = 0; i < dsp->state_poll_nsamples; i++) {
		s = &dsp->state_poll_samples[i];
		if (s->state_ret || s->errorno_ret || s->sts_ret ||
		    s->irq_ret || s->pwr_ret || s->pll_ret ||
		    s->clock_detect1_ret ||
		    (dsp->virt2_read &&
		     (s->halo_heartbeat_ret || s->halo_state_ret)))
			err_samples++;
		if (first_ack_ms < 0 && s->irq_ret == 0 &&
		    (s->irq1_status2 & (1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT)))
			first_ack_ms = wm_adsp_state_poll_rel_ms(s->ts,
								 change_base);
		if (i == 0)
			continue;
		if (first_sts_ms < 0 && s->sts_ret == 0 && first->sts_ret == 0 &&
		    s->sts != first->sts)
			first_sts_ms = wm_adsp_state_poll_rel_ms(s->ts,
								 change_base);
		if (first_state_ms < 0 && s->state_ret == 0 &&
		    first->state_ret == 0 && s->state != first->state)
			first_state_ms = wm_adsp_state_poll_rel_ms(s->ts,
								   change_base);
		if (first_errorno_ms < 0 && s->errorno_ret == 0 &&
		    first->errorno_ret == 0 && s->errorno != first->errorno)
			first_errorno_ms = wm_adsp_state_poll_rel_ms(s->ts,
								     change_base);
	}

	pwr_ret = regmap_read(dsp->regmap, CS35L41_PWR_CTRL1, &pwr);
	pll_ret = regmap_read(dsp->regmap, CS35L41_PLL_CLK_CTRL, &pll);

	/* R4.7 virt2_read: one-off window-end reads of the DSP
	 * watchdog status, timestamp counter and clock-detect
	 * register.  These are DSP core registers at absolute
	 * regmap addresses (readable+volatile in cs35l41-tables.c),
	 * so a single-word regmap_read is the correct API here --
	 * wm_adsp_read_data_word() maps XM/YM/PM coeff memory
	 * offsets and masks to 24 bits, which does not apply.
	 * PLL_CLK_CTRL above is the existing R4.6 summary read;
	 * its full value is appended below when virt2_read is on. */
	if (dsp->virt2_read) {
		virt2_wdt_ret = regmap_read(dsp->regmap,
					    CS35L41_DSP1_WDT_STATUS,
					    &virt2_wdt_status);
		virt2_timestamp_ret = regmap_read(dsp->regmap,
						  CS35L41_DSP1_TIMESTAMP_COUNT,
						  &virt2_timestamp);
		virt2_clock_detect1_ret = regmap_read(dsp->regmap,
						      CS35L41_CLOCK_DETECT_1,
						      &virt2_clock_detect1);
	}

	adsp_info(dsp,
		  "CSPLPOLL reason=%s cycle=%u fw=%d nsamples=%u err_samples=%u extclk_freq=%d running=%d booted=%d window_ms=%lld\n",
		  reason, dsp->state_poll_cycle, dsp->fw,
		  dsp->state_poll_nsamples, err_samples,
		  dsp->state_poll_extclk_freq, dsp->running, dsp->booted,
		  wm_adsp_state_poll_rel_ms(last->ts,
					    dsp->state_poll_start_ts));
	adsp_info(dsp,
		  "CSPLPOLL times_ms rel_base: core_en=%lld resume_cmd=%lld ack_start=%lld ack_end=%lld first_sample=%lld last_sample=%lld\n",
		  wm_adsp_state_poll_rel_ms(dsp->state_poll_core_en_ts, base),
		  wm_adsp_state_poll_rel_ms(dsp->state_poll_resume_cmd_ts, base),
		  wm_adsp_state_poll_rel_ms(dsp->state_poll_ack_start_ts, base),
		  wm_adsp_state_poll_rel_ms(dsp->state_poll_ack_end_ts, base),
		  wm_adsp_state_poll_rel_ms(first->ts, base),
		  wm_adsp_state_poll_rel_ms(last->ts, base));
	adsp_info(dsp,
		  "CSPLPOLL first_change_ms rel_resume_cmd: dsp_mbox_2_cspl_mbox_sts_0x13004=%lld state=%lld errorno=%lld ack_sticky=%lld final_dsp_mbox_2_cspl_mbox_sts_0x13004=0x%x final_state=0x%x final_errorno=0x%x final_irq1_status2=0x%x final_global_en=%u last_ret_state/errorno/dsp_mbox_2_sts/irq1_status2/pwr=%d/%d/%d/%d/%d global_en_read=%u(%d) pll_force=%u(%d) virt2=%d virt2_halo_hb_first=0x%x virt2_halo_hb_final=0x%x(%d) virt2_halo_state_final=0x%x(%d) virt2_wdt_status=0x%x(%d) virt2_timestamp_count=0x%x(%d) virt2_clock_detect1=0x%x(%d) virt2_pll_clk_ctrl=0x%x(%d)\n",
		  first_sts_ms, first_state_ms, first_errorno_ms, first_ack_ms,
		  last->sts, last->state, last->errorno, last->irq1_status2,
		  last->global_en, last->state_ret, last->errorno_ret,
		  last->sts_ret, last->irq_ret, last->pwr_ret,
		  (pwr & CS35L41_GLOBAL_EN_MASK) ? 1 : 0, pwr_ret,
		  (pll & CS35L41_PLL_FORCE_EN_MASK) ? 1 : 0, pll_ret,
		  dsp->virt2_read ? 1 : 0,
		  first->halo_heartbeat, last->halo_heartbeat,
		  last->halo_heartbeat_ret, last->halo_state,
		  last->halo_state_ret, virt2_wdt_status, virt2_wdt_ret,
		  virt2_timestamp, virt2_timestamp_ret,
		  virt2_clock_detect1, virt2_clock_detect1_ret,
		  pll, pll_ret);

	/* R4.10-P1: one line per cached sample, flushed only here
	 * (never printed per sample while capturing).  Every value
	 * carries its own read return code in parentheses; a failed
	 * read therefore shows a non-zero ret next to whatever
	 * stale/init value was in the field and must be read as
	 * failed, not as a hardware value.  dsp_virt2_mbox_1 /
	 * dsp_mbox_1 are -ENODATA on all but the first bit21
	 * sample of the cycle. */
	for (i = 0; i < dsp->state_poll_nsamples; i++) {
		s = &dsp->state_poll_samples[i];
		adsp_info(dsp,
		  "CSPLPOLL sample=%u anchor=%s sched_offset_ms=%d sched_rel_resume_ms=%lld actual_rel_core_en_ms=%lld actual_rel_resume_ms=%lld halo_state=0x%x(%d) halo_heartbeat=0x%x(%d) cspl_state=0x%x(%d) cspl_errorno=0x%x(%d) cspl_mbox_sts_dsp_mbox_2_0x13004=0x%x(%d) irq1_status2=0x%x(%d) pwr_ctrl1_global_en=%u(%d) pll_clk_ctrl=0x%x(%d) clock_detect_1=0x%x(%d) dsp_virt2_mbox_1_0x13040=0x%x(%d) dsp_mbox_1_0x13000=0x%x(%d)\n",
		  i, s->anchor[0] ? s->anchor : "?", s->sched_offset_ms,
		  wm_adsp_state_poll_rel_ms(s->sched_ts, change_base),
		  wm_adsp_state_poll_rel_ms(s->ts,
					    dsp->state_poll_core_en_ts),
		  wm_adsp_state_poll_rel_ms(s->ts, change_base),
		  s->halo_state, s->halo_state_ret,
		  s->halo_heartbeat, s->halo_heartbeat_ret,
		  s->state, s->state_ret,
		  s->errorno, s->errorno_ret,
		  s->sts, s->sts_ret,
		  s->irq1_status2, s->irq_ret,
		  s->global_en, s->pwr_ret,
		  s->pll_clk_ctrl, s->pll_ret,
		  s->clock_detect1, s->clock_detect1_ret,
		  s->virt2_mbox1, s->virt2_mbox1_ret,
		  s->dsp_mbox1, s->dsp_mbox1_ret);
	}
}

/* R4.11-P4: reset the runtime ring/state for a new cycle.  The
 * stagger slot comes from the trailing digit of the device name
 * (I2C children are 2-0040..2-0043, so the slot is the amp index
 * 0..3; dsp->num is 1 for every amp and cannot distinguish
 * them).  Falls back to slot 0 for any unexpected name. */
static void wm_adsp_state_poll_runtime_reset(struct wm_adsp *dsp)
{
	const char *name = dsp->dev ? dev_name(dsp->dev) : NULL;
	size_t len = name ? strlen(name) : 0;
	unsigned int addr = wm_adsp_state_poll_i2c_addr(dsp);
	unsigned int slot = 0;

	if (addr >= 0x40 && addr <= 0x43)
		slot = addr - 0x40;
	else if (len && name[len - 1] >= '0' && name[len - 1] <= '9')
		slot = (unsigned int)(name[len - 1] - '0') & 3;

	memset(dsp->state_poll_runtime, 0, sizeof(dsp->state_poll_runtime));
	dsp->state_poll_runtime_started = false;
	dsp->state_poll_runtime_done = false;
	dsp->state_poll_snapshot_done = false;
	dsp->state_poll_error_pending = false;
	dsp->state_poll_runtime_phase = 0;
	dsp->state_poll_runtime_next_ms = 0;
	dsp->state_poll_runtime_stagger_slot = slot;
	dsp->state_poll_runtime_total = 0;
	dsp->state_poll_runtime_skipped = 0;
	dsp->state_poll_error_seq = 0;
	dsp->state_poll_error_post_count = 0;
	dsp->state_poll_prev_state = 0;
	dsp->state_poll_prev_state_valid = false;
	/* R4.12-P5: fresh early-error arming; core_en_seq is
	 * deliberately not reset here (see wm_adsp.h). */
	dsp->state_poll_error_is_early = false;
	dsp->state_poll_error_early_idx = 0;
	strscpy(dsp->state_poll_early_exit, "none",
		sizeof(dsp->state_poll_early_exit));
}

static int wm_adsp_state_poll_runtime_step_ms(struct wm_adsp *dsp)
{
	if (dsp->state_poll_runtime_phase >= 2)
		return WM_ADSP_STATE_POLL_RUNTIME_PHASE2_STEP_MS;
	return WM_ADSP_STATE_POLL_RUNTIME_PHASE1_STEP_MS;
}

static int wm_adsp_state_poll_runtime_stagger_ms(struct wm_adsp *dsp)
{
	if (dsp->state_poll_runtime_phase >= 2)
		return (int)dsp->state_poll_runtime_stagger_slot *
			WM_ADSP_STATE_POLL_RUNTIME_PHASE2_STAGGER_MS;
	return (int)dsp->state_poll_runtime_stagger_slot *
		WM_ADSP_STATE_POLL_RUNTIME_PHASE1_STAGGER_MS;
}

/* Advance to the next nominal runtime offset; false when the
 * 30s runtime window is exhausted. */
static bool wm_adsp_state_poll_runtime_advance(struct wm_adsp *dsp)
{
	if (dsp->state_poll_runtime_phase == 1) {
		dsp->state_poll_runtime_next_ms +=
			WM_ADSP_STATE_POLL_RUNTIME_PHASE1_STEP_MS;
		if (dsp->state_poll_runtime_next_ms >=
		    WM_ADSP_STATE_POLL_RUNTIME_PHASE1_END_MS) {
			dsp->state_poll_runtime_phase = 2;
			dsp->state_poll_runtime_next_ms =
				WM_ADSP_STATE_POLL_RUNTIME_PHASE2_START_MS;
		}
		return true;
	}
	if (dsp->state_poll_runtime_phase == 2) {
		dsp->state_poll_runtime_next_ms +=
			WM_ADSP_STATE_POLL_RUNTIME_PHASE2_STEP_MS;
		return dsp->state_poll_runtime_next_ms <
			WM_ADSP_STATE_POLL_RUNTIME_PHASE2_END_MS;
	}
	return false;
}

static unsigned int wm_adsp_state_poll_runtime_valid(struct wm_adsp *dsp)
{
	if (dsp->state_poll_runtime_total >=
	    WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE)
		return WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE;
	return (unsigned int)dsp->state_poll_runtime_total;
}

/* Common sample reader.  runtime=false reproduces the exact
 * R4.10-P1 early read set/order; runtime=true additionally
 * reads HALO unconditionally (virt2_read gate is early-only)
 * plus the R4.11-P4 aux/high-priority fields, and skips the
 * one-off VIRT2/DSP mailbox capture (early-phase only). */
static void wm_adsp_state_poll_read_sample(struct wm_adsp *dsp,
					   struct wm_adsp_state_poll_sample *s,
					   const char *anchor,
					   ktime_t sched_ts,
					   int sched_offset_ms,
					   bool virt2_capture,
					   bool runtime)
{
	s32 state = 0, errorno = 0;
	s32 halo_heartbeat = 0, halo_state = 0;
	s32 cal_set_status = 0, cspl_temperature = 0, vmon_low = 0;
	unsigned int sts = 0xFFFFFFFF, irq = 0, pwr = 0;
	unsigned int pll = 0, clock_detect1 = 0;
	unsigned int vpbr_status = 0, irq1_status1 = 0, dsp_wdt = 0;
	unsigned int i;

	memset(s, 0, sizeof(*s));
	s->ts = ktime_get();
	s->sched_ts = sched_ts;
	s->sched_offset_ms = sched_offset_ms;
	strscpy(s->anchor, anchor, sizeof(s->anchor));
	s->virt2_mbox1_ret = -ENODATA;
	s->dsp_mbox1_ret = -ENODATA;
	s->cal_set_status_ret = -ENODATA;
	s->cspl_temperature_ret = -ENODATA;
	s->vmon_low_ret = -ENODATA;
	s->vpbr_status_ret = -ENODATA;
	s->irq1_status1_ret = -ENODATA;
	s->dsp_wdt_ret = -ENODATA;
	s->state_ret = wm_adsp_read_ctl(dsp, "CSPL_STATE", &state,
					sizeof(state));
	s->state = be32_to_cpu(state);
	s->errorno_ret = wm_adsp_read_ctl(dsp, "CSPL_ERRORNO", &errorno,
					  sizeof(errorno));
	s->errorno = be32_to_cpu(errorno);
	/* R4.7 virt2_read: two extra coeff reads per sample
	 * (HALO_HEARTBEAT / HALO_STATE, FIRMWARE_HALO_CSPL XM
	 * controls verified in the wmfw descriptors).  A frozen
	 * heartbeat across the window distinguishes a hung
	 * firmware from one that is alive but rejecting commands.
	 * Nothing is read when virt2_read is off; the fields then
	 * carry -ENODATA instead of a misleading zero.  Runtime
	 * samples read HALO unconditionally (firmware liveness is
	 * the point of the extension); the gate is early-only. */
	if (dsp->virt2_read || runtime) {
		s->halo_heartbeat_ret = wm_adsp_read_ctl(dsp,
			"HALO_HEARTBEAT", &halo_heartbeat,
			sizeof(halo_heartbeat));
		s->halo_heartbeat = be32_to_cpu(halo_heartbeat);
		s->halo_state_ret = wm_adsp_read_ctl(dsp, "HALO_STATE",
			&halo_state, sizeof(halo_state));
		s->halo_state = be32_to_cpu(halo_state);
	} else {
		s->halo_heartbeat_ret = -ENODATA;
		s->halo_state_ret = -ENODATA;
	}
	s->sts_ret = regmap_read(dsp->regmap, CS35L41_CSPL_MBOX_STS, &sts);
	s->sts = sts;
	s->irq_ret = regmap_read(dsp->regmap, CS35L41_IRQ1_STATUS2, &irq);
	s->irq1_status2 = irq;
	/* R4.10-P1 async late-ACK observation (replaces the removed
	 * synchronous late wait in cs35l41_set_csplmboxcmd): on the
	 * first post-RESUME sample that sees IRQ1_STATUS2 bit21,
	 * read the VIRT2 payload (DSP_VIRT2_MBOX_1, 0x13040) and
	 * DSP_MBOX_1 (0x13000) once.  Pure reads: no STATUS register
	 * is written or cleared, so the ACK sticky is not consumed
	 * here.  Event anchors before the RESUME command write do
	 * not capture (a stale bit21 from a previous cycle would
	 * otherwise suppress the real post-RESUME capture). */
	if (!runtime && virt2_capture && dsp->virt2_read &&
	    s->irq_ret == 0 &&
	    (s->irq1_status2 & (1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT))) {
		bool seen = false;

		for (i = 0; i < dsp->state_poll_nsamples; i++) {
			struct wm_adsp_state_poll_sample *p =
				&dsp->state_poll_samples[i];

			if (!p->irq_ret && (p->irq1_status2 &
				  (1 << CS35L41_CSPL_MBOX_CMD_FW_SHIFT))) {
				seen = true;
				break;
			}
		}
		if (!seen) {
			s->virt2_mbox1_ret = regmap_read(dsp->regmap,
				CS35L41_DSP_VIRT2_MBOX_1, &s->virt2_mbox1);
			s->dsp_mbox1_ret = regmap_read(dsp->regmap,
				CS35L41_DSP_MBOX_1, &s->dsp_mbox1);
		}
	}
	s->pwr_ret = regmap_read(dsp->regmap, CS35L41_PWR_CTRL1, &pwr);
	s->global_en = (pwr & CS35L41_GLOBAL_EN_MASK) ? 1 : 0;
	s->pll_ret = regmap_read(dsp->regmap, CS35L41_PLL_CLK_CTRL,
				 &pll);
	s->pll_clk_ctrl = pll;
	if (runtime) {
		/* CLOCK_DETECT_1 and VPBR_STATUS sit in the regmap
		 * default cache, so plain reads would return stale
		 * cache values; read them under a brief cache-bypass
		 * window (the cs35l41_diag_vpbr pattern).  No writes
		 * are issued inside the window.  PWR_CTRL1 /
		 * PLL_CLK_CTRL above keep the existing plain reads
		 * (every driver write updates their cache entries). */
		regcache_cache_bypass(dsp->regmap, true);
		s->clock_detect1_ret = regmap_read(dsp->regmap,
						   CS35L41_CLOCK_DETECT_1,
						   &clock_detect1);
		s->clock_detect1 = clock_detect1;
		s->vpbr_status_ret = regmap_read(dsp->regmap,
						 CS35L41_VPBR_STATUS,
						 &vpbr_status);
		s->vpbr_status = vpbr_status;
		regcache_cache_bypass(dsp->regmap, false);
		s->irq1_status1_ret = regmap_read(dsp->regmap,
						  CS35L41_IRQ1_STATUS1,
						  &irq1_status1);
		s->irq1_status1 = irq1_status1;
		s->dsp_wdt_ret = regmap_read(dsp->regmap,
					     CS35L41_DSP1_WDT_STATUS,
					     &dsp_wdt);
		s->dsp_wdt_status = dsp_wdt;
		/* High-priority CAL_SET_STATUS plus aux temperature
		 * and vmon_low coeff reads (all verified in the
		 * firmware descriptor dump; a missing control
		 * records -EINVAL in its ret).  Pure DSP RAM reads. */
		s->cal_set_status_ret = wm_adsp_read_ctl(dsp,
			"CAL_SET_STATUS", &cal_set_status,
			sizeof(cal_set_status));
		s->cal_set_status = be32_to_cpu(cal_set_status);
		s->cspl_temperature_ret = wm_adsp_read_ctl(dsp,
			"CSPL_TEMPERATURE", &cspl_temperature,
			sizeof(cspl_temperature));
		s->cspl_temperature = be32_to_cpu(cspl_temperature);
		s->vmon_low_ret = wm_adsp_read_ctl(dsp,
			"BDLOG_VMON_LOW_FLAG", &vmon_low,
			sizeof(vmon_low));
		s->vmon_low = be32_to_cpu(vmon_low);
	} else {
		s->clock_detect1_ret = regmap_read(dsp->regmap,
						   CS35L41_CLOCK_DETECT_1,
						   &clock_detect1);
		s->clock_detect1 = clock_detect1;
	}
}

static bool wm_adsp_state_poll_take_sample(struct wm_adsp *dsp,
					   const char *anchor,
					   ktime_t sched_ts,
					   int sched_offset_ms,
					   bool virt2_capture)
{
	if (dsp->state_poll_nsamples >= WM_ADSP_STATE_POLL_MAX_SAMPLES)
		return false;

	wm_adsp_state_poll_read_sample(dsp,
		&dsp->state_poll_samples[dsp->state_poll_nsamples],
		anchor, sched_ts, sched_offset_ms, virt2_capture, false);
	dsp->state_poll_nsamples++;
	return true;
}

/* R4.11-P4: take one runtime sample into the ring. */
static bool wm_adsp_state_poll_take_runtime_sample(struct wm_adsp *dsp,
						   ktime_t sched_ts,
						   int sched_offset_ms)
{
	struct wm_adsp_state_poll_sample *s;
	char name[24];

	s = &dsp->state_poll_runtime[dsp->state_poll_runtime_total %
		WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE];
	snprintf(name, sizeof(name), "runtime+%dms", sched_offset_ms);
	wm_adsp_state_poll_read_sample(dsp, s, name, sched_ts,
				       sched_offset_ms, false, true);
	s->seq = dsp->state_poll_runtime_total;
	dsp->state_poll_runtime_total++;
	return true;
}

/* R4.10-P1: begin a state_poll cycle at dsp_load_ev POST_PMU
 * entry (before wm_halo_event), resetting the sample buffer so
 * synchronous CORE_EN/RESUME event anchors captured during the
 * load path accumulate in the same cache the worker later
 * extends.  Sleepable (DAPM event) context only: it syncs any
 * previous cycle's worker first.  No-op when state_poll is off. */
void wm_adsp_state_poll_begin(struct wm_adsp *dsp, unsigned int cycle)
{
	if (!dsp->state_poll || !dsp->state_poll_work_init)
		return;

	dsp->state_poll_active = false;
	cancel_delayed_work_sync(&dsp->state_poll_work);
	memset(dsp->state_poll_samples, 0, sizeof(dsp->state_poll_samples));
	dsp->state_poll_nsamples = 0;
	dsp->state_poll_cycle = cycle;
	dsp->state_poll_next_offset = 0;
	dsp->state_poll_start_ts = ktime_get();
	dsp->state_poll_summary_done = false;
	dsp->state_poll_early = true;
	/* R4.12-P5: no CORE_EN yet this cycle; wm_halo_event()
	 * fills this from the module-static counter at the
	 * HALO_CORE_EN write below in the load path. */
	dsp->state_poll_core_en_seq = 0;
	/* R4.12-P5: warm the boot_id cache here (sleepable DAPM
	 * context) so header prints never need a first read. */
	(void)wm_adsp_state_poll_get_boot_id();
	/* R4.11-P4: fresh runtime ring for this cycle too. */
	wm_adsp_state_poll_runtime_reset(dsp);
}
EXPORT_SYMBOL_GPL(wm_adsp_state_poll_begin);

/* R4.10-P1: synchronous event-anchor sample (pre_core_en /
 * post_core_en from wm_halo_event with pwr_lock held, matching
 * the existing N5/N6 diag reads there; pre_resume /
 * post_resume_return from cs35l41_dsp_load_ev).  Records only;
 * never prints.  Ignored unless a cycle was begun (or the
 * worker is running) and the summary has not been flushed. */
void wm_adsp_state_poll_capture(struct wm_adsp *dsp, const char *anchor)
{
	if (!dsp->state_poll || !dsp->state_poll_work_init ||
	    dsp->state_poll_summary_done)
		return;
	if (!dsp->state_poll_early && !dsp->state_poll_active)
		return;

	wm_adsp_state_poll_take_sample(dsp, anchor, ktime_set(0, 0), -1,
				      !strcmp(anchor, "post_resume_return"));
}
EXPORT_SYMBOL_GPL(wm_adsp_state_poll_capture);

static ktime_t wm_adsp_state_poll_resume_anchor(struct wm_adsp *dsp)
{
	if (!wm_adsp_state_poll_ts_unset(dsp->state_poll_resume_cmd_ts))
		return dsp->state_poll_resume_cmd_ts;
	return dsp->state_poll_start_ts;
}

/* R4.11-P4: one runtime ring entry, seq-ordered print. */
static void wm_adsp_state_poll_print_runtime_sample(struct wm_adsp *dsp,
						    const char *tag,
						    const char *role,
						    struct wm_adsp_state_poll_sample *s,
						    ktime_t change_base)
{
	adsp_info(dsp,
	  "%s role=%s seq=%llu anchor=%s sched_offset_ms=%d sched_rel_resume_ms=%lld actual_rel_resume_ms=%lld delta_ms=%lld cspl_state=0x%x(%d) cspl_errorno=0x%x(%d) halo_state=0x%x(%d) halo_heartbeat=0x%x(%d) cal_set_status=0x%x(%d) cspl_mbox_sts_0x13004=0x%x(%d) irq1_status1=0x%x(%d) irq1_status2=0x%x(%d) pwr_ctrl1_global_en=%u(%d) pll_clk_ctrl=0x%x(%d) clock_detect_1=0x%x(%d) vpbr_status=0x%x(%d) dsp_wdt_status=0x%x(%d) cspl_temperature=0x%x(%d) vmon_low=0x%x(%d)\n",
	  tag, role, s->seq, s->anchor[0] ? s->anchor : "?",
	  s->sched_offset_ms,
	  wm_adsp_state_poll_rel_ms(s->sched_ts, change_base),
	  wm_adsp_state_poll_rel_ms(s->ts, change_base),
	  wm_adsp_state_poll_rel_ms(s->ts, s->sched_ts),
	  s->state, s->state_ret,
	  s->errorno, s->errorno_ret,
	  s->halo_state, s->halo_state_ret,
	  s->halo_heartbeat, s->halo_heartbeat_ret,
	  s->cal_set_status, s->cal_set_status_ret,
	  s->sts, s->sts_ret,
	  s->irq1_status1, s->irq1_status1_ret,
	  s->irq1_status2, s->irq_ret,
	  s->global_en, s->pwr_ret,
	  s->pll_clk_ctrl, s->pll_ret,
	  s->clock_detect1, s->clock_detect1_ret,
	  s->vpbr_status, s->vpbr_status_ret,
	  s->dsp_wdt_status, s->dsp_wdt_ret,
	  s->cspl_temperature, s->cspl_temperature_ret,
	  s->vmon_low, s->vmon_low_ret);
}

static struct wm_adsp_state_poll_sample *
wm_adsp_state_poll_runtime_at(struct wm_adsp *dsp,
			      unsigned long long seq)
{
	return &dsp->state_poll_runtime[seq %
		WM_ADSP_STATE_POLL_RUNTIME_RING_SIZE];
}

/* R4.11-P4: first-ERROR snapshot.  Own amp only: the four
 * wm_adsp instances have no cross-instance registry in this
 * file, so other amps are correlated by timestamp in the log
 * (every amp emits its own CSPLSNAP/CSPLRT lines).  Prints at
 * most PRE pre-error ring entries, the error entry, and the
 * post-error entries collected so far (<= POST).
 * R4.12-P5: an error first seen in the early window
 * (error_is_early) uses the same block shape with the early
 * samples as pre/error entries (seq in the printed lines is
 * the early sample index) and the runtime ring entries taken
 * after the transition as post entries. */
static void wm_adsp_state_poll_print_snapshot(struct wm_adsp *dsp,
					      const char *reason,
					      ktime_t change_base)
{
	unsigned long long oldest, err_seq, seq, pre_start, post_end;
	unsigned int valid, pre_count = 0, post_count = 0;
	bool error_found = false;
	bool is_early = dsp->state_poll_error_is_early;
	struct wm_adsp_state_poll_sample *s;

	if (dsp->state_poll_snapshot_done || !dsp->state_poll_error_pending)
		return;
	dsp->state_poll_snapshot_done = true;
	dsp->state_poll_error_pending = false;

	valid = wm_adsp_state_poll_runtime_valid(dsp);
	/* Runtime-armed errors always have at least the error
	 * ring entry; early-armed errors may legitimately have
	 * zero runtime samples yet (cancel path). */
	if (!valid && !is_early)
		return;
	oldest = dsp->state_poll_runtime_total - valid;
	err_seq = dsp->state_poll_error_seq;

	if (is_early) {
		unsigned int idx = dsp->state_poll_error_early_idx;
		struct wm_adsp_state_poll_sample *es = NULL;

		if (idx < dsp->state_poll_nsamples)
			es = &dsp->state_poll_samples[idx];
		error_found = es && !es->state_ret && es->state == 1;
		pre_start = idx >
			WM_ADSP_STATE_POLL_SNAPSHOT_PRE_SAMPLES ?
			idx - WM_ADSP_STATE_POLL_SNAPSHOT_PRE_SAMPLES : 0;
		post_end = 0;
		if (error_found) {
			pre_count = idx - (unsigned int)pre_start;
			post_end = dsp->state_poll_error_post_count;
			if (post_end > dsp->state_poll_runtime_total)
				post_end = dsp->state_poll_runtime_total;
			post_count = (unsigned int)post_end;
		}
	} else {
		error_found = err_seq >= oldest &&
			err_seq < dsp->state_poll_runtime_total;
		if (error_found) {
			pre_start = err_seq >
				WM_ADSP_STATE_POLL_SNAPSHOT_PRE_SAMPLES ?
				err_seq -
				WM_ADSP_STATE_POLL_SNAPSHOT_PRE_SAMPLES : 0;
			if (pre_start < oldest)
				pre_start = oldest;
			pre_count = (unsigned int)(err_seq - pre_start);
			post_end = err_seq + 1 +
				dsp->state_poll_error_post_count;
			if (post_end > dsp->state_poll_runtime_total)
				post_end = dsp->state_poll_runtime_total;
			if (post_end > err_seq + 1)
				post_count =
					(unsigned int)(post_end - err_seq - 1);
		} else {
			pre_start = oldest;
			post_end = oldest;
		}
	}

	adsp_info(dsp,
	  "CSPLSNAP reason=%s cycle=%u fw=%d error_seq=%llu error_found=%d pre_count=%u post_count=%u runtime_total=%llu running=%d booted=%d extclk_freq=%d cross_amp=own_only boot_id=%s dev_name=%s i2c_addr=0x%x spk=%d core_en_seq=%llu runtime_poll=%d early_exit=%s error_source=%s error_early_idx=%d\n",
	  reason, dsp->state_poll_cycle, dsp->fw, err_seq,
	  error_found ? 1 : 0, pre_count, post_count,
	  dsp->state_poll_runtime_total, dsp->running, dsp->booted,
	  dsp->state_poll_extclk_freq,
	  wm_adsp_state_poll_get_boot_id(),
	  wm_adsp_state_poll_dev_name(dsp),
	  wm_adsp_state_poll_i2c_addr(dsp),
	  wm_adsp_state_poll_spk_number(dsp),
	  dsp->state_poll_core_en_seq,
	  dsp->state_poll_runtime_poll ? 1 : 0,
	  dsp->state_poll_early_exit[0] ? dsp->state_poll_early_exit :
	  "none",
	  is_early ? "early" : "runtime",
	  is_early ? (int)dsp->state_poll_error_early_idx : -1);

	if (!error_found)
		return;
	if (is_early) {
		unsigned int idx = dsp->state_poll_error_early_idx;

		for (seq = pre_start; seq < idx; seq++) {
			struct wm_adsp_state_poll_sample tmp =
				dsp->state_poll_samples[seq];

			tmp.seq = seq;
			wm_adsp_state_poll_print_runtime_sample(dsp,
				"CSPLSNAP", "pre", &tmp, change_base);
		}
		{
			struct wm_adsp_state_poll_sample tmp =
				dsp->state_poll_samples[idx];

			tmp.seq = idx;
			wm_adsp_state_poll_print_runtime_sample(dsp,
				"CSPLSNAP", "error", &tmp, change_base);
		}
		for (seq = 0; seq < post_end; seq++) {
			s = wm_adsp_state_poll_runtime_at(dsp, seq);
			wm_adsp_state_poll_print_runtime_sample(dsp,
				"CSPLSNAP", "post", s, change_base);
		}
		return;
	}
	for (seq = pre_start; seq < err_seq; seq++) {
		s = wm_adsp_state_poll_runtime_at(dsp, seq);
		wm_adsp_state_poll_print_runtime_sample(dsp, "CSPLSNAP",
							"pre", s, change_base);
	}
	s = wm_adsp_state_poll_runtime_at(dsp, err_seq);
	wm_adsp_state_poll_print_runtime_sample(dsp, "CSPLSNAP",
						"error", s, change_base);
	for (seq = err_seq + 1; seq < post_end; seq++) {
		s = wm_adsp_state_poll_runtime_at(dsp, seq);
		wm_adsp_state_poll_print_runtime_sample(dsp, "CSPLSNAP",
							"post", s, change_base);
	}
}

/* R4.11-P4: runtime summary, printed once per cycle at cancel /
 * runtime_end / not_running / error_snapshot.  Header always;
 * ring entries in seq order when print_samples is set (skipped
 * after a snapshot printed the relevant window). */
static void wm_adsp_state_poll_print_runtime_summary(struct wm_adsp *dsp,
						     const char *reason,
						     bool print_samples)
{
	unsigned long long oldest, seq;
	unsigned int valid, err_samples = 0, i;
	struct wm_adsp_state_poll_sample *s;
	long long first_ms = -1, last_ms = -1;
	ktime_t change_base = wm_adsp_state_poll_resume_anchor(dsp);

	if (!dsp->state_poll_runtime_started || dsp->state_poll_runtime_done)
		return;
	dsp->state_poll_runtime_done = true;

	valid = wm_adsp_state_poll_runtime_valid(dsp);
	oldest = dsp->state_poll_runtime_total - valid;
	for (i = 0; i < valid; i++) {
		s = wm_adsp_state_poll_runtime_at(dsp, oldest + i);
		if (i == 0)
			first_ms = wm_adsp_state_poll_rel_ms(s->ts,
							     change_base);
		last_ms = wm_adsp_state_poll_rel_ms(s->ts, change_base);
		if (s->state_ret || s->errorno_ret || s->halo_state_ret ||
		    s->halo_heartbeat_ret || s->cal_set_status_ret ||
		    s->cspl_temperature_ret || s->vmon_low_ret ||
		    s->sts_ret || s->irq_ret || s->irq1_status1_ret ||
		    s->pwr_ret || s->pll_ret || s->clock_detect1_ret ||
		    s->vpbr_status_ret || s->dsp_wdt_ret)
			err_samples++;
	}

	adsp_info(dsp,
	  "CSPLRT reason=%s cycle=%u fw=%d runtime_samples=%llu ring_valid=%u skipped=%llu err_samples=%u snapshot_done=%d phase=%u running=%d booted=%d extclk_freq=%d first_rel_resume_ms=%lld last_rel_resume_ms=%lld boot_id=%s dev_name=%s i2c_addr=0x%x spk=%d core_en_seq=%llu runtime_poll=%d early_exit=%s\n",
	  reason, dsp->state_poll_cycle, dsp->fw,
	  dsp->state_poll_runtime_total, valid,
	  dsp->state_poll_runtime_skipped, err_samples,
	  dsp->state_poll_snapshot_done ? 1 : 0,
	  dsp->state_poll_runtime_phase, dsp->running, dsp->booted,
	  dsp->state_poll_extclk_freq, first_ms, last_ms,
	  wm_adsp_state_poll_get_boot_id(),
	  wm_adsp_state_poll_dev_name(dsp),
	  wm_adsp_state_poll_i2c_addr(dsp),
	  wm_adsp_state_poll_spk_number(dsp),
	  dsp->state_poll_core_en_seq,
	  dsp->state_poll_runtime_poll ? 1 : 0,
	  dsp->state_poll_early_exit[0] ? dsp->state_poll_early_exit :
	  "none");

	if (!print_samples || !valid)
		return;
	for (seq = oldest; seq < dsp->state_poll_runtime_total; seq++) {
		s = wm_adsp_state_poll_runtime_at(dsp, seq);
		wm_adsp_state_poll_print_runtime_sample(dsp, "CSPLRT",
							"ring", s, change_base);
	}
}

static ktime_t wm_adsp_state_poll_runtime_sched(struct wm_adsp *dsp,
						ktime_t anchor)
{
	return ktime_add_ms(anchor, dsp->state_poll_runtime_next_ms +
		wm_adsp_state_poll_runtime_stagger_ms(dsp));
}

static void wm_adsp_state_poll_runtime_finish(struct wm_adsp *dsp,
					      const char *reason,
					      ktime_t anchor)
{
	dsp->state_poll_active = false;
	if (dsp->state_poll_error_pending)
		wm_adsp_state_poll_print_snapshot(dsp, reason, anchor);
	wm_adsp_state_poll_print_runtime_summary(dsp, reason,
		!dsp->state_poll_snapshot_done);
}

/* R4.11-P4 runtime-phase worker (same delayed_work as the early
 * window).  Missed nominal samples (>1 cadence late, e.g. after
 * a long stall/suspend awake-gap) are skipped and counted so
 * sampling can never burst catch-up traffic onto bus 2. */
static void wm_adsp_state_poll_runtime_work(struct wm_adsp *dsp)
{
	ktime_t anchor, sched, now;
	struct wm_adsp_state_poll_sample *s;
	long long delay_ms;
	int step_ms;

	if (!dsp->state_poll_active)
		return;

	anchor = wm_adsp_state_poll_resume_anchor(dsp);
	/* DSP powered down without a cancel (e.g. hibernate
	 * entry): stop here and flush once instead of sampling
	 * a dead core for the rest of the window. */
	if (!dsp->running) {
		wm_adsp_state_poll_runtime_finish(dsp, "not_running",
						  anchor);
		return;
	}

	step_ms = wm_adsp_state_poll_runtime_step_ms(dsp);
	for (;;) {
		sched = wm_adsp_state_poll_runtime_sched(dsp, anchor);
		now = ktime_get();
		if (ktime_compare(now, sched) < 0) {
			delay_ms = wm_adsp_state_poll_rel_ms(sched, now);
			if (delay_ms < 0)
				delay_ms = 0;
			schedule_delayed_work(&dsp->state_poll_work,
				msecs_to_jiffies((unsigned int)delay_ms));
			return;
		}
		if (wm_adsp_state_poll_rel_ms(now, sched) <= step_ms)
			break;
		dsp->state_poll_runtime_skipped++;
		if (!wm_adsp_state_poll_runtime_advance(dsp)) {
			wm_adsp_state_poll_runtime_finish(dsp,
							  "runtime_end",
							  anchor);
			return;
		}
		step_ms = wm_adsp_state_poll_runtime_step_ms(dsp);
	}

	wm_adsp_state_poll_take_runtime_sample(dsp, sched,
		dsp->state_poll_runtime_next_ms);
	s = wm_adsp_state_poll_runtime_at(dsp,
		dsp->state_poll_runtime_total - 1);

	/* First sampled 0->1 CSPL_STATE transition in the runtime
	 * phase arms the snapshot; prev_state was seeded from the
	 * last early sample at the phase transition. */
	if (!s->state_ret) {
		if (dsp->state_poll_prev_state_valid &&
		    dsp->state_poll_prev_state == 0 && s->state == 1 &&
		    !dsp->state_poll_snapshot_done &&
		    !dsp->state_poll_error_pending) {
			dsp->state_poll_error_pending = true;
			dsp->state_poll_error_is_early = false;
			dsp->state_poll_error_seq = s->seq;
			dsp->state_poll_error_post_count = 0;
		}
		dsp->state_poll_prev_state = s->state;
		dsp->state_poll_prev_state_valid = true;
	}
	/* Count every taken post-error sample (even a failed
	 * read) so the snapshot's seq arithmetic stays exact.
	 * An early-armed error (R4.12-P5) has no runtime error_seq,
	 * so every runtime sample taken after the transition is a
	 * post sample. */
	if (dsp->state_poll_error_pending &&
	    (dsp->state_poll_error_is_early ||
	     s->seq > dsp->state_poll_error_seq))
		dsp->state_poll_error_post_count++;

	/* Cancelled concurrently: the cancel path flushes. */
	if (!dsp->state_poll_active)
		return;

	if (dsp->state_poll_error_pending &&
	    dsp->state_poll_error_post_count >=
	    WM_ADSP_STATE_POLL_SNAPSHOT_POST_SAMPLES) {
		wm_adsp_state_poll_runtime_finish(dsp, "error_snapshot",
						  anchor);
		return;
	}

	if (!wm_adsp_state_poll_runtime_advance(dsp)) {
		wm_adsp_state_poll_runtime_finish(dsp, "runtime_end",
						  anchor);
		return;
	}

	sched = wm_adsp_state_poll_runtime_sched(dsp, anchor);
	delay_ms = wm_adsp_state_poll_rel_ms(sched, ktime_get());
	if (delay_ms < 0)
		delay_ms = 0;
	schedule_delayed_work(&dsp->state_poll_work,
			      msecs_to_jiffies((unsigned int)delay_ms));
}

/* R4.12-P5: runtime phase is active iff both switches are on
 * (state_poll gates the whole diagnostic, runtime_poll gates
 * only the post-early continuation). */
static bool wm_adsp_state_poll_runtime_enabled(struct wm_adsp *dsp)
{
	return dsp->state_poll && dsp->state_poll_runtime_poll;
}

/* R4.12-P5: scan the cached early samples for the first valid
 * 0->1 CSPL_STATE transition and arm the snapshot path with
 * that sample as the error entry (pre = preceding early
 * samples).  A flip first seen by the last early sample is
 * found here as well.  Returns true when armed by this scan. */
static bool wm_adsp_state_poll_scan_early_flip(struct wm_adsp *dsp)
{
	unsigned int i;
	int prev = 0;
	bool prev_valid = false;

	if (dsp->state_poll_snapshot_done || dsp->state_poll_error_pending)
		return false;
	for (i = 0; i < dsp->state_poll_nsamples; i++) {
		struct wm_adsp_state_poll_sample *s =
			&dsp->state_poll_samples[i];

		if (s->state_ret)
			continue;
		if (prev_valid && prev == 0 && s->state == 1) {
			dsp->state_poll_error_pending = true;
			dsp->state_poll_error_is_early = true;
			dsp->state_poll_error_early_idx = i;
			dsp->state_poll_error_seq = 0;
			dsp->state_poll_error_post_count = 0;
			return true;
		}
		prev = s->state;
		prev_valid = true;
	}
	return false;
}

/* R4.12-P5: seed prev_state from the last valid early sample
 * so a flip straddling the phase boundary is still detected
 * as 0->1 by the first runtime sample. */
static void wm_adsp_state_poll_seed_prev_from_early(struct wm_adsp *dsp)
{
	unsigned int i;

	dsp->state_poll_prev_state_valid = false;
	for (i = dsp->state_poll_nsamples; i > 0; i--) {
		struct wm_adsp_state_poll_sample *p =
			&dsp->state_poll_samples[i - 1];

		if (!p->state_ret) {
			dsp->state_poll_prev_state = p->state;
			dsp->state_poll_prev_state_valid = true;
			break;
		}
	}
}

/* R4.12-P5: shared early->runtime transition for every early
 * exit (last offset, 250ms safety bound, buffer_full, already
 * complete).  Prints the existing early summary with the
 * caller's reason at the existing point, then -- only when
 * the runtime poll is enabled and the anchor is valid --
 * arms an early flip if present, seeds prev_state, and keeps
 * the same worker running in the runtime ring.  With the
 * runtime poll off this is exactly the pre-R4.11 stop.  True
 * runaway remains a hard stop: invalid anchor (here) and
 * cancel (in wm_adsp_state_poll_cancel). */
static bool wm_adsp_state_poll_enter_runtime(struct wm_adsp *dsp,
					     const char *summary_reason,
					     const char *exit_detail)
{
	ktime_t anchor, sched;
	long long delay_ms;

	wm_adsp_state_poll_print_summary(dsp, summary_reason);
	if (!dsp->state_poll_active)
		return false;
	if (!wm_adsp_state_poll_runtime_enabled(dsp) ||
	    dsp->state_poll_runtime_started) {
		dsp->state_poll_active = false;
		return false;
	}
	anchor = wm_adsp_state_poll_resume_anchor(dsp);
	if (wm_adsp_state_poll_ts_unset(anchor)) {
		dsp->state_poll_active = false;
		return false;
	}
	strscpy(dsp->state_poll_early_exit, exit_detail,
		sizeof(dsp->state_poll_early_exit));
	(void)wm_adsp_state_poll_scan_early_flip(dsp);
	wm_adsp_state_poll_seed_prev_from_early(dsp);
	dsp->state_poll_runtime_started = true;
	dsp->state_poll_runtime_phase = 1;
	dsp->state_poll_runtime_next_ms =
		WM_ADSP_STATE_POLL_RUNTIME_PHASE1_START_MS;
	sched = wm_adsp_state_poll_runtime_sched(dsp, anchor);
	delay_ms = wm_adsp_state_poll_rel_ms(sched, ktime_get());
	if (delay_ms < 0)
		delay_ms = 0;
	schedule_delayed_work(&dsp->state_poll_work,
		msecs_to_jiffies((unsigned int)delay_ms));
	return true;
}

static void wm_adsp_state_poll_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct wm_adsp *dsp = container_of(dwork, struct wm_adsp,
					   state_poll_work);
	ktime_t anchor, sched, now, next_sched;
	char name[24];
	long long delay_ms;
	bool buffer_full;

	if (!dsp->state_poll_active)
		return;

	/* R4.11-P4: once the early window has been summarised the
	 * same worker continues in the runtime ring (own bounds,
	 * own missed-sample policy); the early path below is
	 * unchanged. */
	if (dsp->state_poll_runtime_started) {
		wm_adsp_state_poll_runtime_work(dsp);
		return;
	}

	anchor = wm_adsp_state_poll_resume_anchor(dsp);
	if (wm_adsp_state_poll_ts_unset(anchor)) {
		/* True runaway (no RESUME/start anchor): hard stop. */
		dsp->state_poll_active = false;
		wm_adsp_state_poll_print_summary(dsp, "invalid_anchor");
		return;
	}
	if (dsp->state_poll_next_offset >=
	    WM_ADSP_STATE_POLL_NRESUME_OFFSETS) {
		/* Defensive: normally handled at the last taken
		 * offset below. */
		wm_adsp_state_poll_enter_runtime(dsp, "window_end",
						 "already_complete");
		return;
	}

	sched = ktime_add_ms(anchor,
		wm_adsp_state_poll_resume_offsets_ms[
			dsp->state_poll_next_offset]);
	now = ktime_get();
	if (ktime_compare(now, sched) < 0) {
		/* Woken early: re-arm for the remaining time. */
		delay_ms = (long long)ktime_to_ms(ktime_sub(sched, now));
		schedule_delayed_work(&dsp->state_poll_work,
				      msecs_to_jiffies((unsigned int)delay_ms));
		return;
	}
	/* Safety bound: never let a stalled worker stretch the
	 * early cycle far past the last offset.  R4.12-P5: when
	 * the runtime poll is on, hand over to the runtime phase
	 * (same window_end summary) instead of stopping -- a late
	 * wake previously left slipped amps with no runtime
	 * record at all.  With the runtime poll off the helper
	 * prints the same summary and stops as before. */
	if (wm_adsp_state_poll_rel_ms(now, anchor) >
	    WM_ADSP_STATE_POLL_WINDOW_MS) {
		wm_adsp_state_poll_enter_runtime(dsp, "window_end",
						 "safety_bound");
		return;
	}

	snprintf(name, sizeof(name), "resume+%dms",
		 wm_adsp_state_poll_resume_offsets_ms[
			 dsp->state_poll_next_offset]);
	wm_adsp_state_poll_take_sample(dsp, name, sched,
		wm_adsp_state_poll_resume_offsets_ms[
			dsp->state_poll_next_offset], true);

	/* Cancelled concurrently: the cancel path prints the summary. */
	if (!dsp->state_poll_active)
		return;

	dsp->state_poll_next_offset++;
	buffer_full = dsp->state_poll_nsamples >=
		      WM_ADSP_STATE_POLL_MAX_SAMPLES;
	if (buffer_full) {
		wm_adsp_state_poll_enter_runtime(dsp, "buffer_full",
						 "buffer_full");
		return;
	}
	if (dsp->state_poll_next_offset >=
	    WM_ADSP_STATE_POLL_NRESUME_OFFSETS) {
		/* Last early offset taken: print the existing
		 * summary at exactly the existing point, then
		 * continue into the runtime ring instead of
		 * stopping (unless the runtime poll is off). */
		wm_adsp_state_poll_enter_runtime(dsp, "window_end",
						 "last_offset");
		return;
	}

	next_sched = ktime_add_ms(anchor,
		wm_adsp_state_poll_resume_offsets_ms[
			dsp->state_poll_next_offset]);
	delay_ms = wm_adsp_state_poll_rel_ms(next_sched, ktime_get());
	if (delay_ms < 0)
		delay_ms = 0;
	schedule_delayed_work(&dsp->state_poll_work,
			      msecs_to_jiffies((unsigned int)delay_ms));
}

void wm_adsp_state_poll_start(struct wm_adsp *dsp, unsigned int cycle,
			      int extclk_freq)
{
	ktime_t anchor;
	long long delay_ms;

	if (!dsp->state_poll || !dsp->state_poll_work_init)
		return;

	cancel_delayed_work_sync(&dsp->state_poll_work);
	dsp->state_poll_active = false;
	/* Preserve synchronous event anchors captured since
	 * wm_adsp_state_poll_begin() for this same cycle; otherwise
	 * (no begin, or a different cycle) start a fresh buffer.
	 * The preserved start timestamp is the begin time, so the
	 * summary window_ms spans CORE_EN..last sample. */
	if (!(dsp->state_poll_early && dsp->state_poll_cycle == cycle &&
	      !dsp->state_poll_summary_done)) {
		memset(dsp->state_poll_samples, 0,
		       sizeof(dsp->state_poll_samples));
		dsp->state_poll_nsamples = 0;
		dsp->state_poll_start_ts = ktime_get();
		dsp->state_poll_early = true;
		/* R4.11-P4: no begun cycle to preserve, so the
		 * runtime ring starts fresh too (the preserved
		 * path keeps the ring reset done by begin()). */
		wm_adsp_state_poll_runtime_reset(dsp);
	}
	dsp->state_poll_cycle = cycle;
	dsp->state_poll_extclk_freq = extclk_freq;
	dsp->state_poll_summary_done = false;
	dsp->state_poll_next_offset = 0;
	dsp->state_poll_active = true;
	/* First offset is anchored to the actual RESUME command
	 * timestamp (already recorded by the mailbox helper); by
	 * now it may already be in the past (ACK window), in which
	 * case the worker captures immediately and the sample's
	 * scheduled-vs-actual times show the lateness. */
	anchor = wm_adsp_state_poll_resume_anchor(dsp);
	delay_ms = wm_adsp_state_poll_resume_offsets_ms[0] -
		wm_adsp_state_poll_rel_ms(ktime_get(), anchor);
	if (delay_ms < 0)
		delay_ms = 0;
	schedule_delayed_work(&dsp->state_poll_work,
			      msecs_to_jiffies((unsigned int)delay_ms));
}
EXPORT_SYMBOL_GPL(wm_adsp_state_poll_start);

void wm_adsp_state_poll_cancel(struct wm_adsp *dsp)
{
	bool was_active;

	if (!dsp->state_poll_work_init)
		return;

	/* R4.10-P1: also flush a begun-but-never-started cycle
	 * (event anchors only, e.g. a failed wait_ready) so early
	 * samples are never silently dropped. */
	was_active = dsp->state_poll_active || dsp->state_poll_early;
	dsp->state_poll_active = false;
	dsp->state_poll_early = false;
	cancel_delayed_work_sync(&dsp->state_poll_work);
	if (was_active && dsp->state_poll_nsamples &&
	    !dsp->state_poll_summary_done) {
		wm_adsp_state_poll_print_summary(dsp, "cancelled");
		/* R4.12-P5: a flip already seen by the taken early
		 * samples still gets its snapshot (pre = early
		 * samples, post = none yet) when the runtime poll
		 * is on; with it off, cancel prints the early
		 * summary only, as before.  Cancel remains a hard
		 * stop: no runtime transition is started here. */
		if (wm_adsp_state_poll_runtime_enabled(dsp) &&
		    wm_adsp_state_poll_scan_early_flip(dsp)) {
			strscpy(dsp->state_poll_early_exit, "cancelled",
				sizeof(dsp->state_poll_early_exit));
			wm_adsp_state_poll_print_snapshot(dsp, "cancelled",
				wm_adsp_state_poll_resume_anchor(dsp));
		}
	} else if (dsp->state_poll_runtime_started &&
		   !dsp->state_poll_runtime_done) {
		/* R4.11-P4: flush a pending first-ERROR snapshot
		 * (with however many post samples exist), then the
		 * runtime summary.  The early summary above is
		 * untouched: when it runs, runtime never started. */
		bool print_samples = !dsp->state_poll_snapshot_done;

		if (dsp->state_poll_error_pending)
			wm_adsp_state_poll_print_snapshot(dsp, "cancelled",
				wm_adsp_state_poll_resume_anchor(dsp));
		wm_adsp_state_poll_print_runtime_summary(dsp, "cancelled",
			print_samples && !dsp->state_poll_snapshot_done);
	}
}
EXPORT_SYMBOL_GPL(wm_adsp_state_poll_cancel);

static void wm_adsp_ctl_fixup_base(struct wm_adsp *dsp,
				   const struct wm_adsp_alg_region *alg_region)
{
	struct wm_coeff_ctl *ctl;
	const char *fw_txt;

	switch (dsp->type) {
	case WMFW_VPU:
		fw_txt = wm_vpu_fw_text[dsp->fw];
		break;
	case WMFW_ADSP1:
	case WMFW_ADSP2:
	case WMFW_HALO:
		fw_txt = dsp->fw_enum.texts[dsp->fw];
		break;
	default:
		return;
	}

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (ctl->fw_name == fw_txt &&
		    alg_region->alg == ctl->alg_region.alg &&
		    alg_region->type == ctl->alg_region.type) {
			ctl->alg_region.base = alg_region->base;
		}
	}
}

static void *wm_adsp_read_algs(struct wm_adsp *dsp, size_t n_algs,
			       const struct wm_adsp_region *mem,
			       unsigned int pos, unsigned int len)
{
	void *alg;
	unsigned int reg;
	int ret;
	__be32 val;

	if (n_algs == 0) {
		adsp_err(dsp, "No algorithms\n");
		return ERR_PTR(-EINVAL);
	}

	if (n_algs > 1024) {
		adsp_err(dsp, "Algorithm count %zx excessive\n", n_algs);
		return ERR_PTR(-EINVAL);
	}

	/* Read the terminator first to validate the length */
	reg = wm_adsp_region_to_reg(dsp, mem, pos + len),

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, reg, &val, sizeof(val));
	if (ret != 0) {
		adsp_err(dsp, "Failed to read algorithm list end: %d\n", ret);
		return ERR_PTR(ret);
	}

	if (be32_to_cpu(val) != 0xbedead)
		adsp_warn(dsp, "Algorithm list end %x 0x%x != 0xbedead\n", reg,
			  be32_to_cpu(val));

	/* Convert length from DSP words to bytes */
	len *= sizeof(u32);

	alg = kzalloc(len, GFP_KERNEL | GFP_DMA);
	if (!alg)
		return ERR_PTR(-ENOMEM);

	reg = wm_adsp_region_to_reg(dsp, mem, pos),

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, reg, alg, len);
	if (ret != 0) {
		adsp_err(dsp, "Failed to read algorithm list: %d\n", ret);
		kfree(alg);
		return ERR_PTR(ret);
	}

	return alg;
}

static struct wm_adsp_alg_region *
wm_adsp_find_alg_region(struct wm_adsp *dsp, int type, unsigned int id)
{
	struct wm_adsp_alg_region *alg_region;

	list_for_each_entry (alg_region, &dsp->alg_regions, list) {
		if (id == alg_region->alg && type == alg_region->type)
			return alg_region;
	}

	return NULL;
}

static struct wm_adsp_alg_region *
wm_adsp_create_region(struct wm_adsp *dsp, int type, __be32 id, __be32 base)
{
	struct wm_adsp_alg_region *alg_region;

	alg_region = kzalloc(sizeof(*alg_region), GFP_KERNEL);
	if (!alg_region)
		return ERR_PTR(-ENOMEM);

	alg_region->type = type;
	alg_region->alg = be32_to_cpu(id);
	alg_region->base = be32_to_cpu(base);

	list_add_tail(&alg_region->list, &dsp->alg_regions);

	if (dsp->fw_ver > 0)
		wm_adsp_ctl_fixup_base(dsp, alg_region);

	return alg_region;
}

static void wm_adsp_free_alg_regions(struct wm_adsp *dsp)
{
	struct wm_adsp_alg_region *alg_region;

	while (!list_empty(&dsp->alg_regions)) {
		alg_region = list_first_entry(&dsp->alg_regions,
					      struct wm_adsp_alg_region, list);
		list_del(&alg_region->list);
		kfree(alg_region);
	}
}

static int wm_adsp1_setup_algs(struct wm_adsp *dsp)
{
	struct wmfw_adsp1_id_hdr adsp1_id;
	struct wmfw_adsp1_alg_hdr *adsp1_alg;
	struct wm_adsp_alg_region *alg_region;
	const struct wm_adsp_region *mem;
	unsigned int pos, len;
	size_t n_algs;
	int i, ret;

	mem = wm_adsp_find_region(dsp, WMFW_ADSP1_DM);
	if (WARN_ON(!mem))
		return -EINVAL;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, mem->base, &adsp1_id,
				sizeof(adsp1_id));
	if (ret != 0) {
		adsp_err(dsp, "Failed to read algorithm info: %d\n", ret);
		return ret;
	}

	n_algs = be32_to_cpu(adsp1_id.n_algs);
	dsp->fw_id = be32_to_cpu(adsp1_id.fw.id);
	adsp_info(dsp, "Firmware: %x v%d.%d.%d, %zu algorithms\n", dsp->fw_id,
		  (be32_to_cpu(adsp1_id.fw.ver) & 0xff0000) >> 16,
		  (be32_to_cpu(adsp1_id.fw.ver) & 0xff00) >> 8,
		  be32_to_cpu(adsp1_id.fw.ver) & 0xff, n_algs);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP1_ZM, adsp1_id.fw.id,
					   adsp1_id.zm);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP1_DM, adsp1_id.fw.id,
					   adsp1_id.dm);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	/* Calculate offset and length in DSP words */
	pos = sizeof(adsp1_id) / sizeof(u32);
	len = (sizeof(*adsp1_alg) * n_algs) / sizeof(u32);

	adsp1_alg = wm_adsp_read_algs(dsp, n_algs, mem, pos, len);
	if (IS_ERR(adsp1_alg))
		return PTR_ERR(adsp1_alg);

	for (i = 0; i < n_algs; i++) {
		adsp_info(dsp, "%d: ID %x v%d.%d.%d DM@%x ZM@%x\n", i,
			  be32_to_cpu(adsp1_alg[i].alg.id),
			  (be32_to_cpu(adsp1_alg[i].alg.ver) & 0xff0000) >> 16,
			  (be32_to_cpu(adsp1_alg[i].alg.ver) & 0xff00) >> 8,
			  be32_to_cpu(adsp1_alg[i].alg.ver) & 0xff,
			  be32_to_cpu(adsp1_alg[i].dm),
			  be32_to_cpu(adsp1_alg[i].zm));

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP1_DM,
						   adsp1_alg[i].alg.id,
						   adsp1_alg[i].dm);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
		if (dsp->fw_ver == 0) {
			if (i + 1 < n_algs) {
				len = be32_to_cpu(adsp1_alg[i + 1].dm);
				len -= be32_to_cpu(adsp1_alg[i].dm);
				len *= 4;
				wm_adsp_create_control(
					dsp, alg_region, 0, len, NULL, 0, 0,
					SNDRV_CTL_ELEM_TYPE_BYTES);
			} else {
				adsp_warn(
					dsp,
					"Missing length info for region DM with ID %x\n",
					be32_to_cpu(adsp1_alg[i].alg.id));
			}
		}

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP1_ZM,
						   adsp1_alg[i].alg.id,
						   adsp1_alg[i].zm);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
		if (dsp->fw_ver == 0) {
			if (i + 1 < n_algs) {
				len = be32_to_cpu(adsp1_alg[i + 1].zm);
				len -= be32_to_cpu(adsp1_alg[i].zm);
				len *= 4;
				wm_adsp_create_control(
					dsp, alg_region, 0, len, NULL, 0, 0,
					SNDRV_CTL_ELEM_TYPE_BYTES);
			} else {
				adsp_warn(
					dsp,
					"Missing length info for region ZM with ID %x\n",
					be32_to_cpu(adsp1_alg[i].alg.id));
			}
		}
	}

out:
	kfree(adsp1_alg);
	return ret;
}

static int wm_adsp2_setup_algs(struct wm_adsp *dsp)
{
	struct wmfw_adsp2_id_hdr adsp2_id;
	struct wmfw_adsp2_alg_hdr *adsp2_alg;
	struct wm_adsp_alg_region *alg_region;
	const struct wm_adsp_region *mem;
	unsigned int pos, len;
	size_t n_algs;
	int i, ret;

	mem = wm_adsp_find_region(dsp, WMFW_ADSP2_XM);
	if (WARN_ON(!mem))
		return -EINVAL;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, mem->base, &adsp2_id,
				sizeof(adsp2_id));
	if (ret != 0) {
		adsp_err(dsp, "Failed to read algorithm info: %d\n", ret);
		return ret;
	}

	n_algs = be32_to_cpu(adsp2_id.n_algs);
	dsp->fw_id = be32_to_cpu(adsp2_id.fw.id);
	dsp->fw_id_version = be32_to_cpu(adsp2_id.fw.ver);
	dsp->fw_vendor_id = 0;
	adsp_info(dsp, "Firmware: %x v%d.%d.%d, %zu algorithms\n", dsp->fw_id,
		  (dsp->fw_id_version & 0xff0000) >> 16,
		  (dsp->fw_id_version & 0xff00) >> 8, dsp->fw_id_version & 0xff,
		  n_algs);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_XM, adsp2_id.fw.id,
					   adsp2_id.xm);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_YM, adsp2_id.fw.id,
					   adsp2_id.ym);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	switch (dsp->type) {
	case WMFW_HALO:
		break;
	default:
		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_ZM,
						   adsp2_id.fw.id, adsp2_id.zm);
		if (IS_ERR(alg_region))
			return PTR_ERR(alg_region);
		break;
	}

	/* Calculate offset and length in DSP words */
	pos = sizeof(adsp2_id) / sizeof(u32);
	len = (sizeof(*adsp2_alg) * n_algs) / sizeof(u32);

	adsp2_alg = wm_adsp_read_algs(dsp, n_algs, mem, pos, len);
	if (IS_ERR(adsp2_alg))
		return PTR_ERR(adsp2_alg);

	for (i = 0; i < n_algs; i++) {
		adsp_info(dsp, "%d: ID %x v%d.%d.%d XM@%x YM@%x ZM@%x\n", i,
			  be32_to_cpu(adsp2_alg[i].alg.id),
			  (be32_to_cpu(adsp2_alg[i].alg.ver) & 0xff0000) >> 16,
			  (be32_to_cpu(adsp2_alg[i].alg.ver) & 0xff00) >> 8,
			  be32_to_cpu(adsp2_alg[i].alg.ver) & 0xff,
			  be32_to_cpu(adsp2_alg[i].xm),
			  be32_to_cpu(adsp2_alg[i].ym),
			  be32_to_cpu(adsp2_alg[i].zm));

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_XM,
						   adsp2_alg[i].alg.id,
						   adsp2_alg[i].xm);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
		if (dsp->fw_ver == 0) {
			if (i + 1 < n_algs) {
				len = be32_to_cpu(adsp2_alg[i + 1].xm);
				len -= be32_to_cpu(adsp2_alg[i].xm);
				len *= 4;
				wm_adsp_create_control(
					dsp, alg_region, 0, len, NULL, 0, 0,
					SNDRV_CTL_ELEM_TYPE_BYTES);
			} else {
				adsp_warn(
					dsp,
					"Missing length info for region XM with ID %x\n",
					be32_to_cpu(adsp2_alg[i].alg.id));
			}
		}

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_YM,
						   adsp2_alg[i].alg.id,
						   adsp2_alg[i].ym);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
		if (dsp->fw_ver == 0) {
			if (i + 1 < n_algs) {
				len = be32_to_cpu(adsp2_alg[i + 1].ym);
				len -= be32_to_cpu(adsp2_alg[i].ym);
				len *= 4;
				wm_adsp_create_control(
					dsp, alg_region, 0, len, NULL, 0, 0,
					SNDRV_CTL_ELEM_TYPE_BYTES);
			} else {
				adsp_warn(
					dsp,
					"Missing length info for region YM with ID %x\n",
					be32_to_cpu(adsp2_alg[i].alg.id));
			}
		}

		/* no ZM on HALO */
		if (dsp->type == WMFW_HALO)
			continue;

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_ZM,
						   adsp2_alg[i].alg.id,
						   adsp2_alg[i].zm);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
		if (dsp->fw_ver == 0) {
			if (i + 1 < n_algs) {
				len = be32_to_cpu(adsp2_alg[i + 1].zm);
				len -= be32_to_cpu(adsp2_alg[i].zm);
				len *= 4;
				wm_adsp_create_control(
					dsp, alg_region, 0, len, NULL, 0, 0,
					SNDRV_CTL_ELEM_TYPE_BYTES);
			} else {
				adsp_warn(
					dsp,
					"Missing length info for region ZM with ID %x\n",
					be32_to_cpu(adsp2_alg[i].alg.id));
			}
		}
	}

out:
	kfree(adsp2_alg);
	return ret;
}

static int wm_halo_setup_algs(struct wm_adsp *dsp)
{
	struct wmfw_halo_id_hdr halo_id;
	struct wmfw_halo_alg_hdr *halo_alg;
	struct wm_adsp_alg_region *alg_region;
	const struct wm_adsp_region *mem;
	unsigned int pos, len, block_rev;
	size_t n_algs;
	int i, ret;

	mem = wm_adsp_find_region(dsp, WMFW_ADSP2_XM);
	if (WARN_ON(!mem))
		return -EINVAL;

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, mem->base, &halo_id,
				sizeof(halo_id));
	if (ret != 0) {
		adsp_err(dsp, "Failed to read algorithm info: %d\n", ret);
		return ret;
	}

	block_rev = be32_to_cpu(halo_id.fw.block_rev) >> 16;
	switch (block_rev) {
	case 3:
		break;
	default:
		adsp_err(dsp, "Unknown firmware ID block version 0x%x\n",
			 block_rev);
		return -EINVAL;
	}

	n_algs = be32_to_cpu(halo_id.n_algs);
	dsp->fw_id = be32_to_cpu(halo_id.fw.id);
	dsp->fw_id_version = be32_to_cpu(halo_id.fw.ver);
	dsp->fw_vendor_id = be32_to_cpu(halo_id.fw.vendor_id);
	adsp_info(dsp, "Firmware: %x vendor: 0x%x v%d.%d.%d, %zu algorithms\n",
		  dsp->fw_id, dsp->fw_vendor_id,
		  (dsp->fw_id_version & 0xff0000) >> 16,
		  (dsp->fw_id_version & 0xff00) >> 8, dsp->fw_id_version & 0xff,
		  n_algs);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_XM, halo_id.fw.id,
					   halo_id.xm_base);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	alg_region = wm_adsp_create_region(dsp, WMFW_HALO_XM_PACKED,
					   halo_id.fw.id, halo_id.xm_base);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_YM, halo_id.fw.id,
					   halo_id.ym_base);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	alg_region = wm_adsp_create_region(dsp, WMFW_HALO_YM_PACKED,
					   halo_id.fw.id, halo_id.ym_base);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	/* Calculate offset and length in DSP words */
	pos = sizeof(halo_id) / sizeof(u32);
	len = (sizeof(*halo_alg) * n_algs) / sizeof(u32);

	halo_alg = wm_adsp_read_algs(dsp, n_algs, mem, pos, len);
	if (IS_ERR(halo_alg))
		return PTR_ERR(halo_alg);

	for (i = 0; i < n_algs; i++) {
		adsp_info(dsp, "%d: ID %x v%d.%d.%d XM@%x YM@%x\n", i,
			  be32_to_cpu(halo_alg[i].alg.id),
			  (be32_to_cpu(halo_alg[i].alg.ver) & 0xff0000) >> 16,
			  (be32_to_cpu(halo_alg[i].alg.ver) & 0xff00) >> 8,
			  be32_to_cpu(halo_alg[i].alg.ver) & 0xff,
			  be32_to_cpu(halo_alg[i].xm_base),
			  be32_to_cpu(halo_alg[i].ym_base));

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_XM,
						   halo_alg[i].alg.id,
						   halo_alg[i].xm_base);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}

		alg_region = wm_adsp_create_region(dsp, WMFW_HALO_XM_PACKED,
						   halo_alg[i].alg.id,
						   halo_alg[i].xm_base);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}

		alg_region = wm_adsp_create_region(dsp, WMFW_ADSP2_YM,
						   halo_alg[i].alg.id,
						   halo_alg[i].ym_base);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}

		alg_region = wm_adsp_create_region(dsp, WMFW_HALO_YM_PACKED,
						   halo_alg[i].alg.id,
						   halo_alg[i].ym_base);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
	}

out:
	kfree(halo_alg);
	return ret;
}

int wm_vpu_setup_algs(struct wm_adsp *vpu)
{
	const struct wm_adsp_region *mem;
	struct wmfw_vpu_id_hdr vpu_id;
	struct wmfw_vpu_alg_hdr *vpu_alg;
	unsigned int pos, len, block_rev;
	struct wm_adsp_alg_region *alg_region;
	size_t n_algs;
	int i, ret;

	mem = wm_adsp_find_region(vpu, WMFW_VPU_DM);
	if (WARN_ON(!mem))
		return -EINVAL;

	ret = regmap_raw_read(vpu->regmap, mem->base, &vpu_id, sizeof(vpu_id));
	if (ret != 0) {
		adsp_err(vpu, "Failed to read algorithm info: %d\n", ret);
		return ret;
	}

	block_rev = be32_to_cpu(vpu_id.fw.block_rev) >> 16;
	switch (block_rev) {
	case 3:
		break;
	default:
		adsp_err(vpu, "Unknown firmware ID block version 0x%x\n",
			 block_rev);
		return -EINVAL;
	}

	n_algs = be32_to_cpu(vpu_id.n_algs);
	vpu->fw_id = be32_to_cpu(vpu_id.fw.id);
	vpu->fw_id_version = be32_to_cpu(vpu_id.fw.ver);
	vpu->fw_vendor_id = be32_to_cpu(vpu_id.fw.vendor_id);
	adsp_info(vpu, "Firmware: %x vendor: 0x%x v%d.%d.%d, %zu algorithms\n",
		  vpu->fw_id, vpu->fw_vendor_id,
		  (vpu->fw_id_version & 0xff0000) >> 16,
		  (vpu->fw_id_version & 0xff00) >> 8, vpu->fw_id_version & 0xff,
		  n_algs);

	alg_region = wm_adsp_create_region(vpu, WMFW_VPU_DM, vpu_id.fw.id,
					   vpu_id.dm_base);
	if (IS_ERR(alg_region))
		return PTR_ERR(alg_region);

	pos = sizeof(vpu_id) / sizeof(u32);
	len = (sizeof(*vpu_alg) * n_algs) / sizeof(u32);

	vpu_alg = wm_adsp_read_algs(vpu, n_algs, mem, pos, len);
	if (IS_ERR(vpu_alg))
		return PTR_ERR(vpu_alg);

	for (i = 0; i < n_algs; i++) {
		adsp_info(vpu, "%d: ID %x v%d.%d.%d DM@%x\n", i,
			  be32_to_cpu(vpu_alg[i].alg.id),
			  (be32_to_cpu(vpu_alg[i].alg.ver) & 0xff0000) >> 16,
			  (be32_to_cpu(vpu_alg[i].alg.ver) & 0xff00) >> 8,
			  be32_to_cpu(vpu_alg[i].alg.ver) & 0xff,
			  be32_to_cpu(vpu_alg[i].dm_base));

		alg_region = wm_adsp_create_region(vpu, WMFW_VPU_DM,
						   vpu_alg[i].alg.id,
						   vpu_alg[i].dm_base);
		if (IS_ERR(alg_region)) {
			ret = PTR_ERR(alg_region);
			goto out;
		}
	}

out:
	kfree(vpu_alg);
	return ret;
}
EXPORT_SYMBOL_GPL(wm_vpu_setup_algs);

static int wm_adsp_load_coeff(struct wm_adsp *dsp)
{
	LIST_HEAD(buf_list);
	struct regmap *regmap = dsp->regmap;
	struct wmfw_coeff_hdr *hdr;
	struct wmfw_coeff_item *blk;
	const struct firmware *firmware;
	const struct wm_adsp_region *mem;
	struct wm_adsp_alg_region *alg_region;
	const char *region_name;
	int ret, pos, blocks, type, offset, reg;
	char *file;
	unsigned int burst_multiple;

	if (dsp->firmwares[dsp->fw].binfile &&
	    !(strcmp(dsp->firmwares[dsp->fw].binfile, "None")))
		return 0;

	file = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (file == NULL)
		return -ENOMEM;

	if (dsp->firmwares[dsp->fw].fullname && dsp->firmwares[dsp->fw].binfile)
		snprintf(file, PAGE_SIZE, "%s",
			 dsp->firmwares[dsp->fw].binfile);
	else if (dsp->firmwares[dsp->fw].binfile)
		snprintf(file, PAGE_SIZE, "%s-dsp%d-%s.bin", dsp->part,
			 dsp->num, dsp->firmwares[dsp->fw].binfile);
	else
#ifdef CONFIG_AUDIO_SMARTPA_STEREO
		if (dsp->chip_revid == 0xB2) {
		//for B2 chip
		if (dsp->component->name_prefix)
			snprintf(file, PAGE_SIZE, "%s-dsp%d-%s-%s-revb2.bin",
				 dsp->part, dsp->num,
				 dsp->firmwares[dsp->fw].file,
				 dsp->component->name_prefix);
		else
			snprintf(file, PAGE_SIZE, "%s-dsp%d-%s-revb2.bin",
				 dsp->part, dsp->num,
				 dsp->firmwares[dsp->fw].file);
	} else {
		//for B0 chip
		if (dsp->component->name_prefix)
			snprintf(file, PAGE_SIZE, "%s-dsp%d-%s-%s.bin",
				 dsp->part, dsp->num,
				 dsp->firmwares[dsp->fw].file,
				 dsp->component->name_prefix);
		else
			snprintf(file, PAGE_SIZE, "%s-dsp%d-%s.bin", dsp->part,
				 dsp->num, dsp->firmwares[dsp->fw].file);
	}
#else
		snprintf(file, PAGE_SIZE, "%s-dsp%d-%s.bin", dsp->part,
			 dsp->num, dsp->firmwares[dsp->fw].file);
#endif

	file[PAGE_SIZE - 1] = '\0';

	ret = request_firmware(&firmware, file, dsp->dev);
	if (ret != 0) {
		adsp_warn(dsp, "Failed to request '%s'\n", file);
		ret = 0;
		goto out;
	}
	ret = -EINVAL;

	if (sizeof(*hdr) >= firmware->size) {
		adsp_err(dsp, "%s: file too short, %zu bytes\n", file,
			 firmware->size);
		goto out_fw;
	}

	hdr = (void *)&firmware->data[0];
	if (memcmp(hdr->magic, "WMDR", 4) != 0) {
		adsp_err(dsp, "%s: invalid magic\n", file);
		goto out_fw;
	}

	switch (be32_to_cpu(hdr->rev) & 0xff) {
	case 1:
		break;
	default:
		adsp_err(dsp, "%s: Unsupported coefficient file format %d\n",
			 file, be32_to_cpu(hdr->rev) & 0xff);
		ret = -EINVAL;
		goto out_fw;
	}

	adsp_dbg(dsp, "%s: v%d.%d.%d\n", file,
		 (le32_to_cpu(hdr->ver) >> 16) & 0xff,
		 (le32_to_cpu(hdr->ver) >> 8) & 0xff,
		 le32_to_cpu(hdr->ver) & 0xff);

	pos = le32_to_cpu(hdr->len);

	blocks = 0;
	while (pos < firmware->size && sizeof(*blk) < firmware->size - pos) {
		blk = (void *)(&firmware->data[pos]);

		type = le16_to_cpu(blk->type);
		offset = le16_to_cpu(blk->offset);

		adsp_dbg(dsp, "%s.%d: %x v%d.%d.%d\n", file, blocks,
			 le32_to_cpu(blk->id),
			 (le32_to_cpu(blk->ver) >> 16) & 0xff,
			 (le32_to_cpu(blk->ver) >> 8) & 0xff,
			 le32_to_cpu(blk->ver) & 0xff);
		adsp_dbg(dsp, "%s.%d: %d bytes at 0x%x in %x\n", file, blocks,
			 le32_to_cpu(blk->len), offset, type);

		reg = 0;
		burst_multiple = 4;
		region_name = "Unknown";
		switch (type) {
		case (WMFW_NAME_TEXT << 8):
		case (WMFW_INFO_TEXT << 8):
			break;
		case (WMFW_ABSOLUTE << 8):
			/*
			 * Old files may use this for global
			 * coefficients.
			 */
			if (le32_to_cpu(blk->id) == dsp->fw_id && offset == 0) {
				region_name = "global coefficients";
				mem = wm_adsp_find_region(dsp, type);
				if (!mem) {
					adsp_err(dsp, "No ZM\n");
					break;
				}
				reg = wm_adsp_region_to_reg(dsp, mem, 0);

			} else {
				region_name = "register";
				reg = offset;
			}
			break;
		case WMFW_HALO_PM_PACKED:
			burst_multiple += 8; /* plus the 8 below yields 20 */
			/* fall through */
		case WMFW_HALO_XM_PACKED:
		case WMFW_HALO_YM_PACKED:
			burst_multiple += 8; /* yields 12 */
			/* fall through */
		case WMFW_ADSP1_DM:
		case WMFW_ADSP1_ZM:
		case WMFW_ADSP2_XM:
		case WMFW_ADSP2_YM:
			adsp_dbg(dsp, "%s.%d: %d bytes in %x for %x\n", file,
				 blocks, le32_to_cpu(blk->len), type,
				 le32_to_cpu(blk->id));

			mem = wm_adsp_find_region(dsp, type);
			if (!mem) {
				adsp_err(dsp, "No base for region %x\n", type);
				break;
			}

			alg_region = wm_adsp_find_alg_region(
				dsp, type, le32_to_cpu(blk->id));
			if (alg_region) {
				reg = alg_region->base;
				reg = wm_adsp_region_to_reg(dsp, mem, reg);
				reg += offset;
			} else {
				adsp_err(dsp, "No %x for algorithm %x\n", type,
					 le32_to_cpu(blk->id));
			}
			break;

		default:
			adsp_err(dsp, "%s.%d: Unknown region type %x at %d\n",
				 file, blocks, type, pos);
			break;
		}

		if (reg) {
			if (le32_to_cpu(blk->len) >
			    firmware->size - pos - sizeof(*blk)) {
				adsp_err(
					dsp,
					"%s.%d: %s region len %d bytes exceeds file length %zu\n",
					file, blocks, region_name,
					le32_to_cpu(blk->len), firmware->size);
				ret = -EINVAL;
				goto out_fw;
			}

			adsp_dbg(dsp, "%s.%d: Writing %d bytes at %x\n", file,
				 blocks, le32_to_cpu(blk->len), reg);
			ret = wm_adsp_write_blocks(dsp, blk->data,
						   le32_to_cpu(blk->len), reg,
						   &buf_list, burst_multiple);
			if (ret != 0) {
				adsp_err(
					dsp,
					"%s.%d: Failed to write to %x in %s: %d\n",
					file, blocks, reg, region_name, ret);
			}
		}

		pos += (le32_to_cpu(blk->len) + sizeof(*blk) + 3) & ~0x03;
		blocks++;
	}

	ret = regmap_async_complete(regmap);
	if (ret != 0)
		adsp_err(dsp, "Failed to complete async write: %d\n", ret);

	if (pos > firmware->size)
		adsp_warn(dsp, "%s.%d: %zu bytes at end of file\n", file,
			  blocks, pos - firmware->size);

	wm_adsp_debugfs_save_binname(dsp, file);

out_fw:
	regmap_async_complete(regmap);
	release_firmware(firmware);
	wm_adsp_buf_free(&buf_list);
out:
	kfree(file);
	return ret;
}
static int wm_adsp_create_name(struct wm_adsp *dsp)
{
	char *p;

	if (!dsp->name) {
		dsp->name =
			devm_kasprintf(dsp->dev, GFP_KERNEL, "DSP%d", dsp->num);
		if (!dsp->name)
			return -ENOMEM;
	}

	if (!dsp->fwf_name) {
		p = devm_kstrdup(dsp->dev, dsp->name, GFP_KERNEL);
		if (!p)
			return -ENOMEM;

		dsp->fwf_name = p;
		for (; *p != 0; ++p)
			*p = tolower(*p);
	}

	return 0;
}

int wm_adsp1_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		   int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &dsps[w->shift];
	struct wm_coeff_ctl *ctl;
	int ret;
	unsigned int val;

	dsp->component = component;

	mutex_lock(&dsp->pwr_lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_30,
				   ADSP1_SYS_ENA, ADSP1_SYS_ENA);

		/*
		 * For simplicity set the DSP clock rate to be the
		 * SYSCLK rate rather than making it configurable.
		 */
		if (dsp->sysclk_reg) {
			ret = regmap_read(dsp->regmap, dsp->sysclk_reg, &val);
			if (ret != 0) {
				adsp_err(dsp,
					 "Failed to read SYSCLK state: %d\n",
					 ret);
				goto err_mutex;
			}

			val = (val & dsp->sysclk_mask) >> dsp->sysclk_shift;

			ret = regmap_update_bits(dsp->regmap,
						 dsp->base + ADSP1_CONTROL_31,
						 ADSP1_CLK_SEL_MASK, val);
			if (ret != 0) {
				adsp_err(dsp, "Failed to set clock rate: %d\n",
					 ret);
				goto err_mutex;
			}
		}

		ret = wm_adsp_load(dsp);
		if (ret != 0)
			goto err_ena;

		ret = wm_adsp1_setup_algs(dsp);
		if (ret != 0)
			goto err_ena;

		ret = wm_adsp_load_coeff(dsp);
		if (ret != 0)
			goto err_ena;

		/* Initialize caches for enabled and unset controls */
		ret = wm_coeff_init_control_caches(dsp);
		if (ret != 0)
			goto err_ena;

		/* Sync set controls */
		ret = wm_coeff_sync_controls(dsp);
		if (ret != 0)
			goto err_ena;

		dsp->booted = true;

		/* Start the core running */
		regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_30,
				   ADSP1_CORE_ENA | ADSP1_START,
				   ADSP1_CORE_ENA | ADSP1_START);

		dsp->running = true;
		break;

	case SND_SOC_DAPM_PRE_PMD:
		dsp->running = false;
		dsp->booted = false;

		/* Halt the core */
		regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_30,
				   ADSP1_CORE_ENA | ADSP1_START, 0);

		regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_19,
				   ADSP1_WDMA_BUFFER_LENGTH_MASK, 0);

		regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_30,
				   ADSP1_SYS_ENA, 0);

		list_for_each_entry (ctl, &dsp->ctl_list, list)
			ctl->enabled = 0;

		wm_adsp_free_alg_regions(dsp);
		break;

	default:
		break;
	}

	mutex_unlock(&dsp->pwr_lock);

	return 0;

err_ena:
	regmap_update_bits(dsp->regmap, dsp->base + ADSP1_CONTROL_30,
			   ADSP1_SYS_ENA, 0);
err_mutex:
	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp1_event);

static int wm_adsp2_ena(struct wm_adsp *dsp)
{
	unsigned int val;
	int ret, count;

	switch (dsp->rev) {
	case 0:
		ret = regmap_update_bits_async(dsp->regmap,
					       dsp->base + ADSP2_CONTROL,
					       ADSP2_SYS_ENA, ADSP2_SYS_ENA);
		if (ret != 0)
			return ret;
		break;
	default:
		break;
	}

	/* Wait for the RAM to start, should be near instantaneous */
	for (count = 0; count < 10; ++count) {
		ret = regmap_read(dsp->regmap, dsp->base + ADSP2_STATUS1, &val);
		if (ret != 0)
			return ret;

		if (val & ADSP2_RAM_RDY)
			break;

		usleep_range(250, 500);
	}

	if (!(val & ADSP2_RAM_RDY)) {
		adsp_err(dsp, "Failed to start DSP RAM\n");
		return -EBUSY;
	}

	adsp_dbg(dsp, "RAM ready after %d polls\n", count);

	return 0;
}

static void wm_adsp2_boot_work(struct work_struct *work)
{
	struct wm_adsp *dsp = container_of(work, struct wm_adsp, boot_work);
	int ret;

	mutex_lock(&dsp->pwr_lock);

	ret = regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
				 ADSP2_MEM_ENA, ADSP2_MEM_ENA);
	if (ret != 0)
		goto err_mutex;

	ret = wm_adsp2_ena(dsp);
	if (ret != 0)
		goto err_mem;

	ret = wm_adsp_load(dsp);
	if (ret != 0)
		goto err_ena;

	ret = wm_adsp2_setup_algs(dsp);
	if (ret != 0)
		goto err_ena;

	ret = wm_adsp_load_coeff(dsp);
	if (ret != 0)
		goto err_ena;

	/* Initialize caches for enabled and unset controls */
	ret = wm_coeff_init_control_caches(dsp);
	if (ret != 0)
		goto err_ena;

	switch (dsp->rev) {
	case 0:
		/* Turn DSP back off until we are ready to run */
		ret = regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
					 ADSP2_SYS_ENA, 0);
		if (ret != 0)
			goto err_ena;
		break;
	default:
		break;
	}

	dsp->booted = true;

	mutex_unlock(&dsp->pwr_lock);

	return;

err_ena:
	regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
			   ADSP2_SYS_ENA | ADSP2_CORE_ENA | ADSP2_START, 0);
err_mem:
	regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
			   ADSP2_MEM_ENA, 0);
err_mutex:
	mutex_unlock(&dsp->pwr_lock);
}

static int wm_halo_set_rate_block(struct wm_adsp *dsp, unsigned int rate_base,
				  unsigned int n_rates, const u8 *rate_cache)
{
	unsigned int addr = dsp->base + rate_base, val;
	int ret, i;

	mutex_lock(dsp->rate_lock);

	for (i = 0; i < n_rates; ++i) {
		val = rate_cache[i] << HALO_DSP_RATE_SHIFT;

		ret = regmap_update_bits(dsp->regmap, addr + (i * 8),
					 HALO_DSP_RATE_MASK, val);
		if (ret) {
			adsp_err(dsp, "Failed to set rate: %d\n", ret);
			mutex_unlock(dsp->rate_lock);
			return ret;
		}

		adsp_dbg(dsp, "Set rate %d to 0x%x\n", i, val);
	}

	udelay(300);

	mutex_unlock(dsp->rate_lock);

	return 0;
}

static int wm_halo_clear_stream_arb(struct wm_adsp *dsp)
{
	struct regmap *regmap = dsp->regmap;
	unsigned int dspbase = dsp->base, reg, begin, end;
	u32 values[3] = { 0, 0, 0 };
	int ret;

	/* disable stream arbiter masters */
	for (reg = dspbase + HALO_STREAM_ARB_MSTR0_CONFIG_0;
	     reg <= dspbase + HALO_STREAM_ARB_MSTR5_CONFIG_0; reg += 0x10) {
		ret = regmap_update_bits(regmap, reg,
					 HALO_STREAM_ARB_MSTR_EN_MASK, 0);
		if (ret)
			goto error;
	}

	/* clear stream arbiter masters */
	for (reg = dspbase + HALO_STREAM_ARB_MSTR0_CONFIG_0;
	     reg <= dspbase + HALO_STREAM_ARB_MSTR5_CONFIG_0; reg += 0x10) {
		ret = regmap_bulk_write(regmap, reg, values, 3);
		if (ret)
			goto error;
	}

	/* clear stream arbiter channel configs */
	begin = dspbase + HALO_STREAM_ARB_TX1_CONFIG_0;
	end = begin + dsp->n_tx_channels * 0x8;
	for (reg = begin; reg < end; reg += 0x8) {
		ret = regmap_write(regmap, reg,
				   HALO_STREAM_ARB_MSTR_SEL_DEFAULT);
		if (ret)
			goto error;
	}
	begin = dspbase + HALO_STREAM_ARB_RX1_CONFIG_0;
	end = begin + dsp->n_rx_channels * 0x8;
	for (reg = begin; reg < end; reg += 0x8) {
		ret = regmap_write(regmap, reg,
				   HALO_STREAM_ARB_MSTR_SEL_DEFAULT);
		if (ret)
			goto error;
	}

	/* clear stream arbiter interrupt registers */
	values[0] = HALO_STREAM_ARB_MSTR_SEL_DEFAULT;
	for (reg = dspbase + HALO_STREAM_ARB_IRQ0_CONFIG_0;
	     reg <= dspbase + HALO_STREAM_ARB_IRQ7_CONFIG_1; reg += 0x10) {
		ret = regmap_bulk_write(regmap, reg, values, 2);
		if (ret)
			goto error;
	}

	regmap_write(regmap, dspbase + HALO_INTP_CTL_IRQ_FLUSH, 0x00FFFFFF);

	return 0;

error:
	adsp_err(dsp,
		 "Error while clearing stream arbiter config (reg 0x%x): %d\n",
		 reg, ret);
	return ret;
}

/*
 * Configure the HALO MPU with the fixed 23-entry sequence used by the
 * stock driver (wm_halo_event event 2 in audio_cirrus_wm_adsp.ko,
 * recovered by disassembly): unlock HALO_MPU_LOCK_CONFIG with
 * 0x5555/0xaaaa, write XMEM/YMEM access of every bank with 0xffffffff,
 * WINDOW/XREG/YREG access with lock_cfg, then lock with 0.  In the
 * stock image the delay_us word of the 0xffffffff entries is also
 * 0xffffffff (the stock multi-write path ignores it); we set delay 0
 * explicitly so the sequence is also safe on the per-register path.
 * lock_cfg follows the old dynamic implementation:
 * (dsp->unlock_all) ? 0xffffffff : 0.
 */
static int wm_halo_configure_mpu(struct wm_adsp *dsp)
{
	struct regmap *regmap = dsp->regmap;
	unsigned int base = dsp->base;
	unsigned int lock_cfg = (dsp->unlock_all) ? 0xFFFFFFFF : 0;
	struct reg_sequence regs[] = {
		{ base + HALO_MPU_LOCK_CONFIG, HALO_MPU_UNLOCK_CODE_0, 0 },
		{ base + HALO_MPU_LOCK_CONFIG, HALO_MPU_UNLOCK_CODE_1, 0 },
		{ base + HALO_MPU_XMEM_ACCESS_0, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_YMEM_ACCESS_0, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_WINDOW_ACCESS_0, lock_cfg, 0 },
		{ base + HALO_MPU_XREG_ACCESS_0, lock_cfg, 0 },
		{ base + HALO_MPU_YREG_ACCESS_0, lock_cfg, 0 },
		{ base + HALO_MPU_XMEM_ACCESS_1, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_YMEM_ACCESS_1, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_WINDOW_ACCESS_1, lock_cfg, 0 },
		{ base + HALO_MPU_XREG_ACCESS_1, lock_cfg, 0 },
		{ base + HALO_MPU_YREG_ACCESS_1, lock_cfg, 0 },
		{ base + HALO_MPU_XMEM_ACCESS_2, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_YMEM_ACCESS_2, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_WINDOW_ACCESS_2, lock_cfg, 0 },
		{ base + HALO_MPU_XREG_ACCESS_2, lock_cfg, 0 },
		{ base + HALO_MPU_YREG_ACCESS_2, lock_cfg, 0 },
		{ base + HALO_MPU_XMEM_ACCESS_3, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_YMEM_ACCESS_3, 0xFFFFFFFF, 0 },
		{ base + HALO_MPU_WINDOW_ACCESS_3, lock_cfg, 0 },
		{ base + HALO_MPU_XREG_ACCESS_3, lock_cfg, 0 },
		{ base + HALO_MPU_YREG_ACCESS_3, lock_cfg, 0 },
		{ base + HALO_MPU_LOCK_CONFIG, 0, 0 },
	};
	int ret;

	ret = regmap_multi_reg_write(regmap, regs, ARRAY_SIZE(regs));
	if (ret)
		adsp_err(dsp, "Error configuring MPU: %d\n", ret);

	return ret;
}

static void wm_halo_boot_work(struct work_struct *work)
{
	struct wm_adsp *dsp = container_of(work, struct wm_adsp, boot_work);
	int ret;

	mutex_lock(&dsp->pwr_lock);

	ret = wm_adsp_load(dsp);
	if (ret != 0)
		goto err;

	switch (dsp->fw_ver) {
	case 1:
	case 2:
		ret = wm_adsp2_setup_algs(dsp);
		if (ret != 0)
			goto err;
		break;
	default:
		ret = wm_halo_setup_algs(dsp);
		if (ret != 0)
			goto err;
		break;
	}

	ret = wm_adsp_load_coeff(dsp);
	if (ret != 0)
		goto err;

	/* Initialize caches for enabled and unset controls */
	ret = wm_coeff_init_control_caches(dsp);
	if (ret != 0)
		goto err;

	dsp->booted = true;
	wm_adsp_diag_cspl(dsp, "N1_fw_loaded");

err:
	mutex_unlock(&dsp->pwr_lock);
}

static void wm_vpu_boot_work(struct work_struct *work)
{
	struct wm_adsp *vpu = container_of(work, struct wm_adsp, boot_work);
	int ret;

	mutex_lock(&vpu->pwr_lock);

	ret = wm_adsp_load(vpu);
	if (ret != 0)
		goto err;

	switch (vpu->fw_ver) {
	case 3:
		ret = wm_vpu_setup_algs(vpu);
		if (ret != 0)
			goto err;
		break;
	default:
		goto err;
	}

	/* Initialize caches for enabled and unset controls */
	ret = wm_coeff_init_control_caches(vpu);
	if (ret != 0)
		goto err;

	/* Sync set controls */
	ret = wm_coeff_sync_controls(vpu);
	if (ret != 0)
		goto err;

	vpu->booted = true;

err:
	mutex_unlock(&vpu->pwr_lock);
}

static void wm_adsp2_set_dspclk(struct wm_adsp *dsp, unsigned int freq)
{
	int ret;

	switch (dsp->rev) {
	case 0:
		ret = regmap_update_bits_async(dsp->regmap,
					       dsp->base + ADSP2_CLOCKING,
					       ADSP2_CLK_SEL_MASK,
					       freq << ADSP2_CLK_SEL_SHIFT);
		if (ret) {
			adsp_err(dsp, "Failed to set clock rate: %d\n", ret);
			return;
		}
		break;
	default:
		/* clock is handled by parent codec driver */
		break;
	}
}
EXPORT_SYMBOL_GPL(wm_adsp2_set_dspclk);

int wm_adsp2_preloader_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct wm_adsp *dsp = &dsps[mc->shift - 1];

	ucontrol->value.integer.value[0] = dsp->preloaded;

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_preloader_get);

int wm_adsp2_preloader_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_kcontrol_component(kcontrol);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_get_dapm(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct wm_adsp *dsp = &dsps[mc->shift - 1];
	char preload[32];

	snprintf(preload, ARRAY_SIZE(preload), "%s Preload", dsp->name);

	dsp->preloaded = ucontrol->value.integer.value[0];

	if (ucontrol->value.integer.value[0])
		snd_soc_component_force_enable_pin(component, preload);
	else
		snd_soc_component_disable_pin(component, preload);

	snd_soc_dapm_sync(dapm);

	//flush_work(&dsp->boot_work);

	if (dsp->virt2_read)
		dev_info(dsp->dev, "DSPINITDIAG preload ctl=%s val=%ld ret=0\n",
			 kcontrol->id.name, ucontrol->value.integer.value[0]);
	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_preloader_put);

static void wm_adsp_stop_watchdog(struct wm_adsp *dsp)
{
	switch (dsp->rev) {
	case 0:
	case 1:
		return;
	default:
		regmap_update_bits(dsp->regmap, dsp->base + ADSP2_WATCHDOG,
				   ADSP2_WDT_ENA_MASK, 0);
	}
}

int wm_adsp2_early_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event,
			 unsigned int freq)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);

	struct wm_adsp *dsp = &dsps[w->shift];
	struct wm_coeff_ctl *ctl;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		wm_adsp2_set_dspclk(dsp, freq);
		queue_work(system_unbound_wq, &dsp->boot_work);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		mutex_lock(&dsp->pwr_lock);

		wm_adsp_debugfs_clear(dsp);

		dsp->fw_id = 0;
		dsp->fw_id_version = 0;

		dsp->booted = false;

		regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
				   ADSP2_MEM_ENA, 0);

		list_for_each_entry (ctl, &dsp->ctl_list, list)
			ctl->enabled = 0;

		wm_adsp_free_alg_regions(dsp);

		mutex_unlock(&dsp->pwr_lock);

		adsp_dbg(dsp, "Shutdown complete\n");
		break;
	default:
		break;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_early_event);

int wm_halo_early_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &dsps[w->shift];
	struct wm_coeff_ctl *ctl;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		queue_work(system_unbound_wq, &dsp->boot_work);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		mutex_lock(&dsp->pwr_lock);

		wm_adsp_debugfs_clear(dsp);

		dsp->fw_id = 0;
		dsp->fw_id_version = 0;

		dsp->booted = false;

		list_for_each_entry (ctl, &dsp->ctl_list, list)
			ctl->enabled = 0;

		wm_adsp_free_alg_regions(dsp);

		mutex_unlock(&dsp->pwr_lock);

		adsp_dbg(dsp, "Shutdown complete\n");
		break;
	default:
		break;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(wm_halo_early_event);

void wm_adsp_queue_boot_work(struct wm_adsp *dsp)
{
	queue_work(system_unbound_wq, &dsp->boot_work);
}
EXPORT_SYMBOL_GPL(wm_adsp_queue_boot_work);

int wm_adsp2_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		   int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &dsps[w->shift];
	int ret;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		flush_work(&dsp->boot_work);

		mutex_lock(&dsp->pwr_lock);

		if (!dsp->booted) {
			ret = -EIO;
			goto err;
		}

		ret = wm_adsp2_ena(dsp);
		if (ret != 0)
			goto err;

		/* Sync set controls */
		ret = wm_coeff_sync_controls(dsp);
		if (ret != 0)
			goto err;

		wm_adsp2_lock(dsp, dsp->lock_regions);

		ret = regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
					 ADSP2_CORE_ENA | ADSP2_START,
					 ADSP2_CORE_ENA | ADSP2_START);
		if (ret != 0)
			goto err;

		if (dsp->firmwares[dsp->fw].num_caps != 0) {
			ret = wm_adsp_buffer_init(dsp);
			if (ret < 0)
				goto err;
		}

		dsp->running = true;

		mutex_unlock(&dsp->pwr_lock);

		break;

	case SND_SOC_DAPM_PRE_PMD:
		/* Tell the firmware to cleanup */
		wm_adsp_signal_event_controls(dsp, WM_ADSP_FW_EVENT_SHUTDOWN);

		wm_adsp_stop_watchdog(dsp);

		/* Log firmware state, it can be useful for analysis */
		switch (dsp->rev) {
		case 0:
			wm_adsp2_show_fw_status(dsp);
			break;
		default:
			wm_adsp2v2_show_fw_status(dsp);
			break;
		}

		mutex_lock(&dsp->pwr_lock);

		dsp->running = false;

		regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
				   ADSP2_CORE_ENA | ADSP2_START, 0);

		/* Make sure DMAs are quiesced */
		switch (dsp->rev) {
		case 0:
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2_RDMA_CONFIG_1, 0);
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2_WDMA_CONFIG_1, 0);
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2_WDMA_CONFIG_2, 0);

			regmap_update_bits(dsp->regmap,
					   dsp->base + ADSP2_CONTROL,
					   ADSP2_SYS_ENA, 0);
			break;
		default:
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2_RDMA_CONFIG_1, 0);
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2_WDMA_CONFIG_1, 0);
			regmap_write(dsp->regmap,
				     dsp->base + ADSP2V2_WDMA_CONFIG_2, 0);
			break;
		}

		if (dsp->firmwares[dsp->fw].num_caps != 0)
			wm_adsp_buffer_free(dsp);

		mutex_unlock(&dsp->pwr_lock);

		adsp_dbg(dsp, "Execution stopped\n");
		break;

	default:
		break;
	}

	return 0;
err:
	regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
			   ADSP2_SYS_ENA | ADSP2_CORE_ENA | ADSP2_START, 0);
	mutex_unlock(&dsp->pwr_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp2_event);

int wm_halo_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol,
		  int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &dsps[w->shift];
	int ret;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		flush_work(&dsp->boot_work);

		mutex_lock(&dsp->pwr_lock);

		if (!dsp->booted) {
			ret = -EIO;
			goto err;
		}

		/*
		 * Release the HALO core from reset (stock wm_halo_event
		 * event 2).  This must happen after boot_work has loaded
		 * the firmware and before controls are synced / the MPU
		 * is configured / HALO_CORE_EN is set; on failure the err
		 * path below clears HALO_CORE_EN again.
		 */
		ret = regmap_update_bits(dsp->regmap,
					 dsp->base + HALO_CCM_CORE_CONTROL,
					 HALO_CORE_RESET, HALO_CORE_RESET);
		if (ret != 0) {
			adsp_err(dsp, "Error while resetting core: %d\n", ret);
			goto err;
		}

		wm_halo_apply_calibration(w);

		/* Sync set controls */
		ret = wm_coeff_sync_controls(dsp);
		if (ret != 0)
			goto err;
		wm_adsp_diag_cspl(dsp, "N2_coeff_synced");

		//wm_halo_apply_calibration(w);

		wm_adsp_diag_cspl(dsp, "N3_rate_pre");
		if (dsp->rate_prewrite) {
			adsp_dbg(dsp, "Setting RX rates.\n");
			ret = wm_halo_set_rate_block(dsp, HALO_SAMPLE_RATE_RX1,
				dsp->n_rx_channels,
				dsp->rx_rate_cache);
			if (ret) {
				adsp_err(dsp, "Failed to set RX rates.\n");
				goto err;
			}
			adsp_dbg(dsp, "Setting TX rates.\n");
			ret = wm_halo_set_rate_block(dsp, HALO_SAMPLE_RATE_TX1,
				dsp->n_tx_channels,
				dsp->tx_rate_cache);
			if (ret) {
				adsp_err(dsp, "Failed to set TX rates.\n");
				goto err;
			}
		} else {
			adsp_info(dsp,
				"HALO rate prewrite skipped (rate_prewrite=0, rx0=0x%x tx0=0x%x, n_rx=%u n_tx=%u)\n",
				dsp->rx_rate_cache ? dsp->rx_rate_cache[0] : 0,
				dsp->tx_rate_cache ? dsp->tx_rate_cache[0] : 0,
				dsp->n_rx_channels, dsp->n_tx_channels);
		}

		wm_adsp_diag_cspl(dsp, "N4_rate_after");
		{
			unsigned int rx1 = 0, tx1 = 0;
			int rx_ret, tx_ret;

			regcache_cache_bypass(dsp->regmap, true);
			rx_ret = regmap_read(dsp->regmap,
				dsp->base + HALO_SAMPLE_RATE_RX1, &rx1);
			tx_ret = regmap_read(dsp->regmap,
				dsp->base + HALO_SAMPLE_RATE_TX1, &tx1);
			regcache_cache_bypass(dsp->regmap, false);
			adsp_info(dsp,
				"CSPLDIAG node=N4_rate_bypass rate_prewrite=%d rx1=0x%x(%d) tx1=0x%x(%d)\n",
				dsp->rate_prewrite ? 1 : 0, rx1, rx_ret, tx1, tx_ret);
		}
		ret = wm_halo_clear_stream_arb(dsp);
		if (ret != 0)
			goto err;

		/* disable NMI */
		ret = regmap_write(dsp->regmap,
				   dsp->base + HALO_INTP_CTL_NMI_CONTROL, 0);
		if (ret != 0) {
			adsp_err(dsp, "Error while disabling NMI: %d\n", ret);
			goto err;
		}

		ret = wm_halo_configure_mpu(dsp);
		if (ret != 0)
			goto err;

		wm_adsp_diag_cspl(dsp, "N5_core_en_pre");
		/* R4.8: when virt2_read is on, log the actual
		 * PLL_CLK_CTRL hardware state (cache bypass -- the
		 * register is non-volatile) immediately before the
		 * HALO_CORE_EN write of this power-up, so
		 * preload/cold-start experiments can see bit16 as
		 * the firmware core starts, not just the software
		 * pll_force variable.  Zero extra bus reads when
		 * virt2_read is off. */
		if (dsp->virt2_read) {
			unsigned int pll_ctrl = 0;
			int pll_ret;

			regcache_cache_bypass(dsp->regmap, true);
			pll_ret = regmap_read(dsp->regmap,
					      CS35L41_PLL_CLK_CTRL, &pll_ctrl);
			regcache_cache_bypass(dsp->regmap, false);
			adsp_info(dsp,
				"CSPLDIAG node=N5_pll_pre pll_clk_ctrl=0x%x bit16=%d(%d)\n",
				pll_ctrl,
				(pll_ctrl & CS35L41_PLL_FORCE_EN_MASK) ? 1 : 0,
				pll_ret);
		}
		/* R4.10-P1: pre-CORE_EN event anchor, immediately
		 * before the CORE_EN write (pwr_lock held, as the
		 * N5 diag reads above).  Record-only; the actual
		 * timestamp is stored and flushed at window end. */
		wm_adsp_state_poll_capture(dsp, "pre_core_en");
		ret = regmap_update_bits(dsp->regmap,
					 dsp->base + HALO_CCM_CORE_CONTROL,
					 HALO_CORE_EN, HALO_CORE_EN);
		if (ret != 0)
			goto err;

		/* R4.12-P5: CORE_EN sequence rank (1-based across
		 * all amps/cycles this boot).  The counter lives
		 * here because this write is the CORE_EN point and
		 * wm_adsp is a separate module from cs35l41.c; the
		 * rank is carried to the CSPLRT/CSPLSNAP headers via
		 * the dsp field.  Unconditional (also advances while
		 * state_poll is off) so ranks stay comparable. */
		dsp->state_poll_core_en_seq =
			(unsigned long long)atomic_inc_return(
				&wm_adsp_state_poll_core_en_counter);

		if (dsp->state_poll) {
			dsp->state_poll_core_en_ts = ktime_get();
			adsp_info(dsp, "CSPLPOLL core_en_ts_ms=%lld\n",
				  (long long)ktime_to_ms(
					  dsp->state_poll_core_en_ts));
		}
		/* R4.10-P1: post-CORE_EN event anchor, immediately
		 * after the CORE_EN write/timestamp and before any
		 * further load-path work (buffer init, a future HALO
		 * ready-wait inserted after this point, RESUME).  A
		 * later-inserted wait therefore appears as the gap
		 * between this sample and pre_resume, anchored to
		 * the actual events rather than to load_ev entry. */
		wm_adsp_state_poll_capture(dsp, "post_core_en");

		if (dsp->firmwares[dsp->fw].num_caps != 0) {
			ret = wm_adsp_buffer_init(dsp);
			if (ret < 0)
				goto err;
		}

		dsp->running = true;
		adsp_info(dsp, "HALO core started (fw=%d, running=1)\n",
			  dsp->fw);
		wm_adsp_diag_cspl(dsp, "N6_core_started");
		{
			unsigned int ccm = 0;
			int ccm_ret;

			ccm_ret = regmap_read(dsp->regmap,
				dsp->base + HALO_CCM_CORE_CONTROL, &ccm);
			adsp_info(dsp,
				"CSPLDIAG node=N6_core_en ccm=0x%x(%d)\n",
				ccm, ccm_ret);
		}

		mutex_unlock(&dsp->pwr_lock);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/* R4.6: stop any in-flight state poll before the core
		 * stop below (prints the cancelled summary if it took
		 * samples); no-op when state_poll never ran. */
		wm_adsp_state_poll_cancel(dsp);
		/*
		 * Stock wm_halo_event event 4 first walks enabled acked
		 * controls and sends them event 1.  The shipped
		 * spk-prot/spk-diag wmfw files contain no 0x1000/0x1001
		 * controls (all 56 are bytes type), so this is normally
		 * a no-op safety net; keep it for firmware variants.
		 */
		{
			struct wm_coeff_ctl *ctl;
			int r;

			list_for_each_entry(ctl, &dsp->ctl_list, list) {
				if (ctl->type != WMFW_CTL_TYPE_ACKED)
					continue;
				if (!ctl->enabled)
					continue;
				r = wm_coeff_write_acked_control(ctl, 1);
				if (r)
					adsp_warn(dsp,
						  "Failed to send 0x%x event to alg 0x%x (%d)\n",
						  1, ctl->alg_region.alg, r);
			}
		}
		/* Tell the firmware to cleanup */
		wm_adsp_signal_event_controls(dsp, WM_ADSP_FW_EVENT_SHUTDOWN);
		/* manually stop dsp watch-dog */
		regmap_update_bits(dsp->regmap, dsp->base + HALO_WDT_CONTROL,
				   HALO_WDT_EN_MASK, 0);

		/* Log firmware state, it can be useful for analysis */
		wm_halo_show_fw_status(dsp);

		mutex_lock(&dsp->pwr_lock);

		dsp->running = false;

		regmap_update_bits(dsp->regmap,
				   dsp->base + HALO_CCM_CORE_CONTROL,
				   HALO_CORE_EN, 0);

		wm_halo_clear_stream_arb(dsp);

		if (dsp->firmwares[dsp->fw].num_caps != 0)
			wm_adsp_buffer_free(dsp);

		mutex_unlock(&dsp->pwr_lock);

		adsp_info(dsp, "Execution stopped\n");
		break;
	default:
		break;
	}

	return 0;
err:
	mutex_unlock(&dsp->pwr_lock);
	regmap_update_bits(dsp->regmap, dsp->base + HALO_CCM_CORE_CONTROL,
			   HALO_CORE_EN, 0);
	return ret;
}
EXPORT_SYMBOL_GPL(wm_halo_event);

static int wm_coeff_k_put(struct snd_kcontrol *kctl,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct soc_bytes_ext *bytes_ext =
		(struct soc_bytes_ext *)kctl->private_value;
	struct wm_coeff_ctl *ctl = bytes_ext_to_ctl(bytes_ext);
	char *p = ucontrol->value.bytes.data;
	int ret = 0;

	if (ctl->flags & WMFW_CTL_FLAG_VOLATILE) {
		ret = 0;
	} else
		memcpy(ctl->cache, p, ctl->len);

	ctl->set = 1;
	ret = wm_coeff_write_control(ctl, p, ctl->len);

	return ret;
}
static int wm_adsp_k_ctl_put(struct wm_adsp *dsp, const char *name, int value)
{
	struct snd_kcontrol *kctl = NULL;
	struct snd_ctl_elem_value ucontrol;
	struct snd_soc_card *card = dsp->component->card;

	kctl = snd_soc_card_get_kcontrol(card, name);
	if (kctl == NULL) {
		adsp_warn(dsp, "%s: %s isn't found\n", __func__, name);
		return -1;
	}

	adsp_dbg(dsp, "%s: %s:0x%x\n", __func__, kctl->id.name, value);
	value = cpu_to_be32(value);
	memcpy((char *)ucontrol.value.bytes.data, (char *)&value,
	       sizeof(value));
	wm_coeff_k_put(kctl, &ucontrol);

	return 0;
}

/*
 * Write speaker calibration values into the running firmware.
 *
 * Firmware selection is by actual firmware name (DT enum text, e.g.
 * "protection"/"calibration", or the static table name), not by the
 * old enum indices 9/10/11 which never match when DT firmware
 * overrides are in use (dsp->fw is then 0/1).  Controls are addressed
 * by subname via wm_adsp_write_ctl(), matching how
 * wm_adsp_create_control() generates the dynamic kcontrols, instead
 * of the hardcoded "RCV DSP1X Protection cd ..." kcontrol names that
 * do not exist on this platform (component prefixes are SPK1..4).
 *
 * Stock evidence (ZUI 15.0.485 audio_cirrus_wm_adsp.ko): the stock
 * kernel has no apply-calibration step at all.  wm_halo_init()
 * initialises no cal fields, wm_halo_boot_work() only reads
 * firmware coefficients into control caches, and wm_halo_event(2)
 * only syncs controls already marked set.  Per-speaker factory
 * calibration is written by the stock HAL
 * (audio_extn_spkr_prot_calib_init) from
 * /mnt/vendor/persist/audio/spk_{1..4}_{cal_r,ambient} directly to
 * the "SPKn DSP1X protection cd CAL_R/CAL_STATUS/CAL_CHECKSUM/
 * CAL_AMBIENT" coeff controls, setting ctl->set and ctl->cache;
 * wm_coeff_sync_controls() below in wm_halo_event() is then the
 * last writer before HALO_CORE_EN on every power-up.
 *
 * The legacy "DSP Set CAL_*" controls in this tree are used by
 * neither the stock HAL nor mixer_paths; they only stage values
 * in dsp->cal_*.  Only fields explicitly written through them
 * (the *_valid flags) are pushed here, and this runs before
 * wm_coeff_sync_controls() so a HAL-written coeff cache still
 * wins.  Pushing seeded defaults (the old 8392/1/8393/30 table,
 * identical for all four amps) overwrote the per-speaker
 * firmware/HAL calibration in DSP memory whenever the HAL had
 * not (yet) set the coeff cache.  DC_OFFSET_HOLD_TIME is likewise
 * left at its firmware default: neither stock kernel nor stock
 * HAL writes it on this platform.  No protection thresholds,
 * gains or boost values are touched here.
 */
static int wm_halo_apply_calibration(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wm_adsp *dsps = snd_soc_component_get_drvdata(component);
	struct wm_adsp *dsp = &dsps[w->shift];
	const char *fw_name = wm_adsp_get_fw_name(dsp);
	__be32 val;
	int ret;

	if (!strcmp(fw_name, "protection") || !strcmp(fw_name, "Protection") ||
	    dsp->fw == WM_ADSP_FW_SPK_PROT) {
		if (!dsp->cal_z_valid && !dsp->cal_status_valid &&
		    !dsp->cal_chksum_valid)
			adsp_dbg(dsp,
				 "No explicit DSP Set calibration; keeping firmware/HAL values\n");

		/* One-time staging: clear each *_valid flag after a
		 * successful push so a staged value is applied once,
		 * not on every power-up; keep it on failure for retry
		 * at the next power-up.
		 */
		if (dsp->cal_z_valid) {
			val = cpu_to_be32(dsp->cal_z);
			ret = wm_adsp_write_ctl(dsp, "CAL_R", &val,
						sizeof(val));
			if (ret)
				adsp_warn(dsp, "CAL_R write failed: %d\n",
					  ret);
			else {
				dsp->cal_z_valid = false;
				dsp->cal_pushed = true;
			}
		}

		if (dsp->cal_status_valid) {
			val = cpu_to_be32(dsp->cal_status);
			ret = wm_adsp_write_ctl(dsp, "CAL_STATUS", &val,
						sizeof(val));
			if (ret)
				adsp_warn(dsp,
					  "CAL_STATUS write failed: %d\n",
					  ret);
			else {
				dsp->cal_status_valid = false;
				dsp->cal_pushed = true;
			}
		}

		if (dsp->cal_chksum_valid) {
			val = cpu_to_be32(dsp->cal_chksum);
			ret = wm_adsp_write_ctl(dsp, "CAL_CHECKSUM", &val,
						sizeof(val));
			if (ret)
				adsp_warn(dsp,
					  "CAL_CHECKSUM write failed: %d\n",
					  ret);
			else {
				dsp->cal_chksum_valid = false;
				dsp->cal_pushed = true;
			}
		}

	} else if (!strcmp(fw_name, "calibration") ||
		   !strcmp(fw_name, "diag") || !strcmp(fw_name, "Diag") ||
		   !strcmp(fw_name, "Diag Z") ||
		   dsp->fw == WM_ADSP_FW_CALIB ||
		   dsp->fw == WM_ADSP_FW_DIAG) {
		if (dsp->ambient_valid) {
			adsp_dbg(dsp, "Set ambient %d, only for Diagnostic\n",
				 dsp->ambient);
			val = cpu_to_be32(dsp->ambient);
			ret = wm_adsp_write_ctl(dsp, "CAL_AMBIENT", &val,
						sizeof(val));
			if (ret)
				adsp_warn(dsp,
					  "CAL_AMBIENT write failed: %d\n",
					  ret);
			else {
				dsp->ambient_valid = false;
				dsp->cal_pushed = true;
			}
		} else {
			adsp_dbg(dsp,
				 "No explicit DSP Set ambient; keeping firmware/HAL value\n");
		}
	} else {
		adsp_warn(dsp,
			  "Unknown firmware '%s' (fw=%d), skipping calibration\n",
			  fw_name, dsp->fw);
	}

	return 0;
}

int wm_adsp2_component_probe(struct wm_adsp *dsp,
			     struct snd_soc_component *component)
{
	char preload[32];

	if (!dsp->no_preloader) {
		snprintf(preload, ARRAY_SIZE(preload), "%s Preload", dsp->name);
		snd_soc_component_disable_pin(component, preload);
	}

	wm_adsp2_init_debugfs(dsp, component);

	dsp->component = component;

	snd_soc_add_component_controls(component, wm_adsp_cal_controls,
				       ARRAY_SIZE(wm_adsp_cal_controls));

	/* Register this instance's fw_ctrl, not the global template:
	 * wm_adsp_of_parse_firmware() copies the template into
	 * dsp->fw_ctrl and repoints private_value at dsp->fw_enum
	 * (DT names/items); the static fallback in wm_halo_init()
	 * etc. likewise leaves a valid per-instance fw_ctrl whose
	 * enum is the static one.  Registering the global entry
	 * directly exposes the static texts/items on DT platforms.
	 */
	return snd_soc_add_component_controls(component, &dsp->fw_ctrl, 1);
}
EXPORT_SYMBOL_GPL(wm_adsp2_component_probe);

int wm_adsp2_component_remove(struct wm_adsp *dsp,
			      struct snd_soc_component *component)
{
	wm_adsp2_cleanup_debugfs(dsp);

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_component_remove);

#ifdef CONFIG_OF
static int wm_adsp_of_parse_caps(struct wm_adsp *dsp, struct device_node *np,
				 struct wm_adsp_fw_defs *fw)
{
	const char *prop = "cirrus,compr-caps";
	int i;
	int len_prop;
	u32 of_cap;

	if (!of_get_property(np, prop, &len_prop))
		return -EINVAL;

	len_prop /= sizeof(u32);

	if (len_prop < 5 || len_prop > 4 + MAX_NUM_SAMPLE_RATES)
		return -EOVERFLOW;

	fw->num_caps = 1;
	fw->caps = devm_kzalloc(dsp->dev, sizeof(struct wm_adsp_fw_caps),
				GFP_KERNEL);
	if (!fw->caps)
		return -ENOMEM;

	fw->caps->num_regions = ARRAY_SIZE(default_regions);
	fw->caps->region_defs =
		devm_kzalloc(dsp->dev, sizeof(default_regions), GFP_KERNEL);
	if (!fw->caps->region_defs)
		return -ENOMEM;

	memcpy(fw->caps->region_defs, default_regions, sizeof(default_regions));

	of_property_read_u32_index(np, prop, 0, &of_cap);
	fw->caps->id = of_cap;
	of_property_read_u32_index(np, prop, 1, &of_cap);
	fw->caps->desc.max_ch = of_cap;
	of_property_read_u32_index(np, prop, 2, &of_cap);
	fw->caps->desc.formats = of_cap;
	of_property_read_u32_index(np, prop, 3, &of_cap);
	fw->compr_direction = of_cap;

	for (i = 4; i < len_prop; ++i) {
		of_property_read_u32_index(np, prop, i, &of_cap);
		fw->caps->desc.sample_rates[i - 4] = of_cap;
	}
	fw->caps->desc.num_sample_rates = i - 4;

	return 0;
}

static int wm_adsp_of_parse_firmware(struct wm_adsp *dsp,
				     struct device_node *np)
{
	struct device_node *fws = of_get_child_by_name(np, "firmware");
	struct device_node *fw = NULL;
	const char **ctl_names;
	int ret;
	int i;

	if (!fws)
		return 0;

	i = 0;
	while ((fw = of_get_next_child(fws, fw)) != NULL)
		i++;

	if (i == 0)
		return 0;

	dsp->num_firmwares = i;

	dsp->firmwares = devm_kzalloc(
		dsp->dev, i * sizeof(struct wm_adsp_fw_defs), GFP_KERNEL);
	if (!dsp->firmwares)
		return -ENOMEM;

	ctl_names =
		devm_kzalloc(dsp->dev, i * sizeof(const char *), GFP_KERNEL);
	if (!ctl_names)
		return -ENOMEM;

	i = 0;
	while ((fw = of_get_next_child(fws, fw)) != NULL) {
		ctl_names[i] = fw->name;

		ret = of_property_read_string(fw, "cirrus,wmfw-file",
					      &dsp->firmwares[i].file);
		if (ret < 0) {
			dev_err(dsp->dev,
				"Firmware filename missing/malformed: %d\n",
				ret);
			return ret;
		}

		ret = of_property_read_string(fw, "cirrus,bin-file",
					      &dsp->firmwares[i].binfile);
		if (ret < 0)
			dsp->firmwares[i].binfile = NULL;

		dsp->firmwares[i].fullname =
			of_property_read_bool(fw, "cirrus,full-name");

		wm_adsp_of_parse_caps(dsp, fw, &dsp->firmwares[i]);

		i++;
	}

	dsp->fw_enum.items = dsp->num_firmwares;
	dsp->fw_enum.texts = ctl_names;
	dsp->fw_enum.shift_l = dsp->num - 1;
	dsp->fw_enum.shift_r = dsp->num - 1;

	if (dsp->ao_dsp)
		dsp->fw_ctrl = wm_adsp_ao_fw_controls[dsp->num - 1];
	else
		dsp->fw_ctrl = wm_adsp_fw_controls[dsp->num - 1];

	dsp->fw_ctrl.private_value = (unsigned long)(&dsp->fw_enum);

	return dsp->num_firmwares;
}

static int wm_adsp_of_parse_adsp(struct wm_adsp *dsp)
{
	struct device_node *np =
		of_get_child_by_name(dsp->dev->of_node, "adsps");
	struct device_node *core = NULL;
	unsigned int addr;
	int ret;

	if (!np)
		return 0;

	while ((core = of_get_next_child(np, core)) != NULL) {
		ret = of_property_read_u32(core, "reg", &addr);
		if (ret < 0) {
			dev_err(dsp->dev,
				"Failed to get ADSP base address: %d\n", ret);
			return ret;
		}

		if (addr == dsp->base)
			break;
	}

	if (!core)
		return 0;

	return wm_adsp_of_parse_firmware(dsp, core);
}
#else
static inline int wm_adsp_of_parse_adsp(struct wm_adsp *dsp)
{
	return 0;
}
#endif

int wm_adsp1_init(struct wm_adsp *dsp)
{
	INIT_LIST_HEAD(&dsp->alg_regions);

	mutex_init(&dsp->pwr_lock);

	if (!dsp->dev->of_node || wm_adsp_of_parse_adsp(dsp) <= 0) {
		dsp->fw_enum = wm_adsp_fw_enum[dsp->num - 1];
		dsp->fw_ctrl = wm_adsp_fw_controls[dsp->num - 1];
		dsp->num_firmwares = ARRAY_SIZE(wm_adsp_fw);
		dsp->firmwares = wm_adsp_fw;
	}

	return wm_adsp_create_name(dsp);
}
EXPORT_SYMBOL_GPL(wm_adsp1_init);

int wm_adsp2_init(struct wm_adsp *dsp)
{
	int ret;
	ret = wm_adsp_create_name(dsp);
	switch (dsp->rev) {
	case 0:
		/*
		 * Disable the DSP memory by default when in reset for a small
		 * power saving.
		 */
		ret = regmap_update_bits(dsp->regmap, dsp->base + ADSP2_CONTROL,
					 ADSP2_MEM_ENA, 0);
		if (ret) {
			adsp_err(dsp, "Failed to clear memory retention: %d\n",
				 ret);
			return ret;
		}
		break;
	default:
		break;
	}

	INIT_LIST_HEAD(&dsp->alg_regions);
	INIT_LIST_HEAD(&dsp->ctl_list);
	INIT_WORK(&dsp->boot_work, wm_adsp2_boot_work);

	mutex_init(&dsp->pwr_lock);

	if (!dsp->dev->of_node || wm_adsp_of_parse_adsp(dsp) <= 0) {
		dsp->fw_enum = wm_adsp_fw_enum[dsp->num - 1];
		dsp->fw_ctrl = wm_adsp_fw_controls[dsp->num - 1];
		dsp->num_firmwares = ARRAY_SIZE(wm_adsp_fw);
		dsp->firmwares = wm_adsp_fw;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_init);

int wm_halo_init(struct wm_adsp *dsp, struct mutex *rate_lock)
{
	int ret;
	INIT_LIST_HEAD(&dsp->alg_regions);
	INIT_LIST_HEAD(&dsp->ctl_list);
	INIT_WORK(&dsp->boot_work, wm_halo_boot_work);
	ret = wm_adsp_create_name(dsp);
	if (ret)
		return ret;
	mutex_init(&dsp->pwr_lock);

	if (!dsp->dev->of_node || wm_adsp_of_parse_adsp(dsp) <= 0) {
		dsp->fw_enum = wm_adsp_fw_enum[dsp->num - 1];
		if (dsp->ao_dsp)
			dsp->fw_ctrl = wm_adsp_ao_fw_controls[dsp->num - 1];
		else
			dsp->fw_ctrl = wm_adsp_fw_controls[dsp->num - 1];
		dsp->num_firmwares = ARRAY_SIZE(wm_adsp_fw);
		dsp->firmwares = wm_adsp_fw;
	}

	dsp->rate_lock = rate_lock;
	dsp->rx_rate_cache =
		kcalloc(dsp->n_rx_channels, sizeof(u8), GFP_KERNEL);
	dsp->tx_rate_cache =
		kcalloc(dsp->n_tx_channels, sizeof(u8), GFP_KERNEL);

	/*
	 * No calibration seeding here (stock wm_halo_init() does
	 * none): dsp->cal_* stay zero and the *_valid flags false
	 * until explicitly written via the "DSP Set ..." controls,
	 * so wm_halo_apply_calibration() writes nothing by default
	 * and cannot clobber firmware/HAL calibration.
	 */
	/* R4.13-K1: default off. Stock writes the DSP RX/TX rates
	 * once at probe (fs2 patch in cs35l41_dsp_init), not at every
	 * POST_PMU; the DSP Debug Rate Prewrite control can still
	 * re-enable the per-power-up prewrite experiment.
	 */
	dsp->rate_prewrite = false;
	/* R4.11-P5: default off, matching stock cs35l41_dsp_load_ev
	 * (audio_cirrus_cs35l41.ko 0x103b98), which has no pre-RESUME
	 * DSP_VIRT1_MBOX_8 (AMP Enable) write; stock writes the cached
	 * amp_enable only in Main AMP POST_PMU, after RESUME.  The
	 * DSP Debug W1 Prewrite control can re-enable the R4.5
	 * experiment. */
	dsp->w1_prewrite = false;
	/* R4.6: default keeps the R4.5 wait-timeout behaviour (send
	 * nothing); HAL may set this via the DSP Debug None Handshake
	 * control. */
	dsp->none_handshake = false;
	/* R4.6: default keeps the R4.5 running gate on the fast-switch
	 * Enable edge; HAL may clear this via the DSP Debug Fs Running
	 * Gate control. */
	dsp->fs_running_gate = true;
	/* R4.9: state_poll defaults ON so the first POST_PMU of the
	 * first boot is captured with no userspace push (the stock HAL
	 * never writes this kcontrol); the CSPLPOLL worker is started
	 * from cs35l41_dsp_load_ev on every RESUME when this is set.
	 * It can still be cleared at runtime via DSP Debug State Poll. */
	dsp->state_poll = true;
	/* R4.12-P5: runtime_poll defaults ON (runtime follows
	 * state_poll until explicitly cleared via DSP Debug
	 * Runtime Poll; clearing it leaves the early window
	 * byte-identical and stops at window end). */
	dsp->state_poll_runtime_poll = true;
	/* R4.7: dc_fix defaults off (R4.6 DC branch kept); HAL may set
	 * this via the DSP Debug Dc Fix control. */
	dsp->dc_fix = false;
	/* R4.7/R4.8: pll_force initial value comes from the build
	 * config CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT (default
	 * y = R4.6 behaviour), so pre-push set_sysclk and the
	 * get-visible value match the build variant; HAL/tooling
	 * may still push DSP Debug Pll Force afterwards, which
	 * then governs set_sysclk writes.  The probe/set_pdata
	 * bit16 write is build-gated in cs35l41_set_pdata(). */
	dsp->pll_force =
		IS_ENABLED(CONFIG_SND_SOC_CS35L41_PLL_FORCE_DEFAULT);
	/* R4.10 P4: no runtime override pushed yet. */
	dsp->pll_force_pushed = false;
	/* R4.9: virt2_read defaults ON (first-boot auto-capture, no
	 * userspace push needed); it can still be cleared at runtime
	 * via the DSP Debug Virt2 Read control. */
	dsp->virt2_read = true;
	/* R4.10-P2 ready_mode: default off (0) = exact R4.9 behaviour
	 * (no HALO_STATE polling, zero added reads); HAL may set 1 via
	 * DSP Debug Ready Mode.
	 */
	dsp->ready_mode = false;
	/* R4.7/R4.8: mute_gate defaults CLOSED (1 = DSP-path unmute
	 * blocked).  R4.8 final: the gate is permanently closed in
	 * this build -- the DSP Debug Mute Gate kcontrol put
	 * rejects 0, so no userspace path can open it. */
	dsp->mute_gate = true;
	dsp->mute_gate_blocked = false;
	dsp->mute_gate_release_logged = false;
	/* R4.12-P5: warm the cached boot_id at probe (sleepable);
	 * a failure here (procfs not mounted yet) is retried at
	 * state_poll_begin/first header print and never fails init. */
	(void)wm_adsp_state_poll_get_boot_id();
	INIT_DELAYED_WORK(&dsp->state_poll_work, wm_adsp_state_poll_work);
	dsp->state_poll_work_init = true;
	return 0;
}
EXPORT_SYMBOL_GPL(wm_halo_init);

int wm_vpu_init(struct wm_adsp *vpu)
{
	int ret;

	ret = wm_adsp_create_name(vpu);
	if (ret)
		return ret;
	INIT_LIST_HEAD(&vpu->alg_regions);
	INIT_LIST_HEAD(&vpu->ctl_list);
	INIT_WORK(&vpu->boot_work, wm_vpu_boot_work);
	mutex_init(&vpu->pwr_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(wm_vpu_init);

void wm_adsp2_remove(struct wm_adsp *dsp)
{
	struct wm_coeff_ctl *ctl;

	/* R4.6: unload must not leave a state poll running. */
	wm_adsp_state_poll_cancel(dsp);

	while (!list_empty(&dsp->ctl_list)) {
		ctl = list_first_entry(&dsp->ctl_list, struct wm_coeff_ctl,
				       list);
		list_del(&ctl->list);
		wm_adsp_free_ctl_blk(ctl);
	}

	kfree(dsp->rx_rate_cache);
	kfree(dsp->tx_rate_cache);
}
EXPORT_SYMBOL_GPL(wm_adsp2_remove);

static inline int wm_adsp_compr_attached(struct wm_adsp_compr *compr)
{
	return compr->buf != NULL;
}

static int wm_adsp_compr_attach(struct wm_adsp_compr *compr)
{
	/*
	 * Note this will be more complex once each DSP can support multiple
	 * streams
	 */
	if (!compr->dsp->buffer)
		return -EINVAL;

	compr->buf = compr->dsp->buffer;
	compr->buf->compr = compr;

	return 0;
}

static void wm_adsp_compr_detach(struct wm_adsp_compr *compr)
{
	if (!compr)
		return;

	/* Wake the poll so it can see buffer is no longer attached */
	if (compr->stream)
		snd_compr_fragment_elapsed(compr->stream);

	if (wm_adsp_compr_attached(compr)) {
		compr->buf->compr = NULL;
		compr->buf = NULL;
	}
}

int wm_adsp_compr_open(struct wm_adsp *dsp, struct snd_compr_stream *stream)
{
	struct wm_adsp_compr *compr;
	int ret = 0;

	mutex_lock(&dsp->pwr_lock);

	if (dsp->firmwares[dsp->fw].num_caps == 0) {
		adsp_err(dsp, "Firmware does not support compressed API\n");
		ret = -ENXIO;
		goto out;
	}

	if (dsp->firmwares[dsp->fw].compr_direction != stream->direction) {
		adsp_err(dsp, "Firmware does not support stream direction\n");
		ret = -EINVAL;
		goto out;
	}

	if (dsp->compr) {
		/* It is expect this limitation will be removed in future */
		adsp_err(dsp, "Only a single stream supported per DSP\n");
		ret = -EBUSY;
		goto out;
	}

	compr = kzalloc(sizeof(*compr), GFP_KERNEL);
	if (!compr) {
		ret = -ENOMEM;
		goto out;
	}

	compr->dsp = dsp;
	compr->stream = stream;

	dsp->compr = compr;

	stream->runtime->private_data = compr;

out:
	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_open);

int wm_adsp_compr_free(struct snd_compr_stream *stream)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;

	mutex_lock(&dsp->pwr_lock);

	wm_adsp_compr_detach(compr);
	dsp->compr = NULL;

	kfree(compr->raw_buf);
	kfree(compr);

	mutex_unlock(&dsp->pwr_lock);

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_free);

static int wm_adsp_compr_check_params(struct snd_compr_stream *stream,
				      struct snd_compr_params *params)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;
	const struct wm_adsp_fw_caps *caps;
	const struct snd_codec_desc *desc;
	int i, j;

	if (params->buffer.fragment_size < WM_ADSP_MIN_FRAGMENT_SIZE ||
	    params->buffer.fragment_size > WM_ADSP_MAX_FRAGMENT_SIZE ||
	    params->buffer.fragments < WM_ADSP_MIN_FRAGMENTS ||
	    params->buffer.fragments > WM_ADSP_MAX_FRAGMENTS ||
	    params->buffer.fragment_size % WM_ADSP_DATA_WORD_SIZE) {
		adsp_err(dsp, "Invalid buffer fragsize=%d fragments=%d\n",
			 params->buffer.fragment_size,
			 params->buffer.fragments);

		return -EINVAL;
	}

	for (i = 0; i < dsp->firmwares[dsp->fw].num_caps; i++) {
		caps = &dsp->firmwares[dsp->fw].caps[i];
		desc = &caps->desc;

		if (caps->id != params->codec.id)
			continue;

		if (stream->direction == SND_COMPRESS_PLAYBACK) {
			if (desc->max_ch < params->codec.ch_out)
				continue;
		} else {
			if (desc->max_ch < params->codec.ch_in)
				continue;
		}

		if (!(desc->formats & (1 << params->codec.format)))
			continue;

		for (j = 0; j < desc->num_sample_rates; ++j)
			if (desc->sample_rates[j] == params->codec.sample_rate)
				return 0;
	}

	adsp_err(dsp, "Invalid params id=%u ch=%u,%u rate=%u fmt=%u\n",
		 params->codec.id, params->codec.ch_in, params->codec.ch_out,
		 params->codec.sample_rate, params->codec.format);
	return -EINVAL;
}

static inline unsigned int wm_adsp_compr_frag_words(struct wm_adsp_compr *compr)
{
	return compr->size.fragment_size / WM_ADSP_DATA_WORD_SIZE;
}

int wm_adsp_compr_set_params(struct snd_compr_stream *stream,
			     struct snd_compr_params *params)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	unsigned int size;
	int ret;

	ret = wm_adsp_compr_check_params(stream, params);
	if (ret)
		return ret;

	compr->size = params->buffer;

	adsp_dbg(compr->dsp, "fragment_size=%d fragments=%d\n",
		 compr->size.fragment_size, compr->size.fragments);

	size = wm_adsp_compr_frag_words(compr) * sizeof(*compr->raw_buf);
	compr->raw_buf = kmalloc(size, GFP_DMA | GFP_KERNEL);
	if (!compr->raw_buf)
		return -ENOMEM;

	compr->sample_rate = params->codec.sample_rate;

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_set_params);

int wm_adsp_compr_get_caps(struct snd_compr_stream *stream,
			   struct snd_compr_caps *caps)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;
	int fw = compr->dsp->fw;
	int i;

	if (dsp->firmwares[fw].caps) {
		for (i = 0; i < dsp->firmwares[fw].num_caps; i++)
			caps->codecs[i] = dsp->firmwares[fw].caps[i].id;

		caps->num_codecs = i;
		caps->direction = dsp->firmwares[fw].compr_direction;

		caps->min_fragment_size = WM_ADSP_MIN_FRAGMENT_SIZE;
		caps->max_fragment_size = WM_ADSP_MAX_FRAGMENT_SIZE;
		caps->min_fragments = WM_ADSP_MIN_FRAGMENTS;
		caps->max_fragments = WM_ADSP_MAX_FRAGMENTS;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_get_caps);

static int wm_adsp_read_data_block(struct wm_adsp *dsp, int mem_type,
				   unsigned int mem_addr,
				   unsigned int num_words, u32 *data)
{
	struct wm_adsp_region const *mem = wm_adsp_find_region(dsp, mem_type);
	unsigned int i, reg;
	int ret;

	if (!mem)
		return -EINVAL;

	reg = wm_adsp_region_to_reg(dsp, mem, mem_addr);

	ret = wm_adsp2_raw_read(MAXBULK, dsp->regmap, reg, data,
				sizeof(*data) * num_words);
	if (ret < 0)
		return ret;

	for (i = 0; i < num_words; ++i)
		data[i] = be32_to_cpu(data[i]) & 0x00ffffffu;

	return 0;
}

static inline int wm_adsp_read_data_word(struct wm_adsp *dsp, int mem_type,
					 unsigned int mem_addr, u32 *data)
{
	return wm_adsp_read_data_block(dsp, mem_type, mem_addr, 1, data);
}

static int wm_adsp_write_data_word(struct wm_adsp *dsp, int mem_type,
				   unsigned int mem_addr, u32 data)
{
	struct wm_adsp_region const *mem = wm_adsp_find_region(dsp, mem_type);
	unsigned int reg;

	if (!mem)
		return -EINVAL;

	reg = wm_adsp_region_to_reg(dsp, mem, mem_addr);

	data = cpu_to_be32(data & 0x00ffffffu);

	return regmap_raw_write(dsp->regmap, reg, &data, sizeof(data));
}

static inline int wm_adsp_buffer_read(struct wm_adsp_compr_buf *buf,
				      unsigned int field_offset, u32 *data)
{
	return wm_adsp_read_data_word(buf->dsp, WMFW_ADSP2_XM,
				      buf->host_buf_ptr + field_offset, data);
}

static inline int wm_adsp_buffer_write(struct wm_adsp_compr_buf *buf,
				       unsigned int field_offset, u32 data)
{
	return wm_adsp_write_data_word(buf->dsp, WMFW_ADSP2_XM,
				       buf->host_buf_ptr + field_offset, data);
}

static int wm_adsp_legacy_host_buf_addr(struct wm_adsp_compr_buf *buf)
{
	struct wm_adsp_alg_region *alg_region;
	struct wm_adsp *dsp = buf->dsp;
	u32 xmalg, addr, magic;
	int i, ret;

	alg_region = wm_adsp_find_alg_region(dsp, WMFW_ADSP2_XM, dsp->fw_id);
	switch (dsp->type) {
	case WMFW_ADSP2:
		xmalg = sizeof(struct wm_adsp_system_config_xm_hdr);
		xmalg /= sizeof(__be32);
		break;
	case WMFW_HALO:
		xmalg = sizeof(struct wm_halo_system_config_xm_hdr);
		xmalg /= sizeof(__be32);
		break;
	default:
		WARN(1, "Unknown DSP type");
		return -ENODEV;
	}

	addr = alg_region->base + xmalg + ALG_XM_FIELD(magic);
	ret = wm_adsp_read_data_word(dsp, WMFW_ADSP2_XM, addr, &magic);
	if (ret < 0)
		return ret;

	if (magic != WM_ADSP_ALG_XM_STRUCT_MAGIC)
		return -EINVAL;

	addr = alg_region->base + xmalg + ALG_XM_FIELD(host_buf_ptr);
	for (i = 0; i < 5; ++i) {
		ret = wm_adsp_read_data_word(dsp, WMFW_ADSP2_XM, addr,
					     &buf->host_buf_ptr);
		if (ret < 0)
			return ret;

		if (buf->host_buf_ptr)
			break;

		usleep_range(1000, 2000);
	}

	if (!buf->host_buf_ptr)
		return -EIO;

	adsp_dbg(dsp, "host_buf_ptr=%x\n", buf->host_buf_ptr);

	return 0;
}

static struct wm_coeff_ctl *
wm_adsp_find_host_buffer_ctrl(struct wm_adsp_compr_buf *buf)
{
	struct wm_adsp *dsp = buf->dsp;
	struct wm_coeff_ctl *ctl;

	list_for_each_entry (ctl, &dsp->ctl_list, list) {
		if (ctl->type != WMFW_CTL_TYPE_HOST_BUFFER)
			continue;

		if (!ctl->enabled)
			continue;

		return ctl;
	}

	return NULL;
}

static int wm_adsp_buffer_locate(struct wm_adsp_compr_buf *buf)
{
	struct wm_adsp *dsp = buf->dsp;
	struct wm_coeff_ctl *ctl;
	unsigned int reg;
	u32 val;
	int i, ret;

	ctl = wm_adsp_find_host_buffer_ctrl(buf);
	if (!ctl)
		return wm_adsp_legacy_host_buf_addr(buf);

	ret = wm_coeff_base_reg(ctl, &reg);
	if (ret)
		return ret;

	for (i = 0; i < 5; ++i) {
		ret = regmap_raw_read(dsp->regmap, reg, &val, sizeof(val));
		if (ret < 0)
			return ret;

		if (val)
			break;

		usleep_range(1000, 2000);
	}

	if (!val)
		return -EIO;

	buf->host_buf_ptr = be32_to_cpu(val);
	adsp_dbg(dsp, "host_buf_ptr=%x\n", buf->host_buf_ptr);

	return 0;
}

static int wm_adsp_buffer_populate(struct wm_adsp_compr_buf *buf)
{
	struct wm_adsp *dsp = buf->dsp;
	const struct wm_adsp_fw_caps *caps = dsp->firmwares[dsp->fw].caps;
	struct wm_adsp_buffer_region *region;
	u32 offset = 0;
	int i, ret;

	for (i = 0; i < caps->num_regions; ++i) {
		region = &buf->regions[i];

		region->offset = offset;
		region->mem_type = caps->region_defs[i].mem_type;

		ret = wm_adsp_buffer_read(buf, caps->region_defs[i].base_offset,
					  &region->base_addr);
		if (ret < 0)
			return ret;

		ret = wm_adsp_buffer_read(buf, caps->region_defs[i].size_offset,
					  &offset);
		if (ret < 0)
			return ret;

		region->cumulative_size = offset;

		adsp_dbg(buf->dsp,
			 "region=%d type=%d base=%04x off=%04x size=%04x\n", i,
			 region->mem_type, region->base_addr, region->offset,
			 region->cumulative_size);
	}

	return 0;
}

static void wm_adsp_buffer_clear(struct wm_adsp_compr_buf *buf)
{
	buf->irq_count = 0xFFFFFFFF;
	buf->read_index = -1;
	buf->avail = 0;
}

static int wm_adsp_buffer_init(struct wm_adsp *dsp)
{
	struct wm_adsp_compr_buf *buf;
	int ret;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf->dsp = dsp;

	wm_adsp_buffer_clear(buf);

	ret = wm_adsp_buffer_locate(buf);
	if (ret < 0) {
		adsp_err(dsp, "Failed to acquire host buffer: %d\n", ret);
		goto err_buffer;
	}

	buf->regions = kcalloc(dsp->firmwares[dsp->fw].caps->num_regions,
			       sizeof(*buf->regions), GFP_KERNEL);
	if (!buf->regions) {
		ret = -ENOMEM;
		goto err_buffer;
	}

	ret = wm_adsp_buffer_populate(buf);
	if (ret < 0) {
		adsp_err(dsp, "Failed to populate host buffer: %d\n", ret);
		goto err_regions;
	}

	dsp->buffer = buf;

	return 0;

err_regions:
	kfree(buf->regions);
err_buffer:
	kfree(buf);
	return ret;
}

static int wm_adsp_buffer_free(struct wm_adsp *dsp)
{
	if (dsp->buffer) {
		wm_adsp_compr_detach(dsp->buffer->compr);

		kfree(dsp->buffer->regions);
		kfree(dsp->buffer);

		dsp->buffer = NULL;
	}

	return 0;
}

int wm_adsp_compr_trigger(struct snd_compr_stream *stream, int cmd)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;
	int ret = 0;

	adsp_dbg(dsp, "Trigger: %d\n", cmd);

	mutex_lock(&dsp->pwr_lock);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		if (!wm_adsp_compr_attached(compr)) {
			ret = wm_adsp_compr_attach(compr);
			if (ret < 0) {
				adsp_err(
					dsp,
					"Failed to link buffer and stream: %d\n",
					ret);
				break;
			}
		}

		wm_adsp_buffer_clear(compr->buf);

		/* Trigger the IRQ at one fragment of data */
		ret = wm_adsp_buffer_write(compr->buf,
					   HOST_BUFFER_FIELD(high_water_mark),
					   wm_adsp_compr_frag_words(compr));
		if (ret < 0) {
			adsp_err(dsp, "Failed to set high water mark: %d\n",
				 ret);
			break;
		}
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_trigger);

static inline int wm_adsp_buffer_size(struct wm_adsp_compr_buf *buf)
{
	struct wm_adsp *dsp = buf->dsp;
	int last_region = dsp->firmwares[dsp->fw].caps->num_regions - 1;

	return buf->regions[last_region].cumulative_size;
}

static int wm_adsp_buffer_update_avail(struct wm_adsp_compr_buf *buf)
{
	u32 next_read_index, next_write_index;
	int write_index, read_index, avail;
	int ret;

	/* Only sync read index if we haven't already read a valid index */
	if (buf->read_index < 0) {
		ret = wm_adsp_buffer_read(buf,
					  HOST_BUFFER_FIELD(next_read_index),
					  &next_read_index);
		if (ret < 0)
			return ret;

		read_index = sign_extend32(next_read_index, 23);

		if (read_index < 0) {
			adsp_dbg(buf->dsp, "Avail check on unstarted stream\n");
			return 0;
		}

		buf->read_index = read_index;
	}

	ret = wm_adsp_buffer_read(buf, HOST_BUFFER_FIELD(next_write_index),
				  &next_write_index);
	if (ret < 0)
		return ret;

	write_index = sign_extend32(next_write_index, 23);

	avail = write_index - buf->read_index;
	if (avail < 0)
		avail += wm_adsp_buffer_size(buf);

	adsp_dbg(buf->dsp, "readindex=0x%x, writeindex=0x%x, avail=%d\n",
		 buf->read_index, write_index, avail * WM_ADSP_DATA_WORD_SIZE);

	buf->avail = avail;

	return 0;
}

static int wm_adsp_buffer_get_error(struct wm_adsp_compr_buf *buf)
{
	int ret;

	ret = wm_adsp_buffer_read(buf, HOST_BUFFER_FIELD(error), &buf->error);
	if (ret < 0) {
		adsp_err(buf->dsp, "Failed to check buffer error: %d\n", ret);
		return ret;
	}
	if (buf->error != 0) {
		adsp_err(buf->dsp, "Buffer error occurred: %d\n", buf->error);
		return -EIO;
	}

	return 0;
}

int wm_adsp_compr_handle_irq(struct wm_adsp *dsp)
{
	struct wm_adsp_compr_buf *buf;
	struct wm_adsp_compr *compr;
	int ret = 0;

	mutex_lock(&dsp->pwr_lock);

	buf = dsp->buffer;
	compr = dsp->compr;

	if (!buf) {
		ret = -ENODEV;
		goto out;
	}

	adsp_dbg(dsp, "Handling buffer IRQ\n");

	ret = wm_adsp_buffer_get_error(buf);
	if (ret < 0)
		goto out_notify; /* Wake poll to report error */

	ret = wm_adsp_buffer_read(buf, HOST_BUFFER_FIELD(irq_count),
				  &buf->irq_count);
	if (ret < 0) {
		adsp_err(dsp, "Failed to get irq_count: %d\n", ret);
		goto out;
	}

	ret = wm_adsp_buffer_update_avail(buf);
	if (ret < 0) {
		adsp_err(dsp, "Error reading avail: %d\n", ret);
		goto out;
	}

	if (dsp->firmwares[dsp->fw].voice_trigger && buf->irq_count == 2)
		ret = WM_ADSP_COMPR_VOICE_TRIGGER;

out_notify:
	if (compr && compr->stream)
		snd_compr_fragment_elapsed(compr->stream);

out:
	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_handle_irq);

static int wm_adsp_buffer_reenable_irq(struct wm_adsp_compr_buf *buf)
{
	if (buf->irq_count & 0x01)
		return 0;

	adsp_dbg(buf->dsp, "Enable IRQ(0x%x) for next fragment\n",
		 buf->irq_count);

	buf->irq_count |= 0x01;

	return wm_adsp_buffer_write(buf, HOST_BUFFER_FIELD(irq_ack),
				    buf->irq_count);
}

int wm_adsp_compr_pointer(struct snd_compr_stream *stream,
			  struct snd_compr_tstamp *tstamp)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;
	struct wm_adsp_compr_buf *buf;
	int ret = 0;

	adsp_dbg(dsp, "Pointer request\n");

	mutex_lock(&dsp->pwr_lock);

	buf = compr->buf;

	if (!compr->buf || compr->buf->error) {
		snd_compr_stop_error(stream, SNDRV_PCM_STATE_XRUN);
		ret = -EIO;
		goto out;
	}

	if (buf->avail < wm_adsp_compr_frag_words(compr)) {
		ret = wm_adsp_buffer_update_avail(buf);
		if (ret < 0) {
			adsp_err(dsp, "Error reading avail: %d\n", ret);
			goto out;
		}

		/*
		 * If we really have less than 1 fragment available tell the
		 * DSP to inform us once a whole fragment is available.
		 */
		if (buf->avail < wm_adsp_compr_frag_words(compr)) {
			ret = wm_adsp_buffer_get_error(buf);
			if (ret < 0) {
				if (compr->buf->error)
					snd_compr_stop_error(
						stream, SNDRV_PCM_STATE_XRUN);
				goto out;
			}

			ret = wm_adsp_buffer_reenable_irq(buf);
			if (ret < 0) {
				adsp_err(dsp,
					 "Failed to re-enable buffer IRQ: %d\n",
					 ret);
				goto out;
			}
		}
	}

	tstamp->copied_total = compr->copied_total;
	tstamp->copied_total += buf->avail * WM_ADSP_DATA_WORD_SIZE;
	tstamp->sampling_rate = compr->sample_rate;

out:
	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_pointer);

static int wm_adsp_buffer_capture_block(struct wm_adsp_compr *compr, int target)
{
	struct wm_adsp_compr_buf *buf = compr->buf;
	struct wm_adsp *dsp = buf->dsp;
	u8 *pack_in = (u8 *)compr->raw_buf;
	u8 *pack_out = (u8 *)compr->raw_buf;
	unsigned int adsp_addr;
	int mem_type, nwords, max_read;
	int i, j, ret;

	/* Calculate read parameters */
	for (i = 0; i < dsp->firmwares[dsp->fw].caps->num_regions; ++i)
		if (buf->read_index < buf->regions[i].cumulative_size)
			break;

	if (i == dsp->firmwares[dsp->fw].caps->num_regions)
		return -EINVAL;

	mem_type = buf->regions[i].mem_type;
	adsp_addr = buf->regions[i].base_addr +
		    (buf->read_index - buf->regions[i].offset);

	max_read = wm_adsp_compr_frag_words(compr);
	nwords = buf->regions[i].cumulative_size - buf->read_index;

	if (nwords > target)
		nwords = target;
	if (nwords > buf->avail)
		nwords = buf->avail;
	if (nwords > max_read)
		nwords = max_read;
	if (!nwords)
		return 0;

	/* Read data from DSP */
	ret = wm_adsp_read_data_block(buf->dsp, mem_type, adsp_addr, nwords,
				      compr->raw_buf);
	if (ret < 0)
		return ret;

	/* Remove the padding bytes from the data read from the DSP */
	for (i = 0; i < nwords; i++) {
		for (j = 0; j < WM_ADSP_DATA_WORD_SIZE; j++)
			*pack_out++ = *pack_in++;

		pack_in += sizeof(*(compr->raw_buf)) - WM_ADSP_DATA_WORD_SIZE;
	}

	/* update read index to account for words read */
	buf->read_index += nwords;
	if (buf->read_index == wm_adsp_buffer_size(buf))
		buf->read_index = 0;

	ret = wm_adsp_buffer_write(buf, HOST_BUFFER_FIELD(next_read_index),
				   buf->read_index);
	if (ret < 0)
		return ret;

	/* update avail to account for words read */
	buf->avail -= nwords;

	return nwords;
}

static int wm_adsp_compr_read(struct wm_adsp_compr *compr, char __user *buf,
			      size_t count)
{
	struct wm_adsp *dsp = compr->dsp;
	int ntotal = 0;
	int nwords, nbytes;

	adsp_dbg(dsp, "Requested read of %zu bytes\n", count);

	if (!compr->buf || compr->buf->error) {
		snd_compr_stop_error(compr->stream, SNDRV_PCM_STATE_XRUN);
		return -EIO;
	}

	count /= WM_ADSP_DATA_WORD_SIZE;

	do {
		nwords = wm_adsp_buffer_capture_block(compr, count);
		if (nwords < 0) {
			adsp_err(dsp, "Failed to capture block: %d\n", nwords);
			return nwords;
		}

		nbytes = nwords * WM_ADSP_DATA_WORD_SIZE;

		adsp_dbg(dsp, "Read %d bytes\n", nbytes);

		if (copy_to_user(buf + ntotal, compr->raw_buf, nbytes)) {
			adsp_err(dsp, "Failed to copy data to user: %d, %d\n",
				 ntotal, nbytes);
			return -EFAULT;
		}

		count -= nwords;
		ntotal += nbytes;
	} while (nwords > 0 && count > 0);

	compr->copied_total += ntotal;

	return ntotal;
}

int wm_adsp_compr_copy(struct snd_compr_stream *stream, char __user *buf,
		       size_t count)
{
	struct wm_adsp_compr *compr = stream->runtime->private_data;
	struct wm_adsp *dsp = compr->dsp;
	int ret;

	mutex_lock(&dsp->pwr_lock);

	if (stream->direction == SND_COMPRESS_CAPTURE)
		ret = wm_adsp_compr_read(compr, buf, count);
	else
		ret = -ENOTSUPP;

	mutex_unlock(&dsp->pwr_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(wm_adsp_compr_copy);

int wm_adsp2_lock(struct wm_adsp *dsp, unsigned int lock_regions)
{
	struct regmap *regmap = dsp->regmap;
	unsigned int code0, code1, lock_reg;

	if (!(lock_regions & WM_ADSP2_REGION_ALL))
		return 0;

	lock_regions &= WM_ADSP2_REGION_ALL;
	lock_reg = dsp->base + ADSP2_LOCK_REGION_1_LOCK_REGION_0;

	while (lock_regions) {
		code0 = code1 = 0;
		if (lock_regions & BIT(0)) {
			code0 = ADSP2_LOCK_CODE_0;
			code1 = ADSP2_LOCK_CODE_1;
		}
		if (lock_regions & BIT(1)) {
			code0 |= ADSP2_LOCK_CODE_0 << ADSP2_LOCK_REGION_SHIFT;
			code1 |= ADSP2_LOCK_CODE_1 << ADSP2_LOCK_REGION_SHIFT;
		}
		regmap_write(regmap, lock_reg, code0);
		regmap_write(regmap, lock_reg, code1);
		lock_regions >>= 2;
		lock_reg += 2;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(wm_adsp2_lock);

irqreturn_t wm_adsp2_bus_error(struct wm_adsp *dsp)
{
	unsigned int val;
	struct regmap *regmap = dsp->regmap;
	int ret = 0;

	ret = regmap_read(regmap, dsp->base + ADSP2_LOCK_REGION_CTRL, &val);
	if (ret) {
		adsp_err(dsp, "Failed to read Region Lock Ctrl register: %d\n",
			 ret);
		return IRQ_HANDLED;
	}

	if (val & ADSP2_WDT_TIMEOUT_STS_MASK) {
		adsp_err(dsp, "watchdog timeout error\n");
		wm_adsp_stop_watchdog(dsp);
	}

	if (val & (ADSP2_SLAVE_ERR_MASK | ADSP2_REGION_LOCK_ERR_MASK)) {
		if (val & ADSP2_SLAVE_ERR_MASK)
			adsp_err(dsp, "bus error: slave error\n");
		else
			adsp_err(dsp, "bus error: region lock error\n");

		ret = regmap_read(regmap, dsp->base + ADSP2_BUS_ERR_ADDR, &val);
		if (ret) {
			adsp_err(dsp,
				 "Failed to read Bus Err Addr register: %d\n",
				 ret);
			return IRQ_HANDLED;
		}

		adsp_err(dsp, "bus error address = 0x%x\n",
			 val & ADSP2_BUS_ERR_ADDR_MASK);

		ret = regmap_read(regmap,
				  dsp->base + ADSP2_PMEM_ERR_ADDR_XMEM_ERR_ADDR,
				  &val);
		if (ret) {
			adsp_err(
				dsp,
				"Failed to read Pmem Xmem Err Addr register: %d\n",
				ret);
			return IRQ_HANDLED;
		}

		adsp_err(dsp, "xmem error address = 0x%x\n",
			 val & ADSP2_XMEM_ERR_ADDR_MASK);
		adsp_err(dsp, "pmem error address = 0x%x\n",
			 (val & ADSP2_PMEM_ERR_ADDR_MASK) >>
				 ADSP2_PMEM_ERR_ADDR_SHIFT);
	}

	regmap_update_bits(regmap, dsp->base + ADSP2_LOCK_REGION_CTRL,
			   ADSP2_CTRL_ERR_EINT, ADSP2_CTRL_ERR_EINT);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_GPL(wm_adsp2_bus_error);

static void wm_halo_dump_fault_info(struct wm_adsp *dsp, const char *region,
				    unsigned int addr, unsigned int status)
{
	unsigned int write = status & HALO_MPU_VIO_ERR_WR_MASK;
	unsigned int type =
		(status & HALO_MPU_VIO_STS_MASK) >> HALO_MPU_VIO_STS_SHIFT;
	unsigned int src = (status & HALO_MPU_VIO_ERR_SRC_MASK) >>
			   HALO_MPU_VIO_ERR_SRC_SHIFT;

	adsp_warn(dsp, "%s: FAULT_ADDR:0x%x FAULT_STATUS:0x%x %s\n", region,
		  addr, status, write ? "write" : "read");

	switch (src) {
	case 0:
		adsp_warn(dsp, "%s: SRC=HALO\n", region);
		break;
	default:
		adsp_warn(dsp, "%s: SRC=Requestor%u\n", region, src);
		break;
	}

	adsp_warn(dsp, "%s: %s %s %s %s %s %s\n", region,
		  (type & HALO_MPU_VIO_SRAM) ? "SRAM" : "",
		  (type & HALO_MPU_VIO_REG) ? "REG" : "",
		  (type & HALO_MPU_VIO_AHB) ? "AHB" : "",
		  (type & HALO_MPU_VIO_EREG) ? "EREG" : "",
		  (type & HALO_MPU_VIO_EXTERNAL_MEM) ? "ExtMem" : "",
		  (type & HALO_MPU_VIO_NON_EXIST) ? "NotExist" : "");
}

irqreturn_t wm_halo_bus_error(struct wm_adsp *dsp)
{
	struct regmap *regmap = dsp->regmap;
	unsigned int fault[6], ahb_sts, reg;
	int ret;

	mutex_lock(&dsp->pwr_lock);

	/* Ensure we log the fault even if we fail to read the fault info */
	adsp_warn(dsp, "MPU FAULT\n");

	ret = regmap_read(regmap, dsp->base_sysinfo + HALO_AHBM_WINDOW_DEBUG_1,
			  &ahb_sts);
	if (ret) {
		adsp_warn(dsp, "Failed to read AHB DEBUG_1 (%d)\n", ret);
		goto exit_unlock;
	}

	adsp_warn(dsp, "AHB WINDOW: ADDR: 0x%x STATUS: 0x%x\n",
		  (ahb_sts & HALO_AHBM_CORE_ERR_ADDR_MASK) >>
			  HALO_AHBM_CORE_ERR_ADDR_SHIFT,
		  ahb_sts);
	adsp_warn(dsp, "AHB WINDOW: %s %s %s %s\n",
		  (ahb_sts & HALO_AHBM_ADDR_ERR_MASK) ? "ADDR" : "",
		  (ahb_sts & HALO_AHBM_LOCKED_ERR_MASK) ? "LOCKED" : "",
		  (ahb_sts & HALO_AHBM_SIZE_ERR_MASK) ? "SIZE" : "",
		  (ahb_sts & HALO_AHBM_MODE_ERR_MASK) ? "MODE" : "");

	ret = regmap_read(regmap, dsp->base_sysinfo + HALO_AHBM_WINDOW_DEBUG_0,
			  &ahb_sts);
	if (ret) {
		adsp_warn(dsp, "Failed to read AHB DEBUG_0 (%d)\n", ret);
		goto exit_unlock;
	}

	adsp_warn(dsp, "AHB SYS_ADDR: 0x%x\n", ahb_sts);

	ret = regmap_bulk_read(regmap, dsp->base + HALO_MPU_XM_VIO_ADDR, fault,
			       ARRAY_SIZE(fault));
	if (ret) {
		adsp_warn(dsp, "Failed to read MPU fault info (%d)\n", ret);
		goto exit_unlock;
	}

	wm_halo_dump_fault_info(dsp, "XM", fault[0], fault[1]);
	wm_halo_dump_fault_info(dsp, "YM", fault[2], fault[3]);
	wm_halo_dump_fault_info(dsp, "PM", fault[4], fault[5]);

	/* Clear fault status */
	for (reg = HALO_MPU_XM_VIO_STATUS; reg <= HALO_MPU_PM_VIO_STATUS;
	     reg += 8) {
		ret = regmap_write(regmap, dsp->base + reg, 0);
		if (ret)
			adsp_warn(dsp,
				  "Failed to clear MPU status @0x%x (%d)\n",
				  reg, ret);
	}

exit_unlock:
	mutex_unlock(&dsp->pwr_lock);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_GPL(wm_halo_bus_error);

MODULE_LICENSE("GPL v2");
