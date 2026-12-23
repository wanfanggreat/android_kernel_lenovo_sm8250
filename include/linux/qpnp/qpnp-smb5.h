/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2018-2021, The Linux Foundation. All rights reserved.
 */

#ifndef __QPNP_SMB5_H
#define __QPNP_SMB5_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_QPNP_SMB5)
/*
 * Returns true once the QPNP SMB5 charger driver has probed
 * successfully. Consumers that must not touch the secondary
 * charger (e.g. SMB1390 over I2C) before SMB5 is ready should
 * return -EPROBE_DEFER while this is false.
 */
bool qpnp_smb5_is_probe_done(void);
#else
/*
 * CONFIG_QPNP_SMB5 is not enabled: there is no SMB5 probe to
 * wait for, so the gate is a no-op and consumers keep their
 * previous behaviour.
 */
static inline bool qpnp_smb5_is_probe_done(void)
{
	return true;
}
#endif

#endif
