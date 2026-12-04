/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MTK_TOPS_H
#define __LINUX_SOC_MEDIATEK_MTK_TOPS_H

#include <linux/kconfig.h>
#include <linux/errno.h>
#include <linux/types.h>

/*
 * MT7988 TOPS: whether a program on the TOPS cores serves the TDMA RX rings.
 * The PPE steers flows to TOPS (mtk_eth_soc debugfs mtketh/tops_steer) only
 * while it is set: steered packets that nobody takes off the TDMA RX rings
 * fill the PSE buffers that all ports share. mtk-npu sets it from the
 * programs' mailbox messages and clears it before the cores stop.
 */
#if IS_REACHABLE(CONFIG_NET_MEDIATEK_SOC)
void mtk_ppe_tops_consumer(bool live);
int mtk_ppe_tops_steer_any(u16 ports, bool on);
#else
static inline void mtk_ppe_tops_consumer(bool live)
{
}

static inline int mtk_ppe_tops_steer_any(u16 ports, bool on)
{
	return -ENODEV;
}
#endif

#endif
