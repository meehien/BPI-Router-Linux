// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (C) 2022 MediaTek Inc.
 */

#include <linux/relay.h>
#include "mt7996.h"
#include "eeprom.h"
#include "mcu.h"
#include "mac.h"

#define FW_BIN_LOG_MAGIC	0x44d9c99a

/** global debugfs **/

static int
mt7996_implicit_txbf_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	/* The existing connected stations shall reconnect to apply
	 * new implicit txbf configuration.
	 */
	dev->ibf = !!val;

	return mt7996_mcu_set_txbf(dev, BF_HW_EN_UPDATE);
}

static int
mt7996_implicit_txbf_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->ibf;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_implicit_txbf, mt7996_implicit_txbf_get,
			 mt7996_implicit_txbf_set, "%lld\n");

/* test knob of system error recovery */
static ssize_t
mt7996_sys_recovery_set(struct file *file, const char __user *user_buf,
			size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	char buf[16], *sep;
	int ret = 0;
	u16 band, val;

	if (count >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, user_buf, count))
		return -EFAULT;

	if (count && buf[count - 1] == '\n')
		buf[count - 1] = '\0';
	else
		buf[count] = '\0';

	sep = strchr(buf, ',');
	if (!sep)
		return -EINVAL;

	*sep = 0;
	if (kstrtou16(buf, 0, &band) || kstrtou16(sep + 1, 0, &val))
		return -EINVAL;

	switch (val) {
	/*
	 * <band>,0: grab firmware current SER state.
	 * <band>,1: trigger & enable system error L1 recovery.
	 * <band>,2: trigger & enable system error L2 recovery.
	 * <band>,3: trigger & enable system error L3 rx abort.
	 * <band>,4: trigger & enable system error L3 tx abort
	 * <band>,5: trigger & enable system error L3 tx disable.
	 * <band>,6: trigger & enable system error L3 bf recovery.
	 * <band>,7: trigger & enable system error L4 mdp recovery.
	 * <band>,8: trigger & enable system error full recovery.
	 * <band>,9: trigger firmware crash.
	 */
	case UNI_CMD_SER_QUERY:
		ret = mt7996_mcu_set_ser(dev, UNI_CMD_SER_QUERY, 0, band);
		break;
	case UNI_CMD_SER_SET_RECOVER_L1:
	case UNI_CMD_SER_SET_RECOVER_L2:
	case UNI_CMD_SER_SET_RECOVER_L3_RX_ABORT:
	case UNI_CMD_SER_SET_RECOVER_L3_TX_ABORT:
	case UNI_CMD_SER_SET_RECOVER_L3_TX_DISABLE:
	case UNI_CMD_SER_SET_RECOVER_L3_BF:
	case UNI_CMD_SER_SET_RECOVER_L4_MDP:
		ret = mt7996_mcu_set_ser(dev, UNI_CMD_SER_SET, BIT(val), band);
		if (ret)
			return ret;

		ret = mt7996_mcu_set_ser(dev, UNI_CMD_SER_TRIGGER, val, band);
		break;

	/* enable full chip reset */
	case UNI_CMD_SER_SET_RECOVER_FULL:
		mt76_set(dev, MT_WFDMA0_MCU_HOST_INT_ENA, MT_MCU_CMD_WDT_MASK);
		dev->recovery.state |= MT_MCU_CMD_WDT_MASK;
		mt7996_reset(dev);
		break;

	/* WARNING: trigger firmware crash */
	case UNI_CMD_SER_SET_SYSTEM_ASSERT:
		ret = mt7996_mcu_trigger_assert(dev);
		if (ret)
			return ret;
		break;
	default:
		break;
	}

	return ret ? ret : count;
}

static ssize_t
mt7996_sys_recovery_get(struct file *file, char __user *user_buf,
			size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	char *buff;
	int desc = 0;
	ssize_t ret;
	static const size_t bufsz = 1024;

	buff = kmalloc(bufsz, GFP_KERNEL);
	if (!buff)
		return -ENOMEM;

	/* HELP */
	desc += scnprintf(buff + desc, bufsz - desc,
			  "Please echo the correct value ...\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,0: grab firmware transient SER state\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,1: trigger system error L1 recovery\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,2: trigger system error L2 recovery\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,3: trigger system error L3 rx abort\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,4: trigger system error L3 tx abort\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,5: trigger system error L3 tx disable\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,6: trigger system error L3 bf recovery\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,7: trigger system error L4 mdp recovery\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,8: trigger system error full recovery\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "<band>,9: trigger firmware crash\n");

	/* SER statistics */
	desc += scnprintf(buff + desc, bufsz - desc,
			  "\nlet's dump firmware SER statistics...\n");
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_STATUS        = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_SER_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_PLE_ERR       = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_PLE_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_PLE_ERR_1     = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_PLE1_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_PLE_ERR_AMSDU = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_PLE_AMSDU_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_PSE_ERR       = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_PSE_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_PSE_ERR_1     = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_PSE1_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR6_B0 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR6_BN0_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR6_B1 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR6_BN1_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR6_B2 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR6_BN2_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR7_B0 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR7_BN0_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR7_B1 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR7_BN1_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "::E  R , SER_LMAC_WISR7_B2 = 0x%08x\n",
			  mt76_rr(dev, MT_SWDEF_LAMC_WISR7_BN2_STATS));
	desc += scnprintf(buff + desc, bufsz - desc,
			  "\nSYS_RESET_COUNT: WM %d, WA %d\n",
			  dev->recovery.wm_reset_count,
			  dev->recovery.wa_reset_count);

	ret = simple_read_from_buffer(user_buf, count, ppos, buff, desc);
	kfree(buff);
	return ret;
}

static const struct file_operations mt7996_sys_recovery_ops = {
	.write = mt7996_sys_recovery_set,
	.read = mt7996_sys_recovery_get,
	.open = simple_open,
	.llseek = default_llseek,
};

static int
mt7996_radar_trigger(void *data, u64 val)
{
#define RADAR_MAIN_CHAIN	1
#define RADAR_BACKGROUND	2
	struct mt7996_dev *dev = data;
	struct mt7996_phy *phy = mt7996_band_phy(dev, NL80211_BAND_5GHZ);
	struct cfg80211_chan_def *chandef;
	int rdd_idx, ret;

	if (!phy || !val || val > RADAR_BACKGROUND)
		return -EINVAL;

	if (test_bit(MT76_SCANNING, &phy->mt76->state))
		return -EBUSY;

	if (val == RADAR_BACKGROUND) {
		if (!dev->rdd2_phy || !cfg80211_chandef_valid(&dev->rdd2_chandef)) {
			dev_err(dev->mt76.dev, "Background radar is not enabled\n");
			return -EINVAL;
		}
		chandef = &dev->rdd2_chandef;
	} else {
		chandef = &phy->mt76->chandef;
	}

	rdd_idx = mt7996_get_rdd_idx(phy, val == RADAR_BACKGROUND);
	if (rdd_idx < 0) {
		dev_err(dev->mt76.dev, "No RDD found\n");
		return -EINVAL;
	}

	ret = cfg80211_chandef_dfs_required(dev->mt76.hw->wiphy, chandef,
					    NL80211_IFTYPE_AP);
	if (ret <= 0)
		return ret;

	return mt7996_mcu_rdd_cmd(dev, RDD_RADAR_EMULATE, rdd_idx, 0);
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_radar_trigger, NULL,
			 mt7996_radar_trigger, "%lld\n");

static int
mt7996_rdd_monitor(struct seq_file *s, void *data)
{
	struct mt7996_dev *dev = dev_get_drvdata(s->private);
	struct cfg80211_chan_def *chandef = &dev->rdd2_chandef;
	const char *bw;
	int ret = 0;

	mutex_lock(&dev->mt76.mutex);

	if (!cfg80211_chandef_valid(chandef)) {
		ret = -EINVAL;
		goto out;
	}

	if (!dev->rdd2_phy) {
		seq_puts(s, "not running\n");
		goto out;
	}

	switch (chandef->width) {
	case NL80211_CHAN_WIDTH_40:
		bw = "40";
		break;
	case NL80211_CHAN_WIDTH_80:
		bw = "80";
		break;
	case NL80211_CHAN_WIDTH_160:
		bw = "160";
		break;
	case NL80211_CHAN_WIDTH_80P80:
		bw = "80P80";
		break;
	default:
		bw = "20";
		break;
	}

	seq_printf(s, "channel %d (%d MHz) width %s MHz center1: %d MHz\n",
		   chandef->chan->hw_value, chandef->chan->center_freq,
		   bw, chandef->center_freq1);
out:
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int
mt7996_fw_debug_wm_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	dev->fw_debug_wm = val ? MCU_FW_LOG_TO_HOST : 0;

	return mt7996_mcu_fw_debug_set(dev, MCU_FW_LOG_WM, false);
}

static int
mt7996_fw_debug_wm_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->fw_debug_wm;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_fw_debug_wm, mt7996_fw_debug_wm_get,
			 mt7996_fw_debug_wm_set, "%lld\n");

/* Any WM debug module at any level (UNI WSYS_CONFIG FW_DBG_CTRL): write the
 * module index to fw_debug_module, then the level to fw_debug_level, which
 * sends it. fw_debug_wm only switches the DEBUG_TXCMD..DEBUG_RPT_RA range.
 */
static int mt7996_fw_debug_module_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	dev->fw_dbg_module = val;

	return 0;
}

static int mt7996_fw_debug_module_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->fw_dbg_module;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_fw_debug_module, mt7996_fw_debug_module_get,
			 mt7996_fw_debug_module_set, "%lld\n");

static int mt7996_fw_debug_level_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	if (val > 0xff)
		return -EINVAL;

	dev->fw_dbg_lv = val;

	return mt7996_mcu_fw_dbg_ctrl(dev, dev->fw_dbg_module, dev->fw_dbg_lv);
}

static int mt7996_fw_debug_level_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->fw_dbg_lv;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_fw_debug_level, mt7996_fw_debug_level_get,
			 mt7996_fw_debug_level_set, "%lld\n");

/* the firmware's airtime fairness on all bands: 1 on, 0 off */
static int mt7996_atf_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;
	int ret;

	if (val > 1)
		return -EINVAL;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_set_atf(dev, val);
	if (!ret)
		dev->atf_enable = val;
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int mt7996_atf_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->atf_enable;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_atf, mt7996_atf_get, mt7996_atf_set, "%lld\n");

/* "<band> <value>" written to a per-band control; returns the band's phy */
static struct mt7996_phy *
mt7996_band_val_parse(struct mt7996_dev *dev, const char __user *ubuf,
		      size_t count, int *val)
{
	struct mt76_phy *mphy;
	unsigned int band;
	char buf[32];

	if (!count || count >= sizeof(buf))
		return ERR_PTR(-EINVAL);
	if (copy_from_user(buf, ubuf, count))
		return ERR_PTR(-EFAULT);
	buf[count] = '\0';

	if (sscanf(buf, "%u %i", &band, val) != 2 || band >= __MT_MAX_BAND)
		return ERR_PTR(-EINVAL);

	mphy = dev->mt76.phys[band];
	if (!mphy)
		return ERR_PTR(-ENODEV);

	return mphy->priv;
}

/* MediaTek's enhanced spatial reuse (hardware ESR), per band; plain SR
 * stays with hostapd's he_spr_* settings. "<band> <0|1>".
 */
static ssize_t
mt7996_sr_enhanced_write(struct file *file, const char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct mt7996_phy *phy;
	int val, ret;

	phy = mt7996_band_val_parse(dev, ubuf, count, &val);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	if (val < 0 || val > 1)
		return -EINVAL;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_sr_cmd(phy, UNI_CMD_SR_HW_ESR_ENABLE, val, false);
	if (!ret)
		phy->sr.esr_req = val + 1;
	mutex_unlock(&dev->mt76.mutex);

	return ret ? ret : count;
}

/* smart carrier sense per band: "<band> <0|1>"; read shows the bands */
static ssize_t
mt7996_scs_write(struct file *file, const char __user *ubuf, size_t count,
		 loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct mt7996_phy *phy;
	int val, ret;

	phy = mt7996_band_val_parse(dev, ubuf, count, &val);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	if (val < 0 || val > 1)
		return -EINVAL;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_set_scs(phy, val);
	if (!ret)
		phy->scs_req = val + 1;
	mutex_unlock(&dev->mt76.mutex);

	return ret ? ret : count;
}

static ssize_t
mt7996_scs_read(struct file *file, char __user *ubuf, size_t count,
		loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	char buf[64];
	int band, len = 0;

	for (band = 0; band < __MT_MAX_BAND; band++) {
		struct mt76_phy *mphy = dev->mt76.phys[band];
		struct mt7996_phy *phy;

		if (!mphy)
			continue;
		phy = mphy->priv;
		len += scnprintf(buf + len, sizeof(buf) - len, "%d %s\n", band,
				 phy->scs_req ? (phy->scs_req == 2 ? "on" : "off") :
				 "untouched");
	}

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations fops_scs = {
	.write = mt7996_scs_write,
	.read = mt7996_scs_read,
	.open = simple_open,
	.llseek = default_llseek,
};

/* MU modes per band for station records sent from now on (a station
 * gets them when it next associates): "<band> <mask>", mask bits 0 DL
 * OFDMA, 1 UL OFDMA, 2 DL MU-MIMO (only with a MU beamformer, as before),
 * 3 UL MU-MIMO, as MediaTek's muru_onoff; mask -1 goes back to mainline's
 * choice (DL OFDMA + DL MU-MIMO).
 */
static ssize_t
mt7996_mu_write(struct file *file, const char __user *ubuf, size_t count,
		loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct mt7996_phy *phy;
	int val;

	phy = mt7996_band_val_parse(dev, ubuf, count, &val);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	if (val < -1 || val > 0xf)
		return -EINVAL;

	mutex_lock(&dev->mt76.mutex);
	phy->mu_req = val < 0 ? 0 : MT7996_MU_SET | val;
	mutex_unlock(&dev->mt76.mutex);

	return count;
}

static ssize_t
mt7996_mu_read(struct file *file, char __user *ubuf, size_t count,
	       loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	char buf[96];
	int band, len = 0;

	for (band = 0; band < __MT_MAX_BAND; band++) {
		struct mt76_phy *mphy = dev->mt76.phys[band];
		u8 mu;

		if (!mphy)
			continue;
		mu = ((struct mt7996_phy *)mphy->priv)->mu_req;
		if (!(mu & MT7996_MU_SET))
			len += scnprintf(buf + len, sizeof(buf) - len,
					 "%d mainline\n", band);
		else
			len += scnprintf(buf + len, sizeof(buf) - len,
					 "%d 0x%x\n", band, mu & 0xf);
	}

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations fops_mu = {
	.write = mt7996_mu_write,
	.read = mt7996_mu_read,
	.open = simple_open,
	.llseek = default_llseek,
};

/* The card's A-MSDU control (UNI MEC 0x3a), per station: "<wcid|all> ..."
 * amsdu_algo "<wcid|all> <0|1>": the firmware's adaptive A-MSDU algorithm
 * (tag 1); amsdu_para "<wcid|all> <en> <num> <len>": fixed A-MSDU on/off,
 * MSDUs per A-MSDU and length (tag 2; the firmware turns the algorithm off
 * for that station first). As MediaTek's amsdu_algo / amsdu_para; "all"
 * is the firmware's wlan index 0xffff. A station that re-associates gets
 * mainline's settings again.
 */
static int
mt7996_mec_parse(struct mt7996_dev *dev, const char __user *ubuf,
		 size_t count, u16 *wcid, unsigned int *v, int n)
{
	char buf[48], *p;
	unsigned int idx;
	int i;

	if (!count || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	p = buf;
	if (!strncmp(p, "all ", 4)) {
		*wcid = 0xffff;
		p += 4;
	} else {
		if (sscanf(p, "%u", &idx) != 1 || idx >= mt7996_wtbl_size(dev))
			return -EINVAL;
		*wcid = idx;
		p = strchr(p, ' ');
		if (!p)
			return -EINVAL;
	}

	for (i = 0; i < n; i++) {
		p = skip_spaces(p);
		if (sscanf(p, "%u", &v[i]) != 1)
			return -EINVAL;
		p += strcspn(p, " \n");
	}

	return 0;
}

static ssize_t
mt7996_amsdu_algo_write(struct file *file, const char __user *ubuf,
			size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct {
		u8 __rsv[4];

		__le16 tag;
		__le16 len;

		__le16 wlan_idx;
		u8 algo_en;
		u8 __rsv2;
	} __packed req = {
		.tag = cpu_to_le16(1),
		.len = cpu_to_le16(sizeof(req) - 4),
	};
	unsigned int v;
	u16 wcid;
	int ret;

	ret = mt7996_mec_parse(dev, ubuf, count, &wcid, &v, 1);
	if (ret)
		return ret;
	if (v > 1)
		return -EINVAL;

	req.wlan_idx = cpu_to_le16(wcid);
	req.algo_en = v;
	ret = mt76_mcu_send_msg(&dev->mt76, MCU_WM_UNI_CMD(MEC), &req,
				sizeof(req), true);

	return ret ? ret : count;
}

static ssize_t
mt7996_amsdu_para_write(struct file *file, const char __user *ubuf,
			size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct {
		u8 __rsv[4];

		__le16 tag;
		__le16 len;

		__le16 wlan_idx;
		u8 amsdu_en;
		u8 num;
		__le16 length;
		u8 __rsv2[2];
	} __packed req = {
		.tag = cpu_to_le16(2),
		.len = cpu_to_le16(sizeof(req) - 4),
	};
	unsigned int v[3];
	u16 wcid;
	int ret;

	ret = mt7996_mec_parse(dev, ubuf, count, &wcid, v, 3);
	if (ret)
		return ret;
	if (v[0] > 1 || v[1] > 0xff || v[2] > 0xffff)
		return -EINVAL;

	req.wlan_idx = cpu_to_le16(wcid);
	req.amsdu_en = v[0];
	req.num = v[1];
	req.length = cpu_to_le16(v[2]);
	ret = mt76_mcu_send_msg(&dev->mt76, MCU_WM_UNI_CMD(MEC), &req,
				sizeof(req), true);

	return ret ? ret : count;
}

static const struct file_operations fops_amsdu_algo = {
	.write = mt7996_amsdu_algo_write,
	.open = simple_open,
	.llseek = default_llseek,
};

static const struct file_operations fops_amsdu_para = {
	.write = mt7996_amsdu_para_write,
	.open = simple_open,
	.llseek = default_llseek,
};

/* Preamble puncturing per band: "<band> <0|1>", 0 = hostapd's bitmap
 * (punct_bitmap, the default), 1 = the card chooses (its choice goes to
 * user space as a uevent, see mt7996_pp_work()). Read shows each 5/6 GHz
 * band's mode, the advertised bitmap and the card's last choice.
 */
static ssize_t
mt7996_punct_write(struct file *file, const char __user *ubuf, size_t count,
		   loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct cfg80211_chan_def *chandef;
	struct mt7996_phy *phy;
	int val, ret;

	phy = mt7996_band_val_parse(dev, ubuf, count, &val);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	if (val != MT7996_PP_HOSTAPD && val != MT7996_PP_AUTO)
		return -EINVAL;

	chandef = &phy->mt76->main_chandef;
	if (!chandef->chan || chandef->chan->band == NL80211_BAND_2GHZ)
		return -EOPNOTSUPP;

	mutex_lock(&dev->mt76.mutex);
	phy->pp_mode = val;
	if (val == MT7996_PP_AUTO) {
		ret = mt7996_mcu_pp_auto(phy);
	} else {
		phy->pp_auto_chan = NULL;
		ret = mt7996_mcu_set_pp(phy, false, chandef->punctured);
		if (!ret)
			phy->pp_sent = chandef->punctured;
	}
	mutex_unlock(&dev->mt76.mutex);

	return ret ? ret : count;
}

static ssize_t
mt7996_punct_read(struct file *file, char __user *ubuf, size_t count,
		  loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	unsigned long now = jiffies;
	char buf[256];
	int band, len = 0;

	for (band = 0; band < __MT_MAX_BAND; band++) {
		struct mt76_phy *mphy = dev->mt76.phys[band];
		struct mt7996_phy *phy;

		if (!mphy || !mphy->main_chandef.chan ||
		    mphy->main_chandef.chan->band == NL80211_BAND_2GHZ)
			continue;
		phy = mphy->priv;
		len += scnprintf(buf + len, sizeof(buf) - len,
				 "%d %s advertised 0x%04x card 0x%04x (%u ms ago)\n",
				 band, phy->pp_mode == MT7996_PP_AUTO ?
				 "auto" : "hostapd",
				 mphy->main_chandef.punctured, phy->pp_fw_bitmap,
				 phy->pp_fw_ts ?
				 jiffies_to_msecs(now - phy->pp_fw_ts) : 0);
	}

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations fops_punct = {
	.write = mt7996_punct_write,
	.read = mt7996_punct_read,
	.open = simple_open,
	.llseek = default_llseek,
};

static const struct file_operations fops_sr_enhanced = {
	.write = mt7996_sr_enhanced_write,
	.open = simple_open,
	.llseek = default_llseek,
};

/* Write a band number to ask the firmware for its SR state and counters;
 * read shows the last answers per band, with their age.
 */
static ssize_t
mt7996_sr_stats_write(struct file *file, const char __user *ubuf,
		      size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct mt7996_dev *dev = s->private;
	static const u16 tags[] = {
		UNI_CMD_SR_ENABLE, UNI_CMD_SR_HW_ESR_ENABLE, UNI_CMD_SR_HW_IND,
		UNI_CMD_SR_SW_SD,
	};
	struct mt76_phy *mphy;
	unsigned int band;
	int i, ret = 0;

	ret = kstrtouint_from_user(ubuf, count, 0, &band);
	if (ret)
		return ret;
	if (band >= __MT_MAX_BAND)
		return -EINVAL;
	mphy = dev->mt76.phys[band];
	if (!mphy)
		return -ENODEV;

	mutex_lock(&dev->mt76.mutex);
	for (i = 0; i < ARRAY_SIZE(tags) && !ret; i++)
		ret = mt7996_mcu_sr_cmd(mphy->priv, tags[i], 0, true);
	mutex_unlock(&dev->mt76.mutex);

	return ret ? ret : count;
}

static int mt7996_sr_stats_show(struct seq_file *s, void *data)
{
	static const char * const rules[] = {
		"no connected sta", "no congestion", "no interference", "sr on",
	};
	struct mt7996_dev *dev = s->private;
	unsigned long now = jiffies;
	int band;

#define SR_AGE(_ts)	((_ts) ? jiffies_to_msecs(now - (_ts)) : 0)
	for (band = 0; band < __MT_MAX_BAND; band++) {
		struct mt76_phy *mphy = dev->mt76.phys[band];
		struct mt7996_phy *phy;

		if (!mphy)
			continue;
		phy = mphy->priv;
		seq_printf(s, "band %d:\n", band);
		seq_printf(s, " sr enable %u (%u ms ago), enhanced %u (%u ms ago, set %d)\n",
			   phy->sr.enable, SR_AGE(phy->sr.ts_enable),
			   phy->sr.esr_enable, SR_AGE(phy->sr.ts_esr),
			   phy->sr.esr_req - 1);
		seq_printf(s, " inter-bss ppdu %u, non-srg valid %u, sr tx mpdu %u acked %u (%u ms ago)\n",
			   phy->sr.inter_bss_ppdu, phy->sr.non_srg_valid,
			   phy->sr.sr_tx_mpdu, phy->sr.sr_tx_acked,
			   SR_AGE(phy->sr.ts_ind));
		seq_printf(s, " scene: rule %s, airtime total %u busy %u obss %u my tx %u my rx %u sr tx %u us, congestion %u.%u%%, interference %u.%u%% (%u ms ago)\n",
			   phy->sr.sd.rule < ARRAY_SIZE(rules) ?
			   rules[phy->sr.sd.rule] : "?",
			   phy->sr.sd.total, phy->sr.sd.busy, phy->sr.sd.obss,
			   phy->sr.sd.my_tx, phy->sr.sd.my_rx, phy->sr.sd.sr_tx,
			   phy->sr.sd.total_ratio / 10, phy->sr.sd.total_ratio % 10,
			   phy->sr.sd.obss_ratio / 10, phy->sr.sd.obss_ratio % 10,
			   SR_AGE(phy->sr.ts_sd));
	}
#undef SR_AGE

	return 0;
}

static int mt7996_sr_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, mt7996_sr_stats_show, inode->i_private);
}

static const struct file_operations fops_sr_stats = {
	.open = mt7996_sr_stats_open,
	.read = seq_read,
	.write = mt7996_sr_stats_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int
mt7996_fw_debug_wa_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	dev->fw_debug_wa = val ? MCU_FW_LOG_TO_HOST : 0;

	return mt7996_mcu_fw_debug_set(dev, MCU_FW_LOG_WA, false);
}

static int
mt7996_fw_debug_wa_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->fw_debug_wa;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_fw_debug_wa, mt7996_fw_debug_wa_get,
			 mt7996_fw_debug_wa_set, "%lld\n");

static struct dentry *
create_buf_file_cb(const char *filename, struct dentry *parent, umode_t mode,
		   struct rchan_buf *buf, int *is_global)
{
	struct dentry *f;

	f = debugfs_create_file("fwlog_data", mode, parent, buf,
				&relay_file_operations);
	if (IS_ERR(f))
		return NULL;

	*is_global = 1;

	return f;
}

static int
remove_buf_file_cb(struct dentry *f)
{
	debugfs_remove(f);

	return 0;
}

static int
mt7996_fw_debug_bin_set(void *data, u64 val)
{
	static struct rchan_callbacks relay_cb = {
		.create_buf_file = create_buf_file_cb,
		.remove_buf_file = remove_buf_file_cb,
	};
	struct mt7996_dev *dev = data;

	if (!dev->relay_fwlog)
		dev->relay_fwlog = relay_open("fwlog_data", dev->debugfs_dir,
					      1500, 512, &relay_cb, NULL);
	if (!dev->relay_fwlog)
		return -ENOMEM;

	dev->fw_debug_bin = val;

	relay_reset(dev->relay_fwlog);

	return mt7996_fw_debug_wm_set(dev, dev->fw_debug_wm);
}

static int
mt7996_fw_debug_bin_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;

	*val = dev->fw_debug_bin;

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_fw_debug_bin, mt7996_fw_debug_bin_get,
			 mt7996_fw_debug_bin_set, "%lld\n");

static int
mt7996_fw_util_wa_show(struct seq_file *file, void *data)
{
	struct mt7996_dev *dev = file->private;

	if (dev->fw_debug_wa)
		return mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(QUERY),
					 MCU_WA_PARAM_CPU_UTIL, 0, 0);

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(mt7996_fw_util_wa);

static void
mt7996_ampdu_stat_read_phy(struct mt7996_phy *phy, struct seq_file *file)
{
	struct mt7996_dev *dev = phy->dev;
	int bound[15], range[8], i;
	u8 band_idx = phy->mt76->band_idx;

	/* Tx ampdu stat */
	for (i = 0; i < ARRAY_SIZE(range); i++)
		range[i] = mt76_rr(dev, MT_MIB_ARNG(band_idx, i));

	for (i = 0; i < ARRAY_SIZE(bound); i++)
		bound[i] = MT_MIB_ARNCR_RANGE(range[i / 2], i % 2) + 1;

	seq_printf(file, "\nPhy %s, Phy band %d\n",
		   wiphy_name(phy->mt76->hw->wiphy), band_idx);

	seq_printf(file, "Length: %8d | ", bound[0]);
	for (i = 0; i < ARRAY_SIZE(bound) - 1; i++)
		seq_printf(file, "%3d -%3d | ",
			   bound[i] + 1, bound[i + 1]);

	seq_puts(file, "\nCount:  ");
	for (i = 0; i < ARRAY_SIZE(bound); i++)
		seq_printf(file, "%8d | ", phy->mt76->aggr_stats[i]);
	seq_puts(file, "\n");

	seq_printf(file, "BA miss count: %d\n", phy->mib.ba_miss_cnt);
}

static void
mt7996_txbf_stat_read_phy(struct mt7996_phy *phy, struct seq_file *s)
{
	struct mt76_mib_stats *mib = &phy->mib;
	static const char * const bw[] = {
		"BW20", "BW40", "BW80", "BW160", "BW320"
	};

	/* Tx Beamformer monitor */
	seq_puts(s, "\nTx Beamformer applied PPDU counts: ");

	seq_printf(s, "iBF: %d, eBF: %d\n",
		   mib->tx_bf_ibf_ppdu_cnt,
		   mib->tx_bf_ebf_ppdu_cnt);

	/* Tx Beamformer Rx feedback monitor */
	seq_puts(s, "Tx Beamformer Rx feedback statistics: ");

	seq_printf(s, "All: %d, EHT: %d, HE: %d, VHT: %d, HT: %d, ",
		   mib->tx_bf_rx_fb_all_cnt,
		   mib->tx_bf_rx_fb_eht_cnt,
		   mib->tx_bf_rx_fb_he_cnt,
		   mib->tx_bf_rx_fb_vht_cnt,
		   mib->tx_bf_rx_fb_ht_cnt);

	seq_printf(s, "%s, NC: %d, NR: %d\n",
		   bw[mib->tx_bf_rx_fb_bw],
		   mib->tx_bf_rx_fb_nc_cnt,
		   mib->tx_bf_rx_fb_nr_cnt);

	/* Tx Beamformee Rx NDPA & Tx feedback report */
	seq_printf(s, "Tx Beamformee successful feedback frames: %d\n",
		   mib->tx_bf_fb_cpl_cnt);
	seq_printf(s, "Tx Beamformee feedback triggered counts: %d\n",
		   mib->tx_bf_fb_trig_cnt);

	/* Tx SU & MU counters */
	seq_printf(s, "Tx multi-user Beamforming counts: %d\n",
		   mib->tx_mu_bf_cnt);
	seq_printf(s, "Tx multi-user MPDU counts: %d\n", mib->tx_mu_mpdu_cnt);
	seq_printf(s, "Tx multi-user successful MPDU counts: %d\n",
		   mib->tx_mu_acked_mpdu_cnt);
	seq_printf(s, "Tx single-user successful MPDU counts: %d\n",
		   mib->tx_su_acked_mpdu_cnt);

	seq_puts(s, "\n");
}

static void
mt7996_tx_stats_show_phy(struct seq_file *file, struct mt7996_phy *phy)
{
	struct mt76_mib_stats *mib = &phy->mib;
	u32 attempts, success, per;
	int i;

	mt7996_mac_update_stats(phy);
	mt7996_ampdu_stat_read_phy(phy, file);

	attempts = mib->tx_mpdu_attempts_cnt;
	success = mib->tx_mpdu_success_cnt;
	per = attempts ? 100 - success * 100 / attempts : 100;
	seq_printf(file, "Tx attempts: %8u (MPDUs)\n", attempts);
	seq_printf(file, "Tx success: %8u (MPDUs)\n", success);
	seq_printf(file, "Tx PER: %u%%\n", per);

	mt7996_txbf_stat_read_phy(phy, file);

	/* Tx amsdu info */
	seq_puts(file, "Tx MSDU statistics:\n");
	for (i = 0; i < ARRAY_SIZE(mib->tx_amsdu); i++) {
		seq_printf(file, "AMSDU pack count of %d MSDU in TXD: %8d ",
			   i + 1, mib->tx_amsdu[i]);
		if (mib->tx_amsdu_cnt)
			seq_printf(file, "(%3d%%)\n",
				   mib->tx_amsdu[i] * 100 / mib->tx_amsdu_cnt);
		else
			seq_puts(file, "\n");
	}
}

static int
mt7996_tx_stats_show(struct seq_file *file, void *data)
{
	struct mt7996_dev *dev = file->private;
	struct mt7996_phy *phy = &dev->phy;

	mutex_lock(&dev->mt76.mutex);

	mt7996_tx_stats_show_phy(file, phy);
	phy = mt7996_phy2(dev);
	if (phy)
		mt7996_tx_stats_show_phy(file, phy);
	phy = mt7996_phy3(dev);
	if (phy)
		mt7996_tx_stats_show_phy(file, phy);

	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(mt7996_tx_stats);

enum {
	MT_QUEUE_PORT_HIF,
	MT_QUEUE_PORT_CPU,
	MT_QUEUE_PORT_LMAC,
	MT_QUEUE_PORT_PLE_CTRL,
};

struct mt7996_hw_queue {
	const char *name;
	u8 pid;
	u8 qid;
	u8 tgid;
};

#define MT7996_HW_QUEUE(_name, _pid, _qid, _tgid)	\
	{ .name = _name, .pid = MT_QUEUE_PORT_##_pid, .qid = _qid, .tgid = _tgid }

static const struct mt7996_hw_queue mt7996_ple_queues[32] = {
	[0] = MT7996_HW_QUEUE("CPU Q0", CPU, 0, 0),
	[1] = MT7996_HW_QUEUE("CPU Q1", CPU, 1, 0),
	[2] = MT7996_HW_QUEUE("CPU Q2", CPU, 2, 0),
	[3] = MT7996_HW_QUEUE("CPU Q3", CPU, 3, 0),
	[4] = MT7996_HW_QUEUE("ALTX Q0", LMAC, 0x10, 0),
	[5] = MT7996_HW_QUEUE("BMC Q0", LMAC, 0x11, 0),
	[6] = MT7996_HW_QUEUE("BCN Q0", LMAC, 0x12, 0),
	[7] = MT7996_HW_QUEUE("PSMP Q0", LMAC, 0x13, 0),
	[8] = MT7996_HW_QUEUE("ALTX Q1", LMAC, 0x10, 1),
	[9] = MT7996_HW_QUEUE("BMC Q1", LMAC, 0x11, 1),
	[10] = MT7996_HW_QUEUE("BCN Q1", LMAC, 0x12, 1),
	[11] = MT7996_HW_QUEUE("PSMP Q1", LMAC, 0x13, 1),
	[12] = MT7996_HW_QUEUE("ALTX Q2", LMAC, 0x1c, 2),
	[13] = MT7996_HW_QUEUE("BMC Q2", LMAC, 0x1d, 2),
	[14] = MT7996_HW_QUEUE("BCN Q2", LMAC, 0x1e, 2),
	[15] = MT7996_HW_QUEUE("PSMP Q2", LMAC, 0x1f, 2),
	[16] = MT7996_HW_QUEUE("NAF Q", LMAC, 0x18, 0),
	[17] = MT7996_HW_QUEUE("NBCN Q", LMAC, 0x19, 0),
	[20] = MT7996_HW_QUEUE("FIXFID Q", LMAC, 0x1a, 0),
	[28] = MT7996_HW_QUEUE("RLS4 Q", PLE_CTRL, 0x7c, 0),
	[29] = MT7996_HW_QUEUE("RLS3 Q", PLE_CTRL, 0x7d, 0),
	[30] = MT7996_HW_QUEUE("RLS2 Q", PLE_CTRL, 0x7e, 0),
	[31] = MT7996_HW_QUEUE("RLS Q", PLE_CTRL, 0x7f, 0),
};

static const struct mt7996_hw_queue mt7996_pse_queues[32] = {
	[0] = MT7996_HW_QUEUE("CPU Q0", CPU, 0, 0),
	[1] = MT7996_HW_QUEUE("CPU Q1", CPU, 1, 0),
	[2] = MT7996_HW_QUEUE("CPU Q2", CPU, 2, 0),
	[3] = MT7996_HW_QUEUE("CPU Q3", CPU, 3, 0),
	[16] = MT7996_HW_QUEUE("LMAC Q", LMAC, 0, 0),
	[17] = MT7996_HW_QUEUE("MDP TX Q0", LMAC, 1, 0),
	[18] = MT7996_HW_QUEUE("MDP RX Q", LMAC, 2, 0),
	[19] = MT7996_HW_QUEUE("SEC TX Q0", LMAC, 3, 0),
	[20] = MT7996_HW_QUEUE("SEC RX Q", LMAC, 4, 0),
	[21] = MT7996_HW_QUEUE("SFD PARK Q", LMAC, 5, 0),
	[22] = MT7996_HW_QUEUE("MDP TXIOC Q0", LMAC, 6, 0),
	[23] = MT7996_HW_QUEUE("MDP RXIOC Q0", LMAC, 7, 0),
	[24] = MT7996_HW_QUEUE("MDP TX Q1", LMAC, 0x11, 0),
	[25] = MT7996_HW_QUEUE("SEC TX Q1", LMAC, 0x13, 0),
	[26] = MT7996_HW_QUEUE("MDP TXIOC Q1", LMAC, 0x16, 0),
	[27] = MT7996_HW_QUEUE("MDP RXIOC Q1", LMAC, 0x17, 0),
	[28] = MT7996_HW_QUEUE("CPU Q4", CPU, 4, 0),
	[31] = MT7996_HW_QUEUE("RLS Q", PLE_CTRL, 0x1f, 0),
};

static const struct mt7996_hw_queue mt7996_pse_queues_1[32] = {
	[0] = MT7996_HW_QUEUE("MDP TDPIOC Q0", LMAC, 0x08, 0),
	[1] = MT7996_HW_QUEUE("MDP RDPIOC Q0", LMAC, 0x09, 0),
	[2] = MT7996_HW_QUEUE("MDP TDPIOC Q1", LMAC, 0x18, 0),
	[3] = MT7996_HW_QUEUE("MDP RDPIOC Q1", LMAC, 0x19, 0),
	[4] = MT7996_HW_QUEUE("MDP TDPIOC Q2", LMAC, 0x28, 0),
	[5] = MT7996_HW_QUEUE("MDP RDPIOC Q2", LMAC, 0x29, 0),
	[7] = MT7996_HW_QUEUE("MDP RDPIOC Q3", LMAC, 0x39, 0),
	[8] = MT7996_HW_QUEUE("MDP TX Q2", LMAC, 0x21, 0),
	[9] = MT7996_HW_QUEUE("SEC TX Q2", LMAC, 0x23, 0),
	[10] = MT7996_HW_QUEUE("MDP TXIOC Q2", LMAC, 0x26, 0),
	[11] = MT7996_HW_QUEUE("MDP RXIOC Q2", LMAC, 0x27, 0),
	[15] = MT7996_HW_QUEUE("MDP RXIOC Q3", LMAC, 0x37, 0),
	[16] = MT7996_HW_QUEUE("HIF Q0", HIF, 0, 0),
	[17] = MT7996_HW_QUEUE("HIF Q1", HIF, 1, 0),
	[18] = MT7996_HW_QUEUE("HIF Q2", HIF, 2, 0),
	[19] = MT7996_HW_QUEUE("HIF Q3", HIF, 3, 0),
	[20] = MT7996_HW_QUEUE("HIF Q4", HIF, 4, 0),
	[21] = MT7996_HW_QUEUE("HIF Q5", HIF, 5, 0),
	[22] = MT7996_HW_QUEUE("HIF Q6", HIF, 6, 0),
	[23] = MT7996_HW_QUEUE("HIF Q7", HIF, 7, 0),
	[24] = MT7996_HW_QUEUE("HIF Q8", HIF, 8, 0),
	[25] = MT7996_HW_QUEUE("HIF Q9", HIF, 9, 0),
	[26] = MT7996_HW_QUEUE("HIF Q10", HIF, 10, 0),
	[27] = MT7996_HW_QUEUE("HIF Q11", HIF, 11, 0),
	[28] = MT7996_HW_QUEUE("HIF Q12", HIF, 12, 0),
	[29] = MT7996_HW_QUEUE("HIF Q13", HIF, 13, 0),
};

static void
mt7996_fl_queue_show(struct seq_file *s, struct mt7996_dev *dev, bool pse,
		     const struct mt7996_hw_queue *q, u16 wlan_idx)
{
	static DEFINE_SPINLOCK(lock);
	u32 val, fid, num;

	val = MT_FL_Q0_CTRL_EXECUTE |
	      u32_encode_bits(q->qid, MT_FL_Q0_CTRL_QID) |
	      u32_encode_bits(q->tgid, MT_FL_Q0_CTRL_TGID) |
	      u32_encode_bits(q->pid, MT_FL_Q0_CTRL_PID) |
	      u32_encode_bits(wlan_idx, MT_FL_Q0_CTRL_WLAN_IDX);

	spin_lock(&lock);
	mt76_wr(dev, pse ? MT_PSE_FL_Q0_CTRL : MT_FL_Q0_CTRL, val);
	fid = mt76_rr(dev, pse ? MT_PSE_FL_Q2_CTRL : MT_FL_Q2_CTRL);
	num = mt76_rr(dev, pse ? MT_PSE_FL_Q3_CTRL : MT_FL_Q3_CTRL);
	spin_unlock(&lock);

	seq_printf(s, "tail/head fid 0x%04x/0x%04x, packets %u",
		   u32_get_bits(fid, MT_FL_Q2_CTRL_TAIL_FID),
		   u32_get_bits(fid, MT_FL_Q2_CTRL_HEAD_FID),
		   u32_get_bits(num, MT_FL_Q3_CTRL_PKT_NUM));
}

static void
mt7996_fl_queues_show(struct seq_file *s, struct mt7996_dev *dev, bool pse,
		      const struct mt7996_hw_queue *queues, unsigned long empty)
{
	unsigned int i;

	for_each_clear_bit(i, &empty, 32) {
		if (!queues[i].name)
			continue;

		seq_printf(s, "\t%s: ", queues[i].name);
		mt7996_fl_queue_show(s, dev, pse, &queues[i], 0);
		seq_puts(s, "\n");
	}
}

static void
mt7996_freepg_show(struct seq_file *s, u32 cnt, u32 head_tail)
{
	seq_printf(s, "\tfree pages 0x%04x, free for all 0x%04x, head/tail 0x%04x/0x%04x\n",
		   u32_get_bits(cnt, MT_FREEPG_CNT_FREE),
		   u32_get_bits(cnt, MT_FREEPG_CNT_FFA),
		   u32_get_bits(head_tail, MT_FREEPG_HEAD_TAIL_HEAD),
		   u32_get_bits(head_tail, MT_FREEPG_HEAD_TAIL_TAIL));
}

static void
mt7996_pg_group_show(struct seq_file *s, const char *name, u32 group, u32 info)
{
	seq_printf(s, "\t%s group: max/min quota 0x%04x/0x%04x, used/reserved 0x%04x/0x%04x\n",
		   name, u32_get_bits(group, MT_PG_GROUP_MAX_QUOTA),
		   u32_get_bits(group, MT_PG_GROUP_MIN_QUOTA),
		   u32_get_bits(info, MT_PG_INFO_SRC_CNT),
		   u32_get_bits(info, MT_PG_INFO_RSV_CNT));
}

static unsigned int
mt7996_ple_sta_cr_num(struct mt7996_dev *dev)
{
	return is_mt7996(&dev->mt76) ? 34 : 17;
}

static unsigned int
mt7996_ple_sta_cr(struct mt7996_dev *dev, unsigned int n)
{
	/* MT7992 and MT7990 keep the last station group in the
	 * extension register that follows the first 32 groups
	 */
	if (!is_mt7996(&dev->mt76) && n == mt7996_ple_sta_cr_num(dev) - 1)
		return 32;

	return n;
}

static void
mt7996_sta_hw_queue_read(void *data, struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_vif *mvif = msta->vif;
	struct ieee80211_link_sta *link_sta;
	struct seq_file *s = data;
	unsigned int link_id;

	rcu_read_lock();

	for_each_sta_active_link(sta, link_sta, link_id) {
		struct mt7996_sta_link *msta_link;
		struct mt76_vif_link *mlink;
		struct mt7996_phy *phy;
		unsigned int cr;
		u16 wlan_idx;
		u8 ac;

		mlink = rcu_dereference(mvif->mt76.link[link_id]);
		if (!mlink)
			continue;

		phy = mt7996_vif_link_phy(container_of(mlink,
						       struct mt7996_vif_link,
						       mt76));
		if (!phy)
			continue;

		msta_link = mt7996_sta_link(msta, link_id);
		if (!msta_link)
			continue;

		wlan_idx = msta_link->wcid.idx;
		cr = mt7996_ple_sta_cr(phy->dev, wlan_idx / 32);
		for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
			struct mt7996_hw_queue q = {
				.pid = MT_QUEUE_PORT_LMAC,
				.qid = ac,
			};

			if (mt76_rr(phy->dev, MT_PLE_AC_QEMPTY(ac, cr)) &
			    BIT(wlan_idx % 32))
				continue;

			seq_printf(s, "\tSTA %pM wcid %u AC%u%u: ", sta->addr,
				   wlan_idx, mlink->wmm_idx, ac);
			mt7996_fl_queue_show(s, phy->dev, false, &q, wlan_idx);
			seq_puts(s, "\n");
		}
	}

	rcu_read_unlock();
}

static int
mt7996_hw_queues_show(struct seq_file *s, void *data)
{
	struct mt7996_dev *dev = s->private;

	seq_puts(s, "PLE page info:\n");
	mt7996_freepg_show(s, mt76_rr(dev, MT_PLE_FREEPG_CNT),
			   mt76_rr(dev, MT_PLE_FREEPG_HEAD_TAIL));
	mt7996_pg_group_show(s, "HIF", mt76_rr(dev, MT_PLE_PG_HIF_GROUP),
			     mt76_rr(dev, MT_PLE_HIF_PG_INFO));

	seq_puts(s, "PLE non-empty queue info:\n");
	mt7996_fl_queues_show(s, dev, false, mt7996_ple_queues,
			      mt76_rr(dev, MT_FL_Q_EMPTY));
	ieee80211_iterate_stations_atomic(dev->mphy.hw,
					  mt7996_sta_hw_queue_read, s);

	seq_puts(s, "PSE non-empty queue info:\n");
	mt7996_fl_queues_show(s, dev, true, mt7996_pse_queues,
			      mt76_rr(dev, MT_PSE_QUEUE_EMPTY));
	mt7996_fl_queues_show(s, dev, true, mt7996_pse_queues_1,
			      mt76_rr(dev, MT_PSE_QUEUE_EMPTY_1));

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(mt7996_hw_queues);

static int
mt7996_xmit_queues_show(struct seq_file *file, void *data)
{
	struct mt7996_dev *dev = file->private;
	struct mt7996_phy *phy;
	struct {
		struct mt76_queue *q;
		char *queue;
	} queue_map[] = {
		{ dev->mphy.q_tx[MT_TXQ_BE],	 "  MAIN0"  },
		{ NULL,				 "  MAIN1"  },
		{ NULL,				 "  MAIN2"  },
		{ dev->mt76.q_mcu[MT_MCUQ_WM],	 "  MCUWM"  },
		{ dev->mt76.q_mcu[MT_MCUQ_WA],	 "  MCUWA"  },
		{ dev->mt76.q_mcu[MT_MCUQ_FWDL], "MCUFWDL" },
	};
	int i;

	phy = mt7996_phy2(dev);
	if (phy)
		queue_map[1].q = phy->mt76->q_tx[MT_TXQ_BE];

	phy = mt7996_phy3(dev);
	if (phy)
		queue_map[2].q = phy->mt76->q_tx[MT_TXQ_BE];

	seq_puts(file, "     queue | hw-queued |      head |      tail |\n");
	for (i = 0; i < ARRAY_SIZE(queue_map); i++) {
		struct mt76_queue *q = queue_map[i].q;

		if (!q)
			continue;

		seq_printf(file, "   %s | %9d | %9d | %9d |\n",
			   queue_map[i].queue, q->queued, q->head,
			   q->tail);
	}

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(mt7996_xmit_queues);

static int
mt7996_twt_stats(struct seq_file *s, void *data)
{
	struct mt7996_dev *dev = dev_get_drvdata(s->private);
	struct mt7996_twt_flow *iter;

	mutex_lock(&dev->mt76.mutex);

	seq_puts(s, "     wcid |       id |    flags |      exp | mantissa");
	seq_puts(s, " | duration |            tsf |\n");
	list_for_each_entry(iter, &dev->twt_list, list)
		seq_printf(s,
			   "%9d | %8d | %5c%c%c%c | %8d | %8d | %8d | %14lld |\n",
			   iter->wcid, iter->id,
			   iter->sched ? 's' : 'u',
			   iter->protection ? 'p' : '-',
			   iter->trigger ? 't' : '-',
			   iter->flowtype ? '-' : 'a',
			   iter->exp, iter->mantissa,
			   iter->duration, iter->tsf);

	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

/* The index of RF registers use the generic regidx, combined with two parts:
 * WF selection [31:24] and offset [11:0].
 */
static int
mt7996_rf_regval_get(void *data, u64 *val)
{
	struct mt7996_dev *dev = data;
	u32 regval;
	int ret;

	ret = mt7996_mcu_rf_regval(dev, dev->mt76.debugfs_reg, &regval, false);
	if (ret)
		return ret;

	*val = regval;

	return 0;
}

static int
mt7996_rf_regval_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;
	u32 val32 = val;

	return mt7996_mcu_rf_regval(dev, dev->mt76.debugfs_reg, &val32, true);
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_rf_regval, mt7996_rf_regval_get,
			 mt7996_rf_regval_set, "0x%08llx\n");

/* WA_PARAM QUERY statistics that WA prints to its log (firmware build
 * 20260721): 0x16 tx MSDU drop reasons (RED, AC tail drop, admission
 * control, SDO, ...), 0x20 BSS table, 0x21 rule-driver and tx block state,
 * 0x22 WFDMA ring and rule-driver counters, 0x23 packet-trace config, 0x25
 * tx block cache. Enable fw_debug_wa first and read the "WA:" lines in the
 * kernel log.
 */
static int
mt7996_wa_query_set(void *data, u64 val)
{
	struct mt7996_dev *dev = data;

	switch (val) {
	case 0x16:
	case 0x20:
	case 0x21:
	case 0x22:
	case 0x23:
	case 0x25:
		break;
	default:
		return -EINVAL;
	}

	if (!mt7996_has_wa(dev))
		return -EOPNOTSUPP;

	return mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(QUERY), val, 0, 0);
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_wa_query, NULL, mt7996_wa_query_set, "%lld\n");

/* Per-band, per-AC cap on the card's tx queue, in PLE pages (WA EXT
 * PKT_BUDGET_CTRL, "AC tail drop"; MediaTek's mt76 sends the same command
 * for WMM packet budget control). Write "<band> <vo> <vi> <be> <bk>"; 0 for
 * an AC means no cap (the firmware then uses its whole buffer, 7586 pages).
 * Frames above the cap are dropped by WA ("Due to ac tail drop").
 */
static ssize_t
mt7996_ac_queue_cap_write(struct file *file, const char __user *ubuf,
			  size_t count, loff_t *ppos)
{
	struct mt7996_dev *dev = file->private_data;
	struct {
		u8 bss_idx;
		u8 queue_num;
		__le16 wlan_idx;
		u8 band_idx;
		u8 __rsv[3];
		struct {
			__le16 low;
			__le16 up;
		} __packed bound[5];
	} __packed req = {
		.bss_idx = 0xff,
		.queue_num = 5,
		.wlan_idx = cpu_to_le16(0xffff),
	};
	unsigned int band, cap[IEEE80211_NUM_ACS];
	char buf[64];
	int i, ret;

	if (!mt7996_has_wa(dev))
		return -EOPNOTSUPP;
	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	if (sscanf(buf, "%u %u %u %u %u", &band, &cap[IEEE80211_AC_VO],
		   &cap[IEEE80211_AC_VI], &cap[IEEE80211_AC_BE],
		   &cap[IEEE80211_AC_BK]) != 5 || band > MT_BAND2)
		return -EINVAL;

	req.band_idx = band;
	for (i = 0; i < ARRAY_SIZE(req.bound); i++)
		req.bound[i].up = cpu_to_le16(0xffff);
	for (i = 0; i < IEEE80211_NUM_ACS; i++) {
		if (cap[i] > 0xfffe)
			return -EINVAL;
		if (cap[i])
			req.bound[mt76_connac_lmac_mapping(i)].up = cpu_to_le16(cap[i]);
	}

	ret = mt76_mcu_send_msg(&dev->mt76, MCU_WA_EXT_CMD(PKT_BUDGET_CTRL),
				&req, sizeof(req), true);

	return ret ? ret : count;
}

static const struct file_operations fops_ac_queue_cap = {
	.write = mt7996_ac_queue_cap_write,
	.open = simple_open,
	.llseek = default_llseek,
};

/* WA packet trace in its tx path (hif_Txd, every data frame, offloaded ones
 * included): write "<rules> <ethertype> <wcid>" to log each matching frame
 * as "ether_type = .., token_id = .., rule_match = .." in WA's log, or "off".
 * rules: bit 0 the given ethertype, bit 1 ARP, bit 2 EAPOL, bit 3 also look
 * behind a VLAN tag; wcid 0xffff = every station.
 */
static ssize_t
mt7996_wa_trace_write(struct file *file, const char __user *ubuf,
		      size_t count, loff_t *ppos)
{
#define WA_TRACE_MODE		0x28
#define WA_TRACE_RULE		0x2a
#define WA_TRACE_WCID		0x2b
	struct mt7996_dev *dev = file->private_data;
	unsigned int rules, ethertype, wcid;
	char buf[48];
	int ret;

	if (!mt7996_has_wa(dev))
		return -EOPNOTSUPP;
	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	if (sysfs_streq(buf, "off")) {
		ret = mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(SET),
					WA_TRACE_MODE, 0, 0);
		return ret ? ret : count;
	}

	if (sscanf(buf, "%i %i %i", &rules, &ethertype, &wcid) != 3 ||
	    ethertype > 0xffff || wcid > 0xffff)
		return -EINVAL;

	ret = mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(SET), WA_TRACE_RULE,
				rules, ethertype);
	if (!ret)
		ret = mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(SET),
					WA_TRACE_WCID, wcid, 0);
	if (!ret)
		ret = mt7996_mcu_wa_cmd(dev, MCU_WA_PARAM_CMD(SET),
					WA_TRACE_MODE, 2, 0);

	return ret ? ret : count;
}

static const struct file_operations fops_wa_trace = {
	.write = mt7996_wa_trace_write,
	.open = simple_open,
	.llseek = default_llseek,
};

/* the per-packet tx/rx counters of tx_drop_stats / rx_drop_stats: 1 counts
 * from now on, 0 stops (zero cost while off); drop counters always count
 */
static int mt7996_count_packets_set(void *data, u64 val)
{
	if (val > 1)
		return -EINVAL;

	if (val)
		static_branch_enable(&mt76_pkt_stats_key);
	else
		static_branch_disable(&mt76_pkt_stats_key);

	return 0;
}

static int mt7996_count_packets_get(void *data, u64 *val)
{
	*val = static_key_enabled(&mt76_pkt_stats_key);

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(fops_count_packets, mt7996_count_packets_get,
			 mt7996_count_packets_set, "%llu\n");

static int mt7996_tx_drop_stats_show(struct seq_file *s, void *data)
{
	static const char * const names[MT_TX_DEBUG_STATS_MAX] = {
		[MT_TX_FROM_MAC80211] = "mt76_tx (no txq)",
		[MT_TX_TO_HW] = "to hw",
		[MT_TX_DROP_IN_TESTMODE] = "drop: in testmode",
		[MT_TX_DROP_STOPPED_QUEUE] = "drop: stopped queue",
		[MT_TX_DROP_RESET_STATE] = "drop: reset state",
		[MT_TX_DROP_GET_TXWI_FAIL] = "drop: no txwi",
		[MT_TX_DROP_DMA_FAIL] = "drop: dma map",
		[MT_TX_DROP_AGG_EXCEEDED] = "drop: too many frags",
		[MT_TX_DROP_RING_FULL] = "drop: ring full",
		[MT_TX_DROP_GET_TOKEN_FAIL] = "drop: no token",
	};
	struct mt7996_dev *dev = s->private;
	int i, b;

	seq_printf(s, "%-24s", "");
	for (b = 0; b < __MT_MAX_BAND; b++)
		seq_printf(s, "%12s%d", "band", b);
	seq_puts(s, "\n");
	for (i = 0; i < MT_TX_DEBUG_STATS_MAX; i++) {
		seq_printf(s, "%-24s", names[i]);
		for (b = 0; b < __MT_MAX_BAND; b++) {
			struct mt76_phy *mphy = dev->mt76.phys[b];

			seq_printf(s, "%13u", mphy ? mphy->tx_dbg_stats.data[i] : 0);
		}
		seq_puts(s, "\n");
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_tx_drop_stats);

static int mt7996_rx_drop_stats_show(struct seq_file *s, void *data)
{
	static const char * const phy_names[MT_RX_DEBUG_STATS_PER_PHY_MAX] = {
		[MT_RX_FROM_HW] = "from hw",
		[MT_RX_TO_MAC80211] = "to mac80211",
		[MT_RX_DROP_RXD_ERR] = "drop: bad rxd",
		[MT_RX_DROP_STATE_ERR] = "drop: phy not running",
	};
	static const char * const q_names[MT_RX_DEBUG_STATS_PER_Q_MAX] = {
		[MT_RX_DROP_DMAD_RRO_REPEAT] = "rro repeat",
		[MT_RX_DROP_DMAD_RRO_OLDPKT] = "rro old packet",
		[MT_RX_DROP_DMAD_RRO_PN_CHK_FAIL] = "rro pn check",
		[MT_RX_DROP_DMAD_HW_DROP] = "hw drop flag",
		[MT_RX_DROP_DMAD_TOKEN_NOT_FOUND] = "token not found",
		[MT_RX_DROP_DMAD_GET_TOKEN_FAIL] = "no rx token",
		[MT_RX_DROP_DMAD_GET_RXWI_FAIL] = "no rxwi",
		[MT_RX_DROP_FRAG] = "fragment",
		[MT_RX_DROP_BUILD_SKB_FAIL] = "build skb",
	};
	struct mt7996_dev *dev = s->private;
	int i, b;

	seq_printf(s, "%-24s", "");
	for (b = 0; b < __MT_MAX_BAND; b++)
		seq_printf(s, "%12s%d", "band", b);
	seq_puts(s, "\n");
	for (i = 0; i < MT_RX_DEBUG_STATS_PER_PHY_MAX; i++) {
		seq_printf(s, "%-24s", phy_names[i]);
		for (b = 0; b < __MT_MAX_BAND; b++) {
			struct mt76_phy *mphy = dev->mt76.phys[b];

			seq_printf(s, "%13u", mphy ? mphy->rx_dbg_stats.data[i] : 0);
		}
		seq_puts(s, "\n");
	}

	seq_puts(s, "\nrx queue drops (by hw ring index):\n");
	for (b = 0; b < __MT_RXQ_MAX; b++) {
		struct mt76_queue *q = &dev->mt76.q_rx[b];
		bool any = false;

		if (!q->ndesc)
			continue;
		for (i = 0; i < MT_RX_DEBUG_STATS_PER_Q_MAX; i++)
			any |= !!q->rx_drop[i];
		if (!any)
			continue;
		seq_printf(s, "ring %u:", q->hw_idx);
		for (i = 0; i < MT_RX_DEBUG_STATS_PER_Q_MAX; i++)
			if (q->rx_drop[i])
				seq_printf(s, " %s %u;", q_names[i], q->rx_drop[i]);
		seq_puts(s, "\n");
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_rx_drop_stats);

/* The hardware RRO's own counters (MediaTek's rro_mib), in the order of
 * the WF_RRO_TOP statistic registers.
 */
static int mt7996_rro_stats_show(struct seq_file *s, void *data)
{
	static const char * const names[MT_RRO_STATISTIC_NUM] = {
		"step_one", "repeat", "old_pkt", "within", "surpass", "bar",
		"surpass_big_gap", "disconnect", "invalid",
		"timeout_step_one", "timeout_flush_all", "buf_ran_out",
	};
	struct mt7996_dev *dev = s->private;
	int i;

	for (i = 0; i < MT_RRO_STATISTIC_NUM; i++)
		seq_printf(s, "%-18s %u\n", names[i],
			   mt76_rr(dev, MT_RRO_STATISTIC(i)));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_rro_stats);

/* One BA session entry of the hardware RRO: write the session id to
 * rro_session_id, then read rro_session.
 */
static int mt7996_rro_session_show(struct seq_file *s, void *data)
{
	struct mt7996_dev *dev = s->private;
	u16 sid = READ_ONCE(dev->rro_dbg_sid);
	u32 dw0, dw1;

	mutex_lock(&dev->mt76.mutex);
	mt76_wr(dev, MT_RRO_DBG_RD_CTRL, MT_RRO_DBG_RD_EXEC |
		FIELD_PREP(MT_RRO_DBG_RD_ADDR, MT_RRO_BA_DBG_ADDR(sid)));
	dw0 = mt76_rr(dev, MT_RRO_DBG_RDAT_DW(sid & 1 ? 2 : 0));
	dw1 = mt76_rr(dev, MT_RRO_DBG_RDAT_DW(sid & 1 ? 3 : 1));
	mutex_unlock(&dev->mt76.mutex);

	seq_printf(s, "session %u: %08x %08x\n", sid, dw0, dw1);
	seq_printf(s, "ack_sn %u last_in_sn %u win_sz %lu\n",
		   (u32)FIELD_GET(MT_RRO_BA_ACK_SN, dw0),
		   (u32)FIELD_GET(MT_RRO_BA_LAST_IN_SN, dw0),
		   FIELD_GET(MT_RRO_BA_WIN_SZ, dw0));
	seq_printf(s, "sat %d bn %d bc %d bd %d cn %d\n",
		   !!(dw0 & MT_RRO_BA_SAT), !!(dw0 & MT_RRO_BA_BN),
		   !!(dw0 & MT_RRO_BA_BC), !!(dw0 & MT_RRO_BA_BD),
		   !!(dw0 & MT_RRO_BA_CN));
	seq_printf(s, "within_cnt %lu to_sel %lu last_in_rxtime %lu\n",
		   FIELD_GET(MT_RRO_BA_WITHIN_CNT, dw1),
		   FIELD_GET(MT_RRO_BA_TO_SEL, dw1),
		   FIELD_GET(MT_RRO_BA_LAST_IN_RXTIME, dw1));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_rro_session);

/* Hardware pointers of every WFDMA ring, host side and firmware side
 * (MediaTek's tr_info). All blocks share one layout: interrupt status and
 * mask at 0x200/0x204, GLO_CFG at 0x208, tx ring n at 0x300 + 0x10 n and
 * rx ring n at 0x500 + 0x10 n (base, count, CPU index, DMA index).
 */
static void
mt7996_dma_ring_show(struct seq_file *s, struct mt7996_dev *dev,
		     const char *name, u32 addr, bool rx)
{
	u32 base = mt76_rr(dev, addr), ctrl1 = mt76_rr(dev, addr + 4);
	u32 cidx = mt76_rr(dev, addr + 8), didx = mt76_rr(dev, addr + 12);
	u32 cnt = ctrl1, queued;

	if (rx) {
		cnt &= 0xfff;
		cidx &= 0xfff;
		didx &= 0xfff;
	}
	/* an unused ring keeps its reset count but has no base */
	if (!base)
		return;

	if (rx)
		queued = didx > cidx ? didx - cidx - 1 : didx - cidx + cnt - 1;
	else
		queued = cidx >= didx ? cidx - didx : cidx - didx + cnt;

	seq_printf(s, "%-14s %08x %08x %5u %5u %5u\n", name, base, ctrl1,
		   cidx, didx, cnt ? queued % cnt : 0);
}

static void
mt7996_dma_blk_show(struct seq_file *s, struct mt7996_dev *dev,
		    const char *blk, u32 base, int ntx, int nrx,
		    const char * const *tx_names, const char * const *rx_names)
{
	u32 glo = mt76_rr(dev, base + 0x208);
	char name[16];
	int i;

	seq_printf(s, "%s: int %08x mask %08x glo_cfg %08x tx en/busy %d/%d rx en/busy %d/%d\n",
		   blk, mt76_rr(dev, base + 0x200), mt76_rr(dev, base + 0x204),
		   glo, !!(glo & BIT(0)), !!(glo & BIT(1)), !!(glo & BIT(2)),
		   !!(glo & BIT(3)));
	for (i = 0; i < ntx; i++) {
		snprintf(name, sizeof(name), "t%d%s%s", i,
			 tx_names && tx_names[i] ? ":" : "",
			 tx_names && tx_names[i] ? tx_names[i] : "");
		mt7996_dma_ring_show(s, dev, name, base + 0x300 + i * 0x10, false);
	}
	for (i = 0; i < nrx; i++) {
		snprintf(name, sizeof(name), "r%d%s%s", i,
			 rx_names && rx_names[i] ? ":" : "",
			 rx_names && rx_names[i] ? rx_names[i] : "");
		mt7996_dma_ring_show(s, dev, name, base + 0x500 + i * 0x10, true);
	}
}

static int mt7996_dma_rings_show(struct seq_file *s, void *data)
{
	/* ring roles of mt7996 with WA, from MediaTek's tr_info */
	static const char * const host_tx[23] = {
		[16] = "fwdl", [17] = "cmd-wm", [18] = "txd0-wa",
		[19] = "txd1-wa", [20] = "cmd-wa", [21] = "txd2-wa",
		[22] = "txd3-wa",
	};
	static const char * const host_rx[13] = {
		"event-wm", "event-wa", "txfree0-wa", "txfree1-wa", "data0",
		"data1", "buf1", "txfree1", "buf0", "txfree0", "msdu-pg0",
		"msdu-pg1", "msdu-pg2",
	};
	static const char * const mcu_tx[7] = {
		"event-wm", "event-wa", "txfree0-wa", "txfree1-wa", "txd-wm",
		"txcmd-wm", "txd-wa",
	};
	static const char * const mcu_rx[11] = {
		"fwdl", "cmd-wm", "txd0-wa", "txd1-wa", "cmd-wa", "data0-wm",
		"txfree-wm", "spl-wm", "txfree-wa", "data1-wm", "txd2-wa",
	};
	static const char * const mem_names[2] = { "wm2wa", "wa2wm" };
	struct mt7996_dev *dev = s->private;
	bool named = is_mt7996(&dev->mt76) && mt7996_has_wa(dev);

	seq_puts(s, "ring           base     ctrl1     cidx  didx queued\n");
	mt7996_dma_blk_show(s, dev, "host", MT_WFDMA0_BASE, 23, 13,
			    named ? host_tx : NULL, named ? host_rx : NULL);
	if (dev->hif2)
		mt7996_dma_blk_show(s, dev, "host pcie1", MT_WFDMA0_PCIE1_BASE,
				    23, 13, named ? host_tx : NULL,
				    named ? host_rx : NULL);
	if (mt7996_has_hwrro(dev)) {
		seq_puts(s, "rro:\n");
		mt7996_dma_ring_show(s, dev, "ind-cmd",
				     MT_RRO_IND_CMD_0_CTRL0, true);
		mt7996_dma_ring_show(s, dev, "rx-ring-ap0",
				     MT_RRO_TOP(0x650), true);
	}
	mt7996_dma_blk_show(s, dev, "mcu", 0x54000000, 7, 11,
			    named ? mcu_tx : NULL, named ? mcu_rx : NULL);
	mt7996_dma_blk_show(s, dev, "mem", 0x58000000, 2, 2,
			    mem_names, mem_names);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_dma_rings);

/* Where the WM or WA core is, without a crash: ten samples of its current
 * PC, then its 32-entry PC and LR (branch) logs with the write index, as
 * MediaTek's fw_wm_info / fw_wa_info. WM's recording pauses while the logs
 * are read unless WM is in an exception, as for the coredump. WA's is read
 * running: its exception count is not known here, and resuming the
 * recording of a crashed core would overwrite its history.
 */
static void mt7996_fw_pc_show(struct seq_file *s, struct mt7996_dev *dev,
			      u8 type)
{
	u32 ofs = type == MT7996_RAM_TYPE_WA ?
		  MT_MCU_WA_EXCP_BASE - MT_MCU_WM_EXCP_BASE : 0;
	u32 assert_cnt = 0, pc_ctrl, lr_ctrl, pc[32], lr[32];
	bool pause = false;
	int i;

	mutex_lock(&dev->dump_mutex);

	if (type == MT7996_RAM_TYPE_WM) {
		assert_cnt = mt76_rr(dev, MT_FW_ASSERT_CNT);
		pause = !assert_cnt;
		seq_printf(s, "wm state %s (exception count %u)\n",
			   assert_cnt ? "exception" : "normal", assert_cnt);
	}

	mt76_wr(dev, MT_CONN_DBG_CTL_OUT_SEL, type);
	mt76_wr(dev, MT_CONN_DBG_CTL_PC_LOG_SEL, 0x3f);
	seq_puts(s, "pc now:");
	for (i = 0; i < 10; i++)
		seq_printf(s, " %08x", mt76_rr(dev, MT_CONN_DBG_CTL_PC_LOG));
	seq_puts(s, "\n");
	/* back to WM, the coredump's selection */
	mt76_wr(dev, MT_CONN_DBG_CTL_OUT_SEL, MT7996_RAM_TYPE_WM);

	if (pause) {
		mt76_clear(dev, MT_MCU_WM_EXCP_PC_CTRL + ofs, BIT(0));
		mt76_clear(dev, MT_MCU_WM_EXCP_LR_CTRL + ofs, BIT(0));
	}
	pc_ctrl = mt76_rr(dev, MT_MCU_WM_EXCP_PC_CTRL + ofs);
	lr_ctrl = mt76_rr(dev, MT_MCU_WM_EXCP_LR_CTRL + ofs);
	for (i = 0; i < 32; i++) {
		pc[i] = mt76_rr(dev, MT_MCU_WM_EXCP_PC_LOG + ofs + i * 4);
		lr[i] = mt76_rr(dev, MT_MCU_WM_EXCP_LR_LOG + ofs + i * 4);
	}
	if (pause) {
		mt76_set(dev, MT_MCU_WM_EXCP_PC_CTRL + ofs, BIT(0));
		mt76_set(dev, MT_MCU_WM_EXCP_LR_CTRL + ofs, BIT(0));
	}

	mutex_unlock(&dev->dump_mutex);

	seq_printf(s, "pc log ctrl %08x idx %lu:", pc_ctrl,
		   FIELD_GET(MT_MCU_EXCP_CTRL_IDX, pc_ctrl));
	for (i = 0; i < 32; i++)
		seq_printf(s, "%s%08x", i % 8 ? " " : "\n ", pc[i]);
	seq_printf(s, "\nlr log ctrl %08x idx %lu:", lr_ctrl,
		   FIELD_GET(MT_MCU_EXCP_CTRL_IDX, lr_ctrl));
	for (i = 0; i < 32; i++)
		seq_printf(s, "%s%08x", i % 8 ? " " : "\n ", lr[i]);
	seq_puts(s, "\n");
}

static int mt7996_fw_pc_wm_show(struct seq_file *s, void *data)
{
	mt7996_fw_pc_show(s, s->private, MT7996_RAM_TYPE_WM);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_fw_pc_wm);

static int mt7996_fw_pc_wa_show(struct seq_file *s, void *data)
{
	mt7996_fw_pc_show(s, s->private, MT7996_RAM_TYPE_WA);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7996_fw_pc_wa);

int mt7996_init_debugfs(struct mt7996_dev *dev)
{
	struct dentry *dir;

	dir = mt76_register_debugfs_fops(&dev->mphy, NULL);

	debugfs_create_file("hw-queues", 0400, dir, dev,
			    &mt7996_hw_queues_fops);
	debugfs_create_file("xmit-queues", 0400, dir, dev,
			    &mt7996_xmit_queues_fops);
	debugfs_create_file("tx_stats", 0400, dir, dev, &mt7996_tx_stats_fops);
	debugfs_create_file("sys_recovery", 0600, dir, dev,
			    &mt7996_sys_recovery_ops);
	debugfs_create_file("fw_debug_wm", 0600, dir, dev, &fops_fw_debug_wm);
	debugfs_create_file("fw_debug_wa", 0600, dir, dev, &fops_fw_debug_wa);
	debugfs_create_file("fw_debug_module", 0600, dir, dev, &fops_fw_debug_module);
	debugfs_create_file("fw_debug_level", 0600, dir, dev, &fops_fw_debug_level);
	debugfs_create_file_unsafe("wa_query", 0200, dir, dev, &fops_wa_query);
	debugfs_create_file("ac_queue_cap", 0200, dir, dev, &fops_ac_queue_cap);
	debugfs_create_file("airtime_fairness", 0600, dir, dev, &fops_atf);
	debugfs_create_file("sr_enhanced", 0200, dir, dev, &fops_sr_enhanced);
	debugfs_create_file("sr_stats", 0600, dir, dev, &fops_sr_stats);
	debugfs_create_file("scs", 0600, dir, dev, &fops_scs);
	debugfs_create_file("mu", 0600, dir, dev, &fops_mu);
	debugfs_create_file("amsdu_algo", 0200, dir, dev, &fops_amsdu_algo);
	debugfs_create_file("amsdu_para", 0200, dir, dev, &fops_amsdu_para);
	debugfs_create_file("punct", 0600, dir, dev, &fops_punct);
	debugfs_create_file("tx_drop_stats", 0400, dir, dev, &mt7996_tx_drop_stats_fops);
	debugfs_create_file("rx_drop_stats", 0400, dir, dev, &mt7996_rx_drop_stats_fops);
	debugfs_create_file("count_packets", 0600, dir, dev, &fops_count_packets);
	debugfs_create_file("dma_rings", 0400, dir, dev, &mt7996_dma_rings_fops);
	debugfs_create_file("fw_pc_wm", 0400, dir, dev, &mt7996_fw_pc_wm_fops);
	if (is_mt7996(&dev->mt76) && mt7996_has_wa(dev))
		debugfs_create_file("fw_pc_wa", 0400, dir, dev,
				    &mt7996_fw_pc_wa_fops);
	if (mt7996_has_hwrro(dev)) {
		debugfs_create_file("rro_stats", 0400, dir, dev,
				    &mt7996_rro_stats_fops);
		debugfs_create_u16("rro_session_id", 0600, dir,
				   &dev->rro_dbg_sid);
		debugfs_create_file("rro_session", 0400, dir, dev,
				    &mt7996_rro_session_fops);
	}
	debugfs_create_file("wa_trace", 0200, dir, dev, &fops_wa_trace);
	debugfs_create_file("fw_debug_bin", 0600, dir, dev, &fops_fw_debug_bin);
	/* TODO: wm fw cpu utilization */
	debugfs_create_file("fw_util_wa", 0400, dir, dev,
			    &mt7996_fw_util_wa_fops);
	debugfs_create_file("implicit_txbf", 0600, dir, dev,
			    &fops_implicit_txbf);
	debugfs_create_devm_seqfile(dev->mt76.dev, "twt_stats", dir,
				    mt7996_twt_stats);
	debugfs_create_file("rf_regval", 0600, dir, dev, &fops_rf_regval);

	debugfs_create_u32("dfs_hw_pattern", 0400, dir, &dev->hw_pattern);
	debugfs_create_file("radar_trigger", 0200, dir, dev,
			    &fops_radar_trigger);
	debugfs_create_devm_seqfile(dev->mt76.dev, "rdd_monitor", dir,
				    mt7996_rdd_monitor);

	dev->debugfs_dir = dir;

	return 0;
}

static void
mt7996_debugfs_write_fwlog(struct mt7996_dev *dev, const void *hdr, int hdrlen,
			   const void *data, int len)
{
	static DEFINE_SPINLOCK(lock);
	unsigned long flags;
	void *dest;

	spin_lock_irqsave(&lock, flags);
	dest = relay_reserve(dev->relay_fwlog, hdrlen + len + 4);
	if (dest) {
		*(u32 *)dest = hdrlen + len;
		dest += 4;

		if (hdrlen) {
			memcpy(dest, hdr, hdrlen);
			dest += hdrlen;
		}

		memcpy(dest, data, len);
		relay_flush(dev->relay_fwlog);
	}
	spin_unlock_irqrestore(&lock, flags);
}

void mt7996_debugfs_rx_fw_monitor(struct mt7996_dev *dev, const void *data, int len)
{
	struct {
		__le32 magic;
		u8 version;
		u8 _rsv;
		__le16 serial_id;
		__le32 timestamp;
		__le16 msg_type;
		__le16 len;
	} hdr = {
		.version = 0x1,
		.magic = cpu_to_le32(FW_BIN_LOG_MAGIC),
		.msg_type = cpu_to_le16(PKT_TYPE_RX_FW_MONITOR),
	};

	if (!dev->relay_fwlog)
		return;

	hdr.serial_id = cpu_to_le16(dev->fw_debug_seq++);
	hdr.timestamp = cpu_to_le32(mt76_rr(dev, MT_LPON_FRCR(0)));
	hdr.len = *(__le16 *)data;
	mt7996_debugfs_write_fwlog(dev, &hdr, sizeof(hdr), data, len);
}

bool mt7996_debugfs_rx_log(struct mt7996_dev *dev, const void *data, int len)
{
	if (get_unaligned_le32(data) != FW_BIN_LOG_MAGIC)
		return false;

	if (dev->relay_fwlog)
		mt7996_debugfs_write_fwlog(dev, NULL, 0, data, len);

	return true;
}

#ifdef CONFIG_MAC80211_DEBUGFS
/** per-station debugfs **/

static int
mt7996_queues_show(struct seq_file *s, void *data)
{
	struct ieee80211_sta *sta = s->private;

	mt7996_sta_hw_queue_read(s, sta);

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(mt7996_queues);

void mt7996_sta_add_debugfs(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, struct dentry *dir)
{
	debugfs_create_file("hw-queues", 0400, dir, sta, &mt7996_queues_fops);
}

static ssize_t mt7996_link_sta_fixed_rate_set(struct file *file,
					      const char __user *user_buf,
					      size_t count, loff_t *ppos)
{
#define SHORT_PREAMBLE 0
#define LONG_PREAMBLE 1
	struct ieee80211_link_sta *link_sta = file->private_data;
	struct mt7996_sta *msta = (struct mt7996_sta *)link_sta->sta->drv_priv;
	struct mt7996_sta_link *msta_link;
	struct mt7996_phy *link_phy = NULL;
	struct mt76_vif_link *mlink;
	struct ra_rate phy = {};
	struct mt7996_dev *dev;
	char buf[100];
	int ret;
	u16 gi, ltf;

	rcu_read_lock();
	mlink = rcu_dereference(msta->vif->mt76.link[link_sta->link_id]);
	if (mlink)
		link_phy = mt7996_vif_link_phy(container_of(mlink,
							    struct mt7996_vif_link,
							    mt76));
	rcu_read_unlock();

	if (!link_phy)
		return -EINVAL;

	if (count >= sizeof(buf))
		return -EINVAL;

	if (copy_from_user(buf, user_buf, count))
		return -EFAULT;

	if (count && buf[count - 1] == '\n')
		buf[count - 1] = '\0';
	else
		buf[count] = '\0';

	/* mode - cck: 0, ofdm: 1, ht: 2, gf: 3, vht: 4, he_su: 8, he_er: 9 EHT: 15
	 * bw - bw20: 0, bw40: 1, bw80: 2, bw160: 3, BW320: 4
	 * mcs - cck: 0~4, ofdm: 0~7, ht: 0~32, vht: 0~9, he_su: 0~11, he_er: 0~2, eht: 0~13
	 * nss - vht: 1~4, he: 1~4, eht: 1~4, others: ignore
	 * gi - (ht/vht) lgi: 0, sgi: 1; (he) 0.8us: 0, 1.6us: 1, 3.2us: 2
	 * preamble - short: 1, long: 0
	 * stbc - off: 0, on: 1
	 * ldpc - off: 0, on: 1
	 * spe - off: 0, on: 1
	 * ltf - 1xltf: 0, 2xltf: 1, 4xltf: 2
	 */
	dev = link_phy->dev;
	if (sscanf(buf, "%hhu %hhu %hhu %hhu %hu %hhu %hhu %hhu %hhu %hu",
		   &phy.mode, &phy.bw, &phy.mcs, &phy.nss, &gi,
		   &phy.preamble, &phy.stbc, &phy.ldpc, &phy.spe, &ltf) != 10) {
		dev_warn(dev->mt76.dev,
			 "format: Mode BW MCS NSS GI Preamble STBC LDPC SPE ltf\n");
		return -EINVAL;
	}

	mutex_lock(&dev->mt76.mutex);

	msta_link = mt7996_sta_link_protected(dev, msta, link_sta->link_id);
	if (!msta_link) {
		ret = -EINVAL;
		goto out;
	}
	phy.wlan_idx = cpu_to_le16(msta_link->wcid.idx);
	phy.gi = cpu_to_le16(gi);
	phy.ltf = cpu_to_le16(ltf);
	phy.ldpc = phy.ldpc ? 7 : 0;
	phy.preamble = phy.preamble ? SHORT_PREAMBLE : LONG_PREAMBLE;

	ret = mt7996_mcu_set_fixed_rate_ctrl(dev, &phy, 0);
	if (ret)
		goto out;

	ret = count;
out:
	mutex_unlock(&dev->mt76.mutex);
	return ret;
}

static const struct file_operations fops_fixed_rate = {
	.write = mt7996_link_sta_fixed_rate_set,
	.open = simple_open,
	.owner = THIS_MODULE,
	.llseek = default_llseek,
};

void mt7996_link_sta_add_debugfs(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				 struct ieee80211_link_sta *link_sta,
				 struct dentry *dir)
{
	debugfs_create_file("fixed_rate", 0600, dir, link_sta, &fops_fixed_rate);
}

#endif
