// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Bring-up of the MT7988 NPU (TOPS) cluster: power, memory test, firmware
 * load and the INIT_DONE handshake of its five Xtensa cores.
 *
 * This is the start-up path of init.c, mcu.c and wdt.c of the MediaTek NPU
 * driver without its tunnel offload: no PCE, no TDMA start, no netsys
 * notifiers. The cores are left idle after they report INIT_DONE.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string_choices.h>
#include <linux/time.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/iopoll.h>
#include <linux/soc/mediatek/mtk_tops.h>
#include <linux/wait.h>

#include "npu/firmware.h"
#include "npu/internal.h"
#include "npu/mbox.h"
#include "npu/mcu.h"
#include "npu/mem-test.h"

/* MCU_STATE_TRANS_TIMEOUT of the MediaTek driver for the INIT_DONE wait */
#define NPU_INIT_TIMEOUT_MS		5000

/*
 * CORE_CTRL msg1 values of our own TOPS programs: the program serves the TDMA
 * RX rings now (LIVE) or is about to stop (STOP). They drive
 * mtk_ppe_tops_consumer(), which gates the PPE steering to TOPS.
 */
#define NPU_MSG_TOPS_LIVE		0x400
#define NPU_MSG_TOPS_STOP		0x401

/* netsys TDMA and the PSE output queue in front of it (port 10) */
#define NPU_PHYS_BASE			0x09100000
#define TDMA_RX_BASE(r)			(0x6100 + 0x10 * (r))
#define TDMA_RX_CNT(r)			(0x6104 + 0x10 * (r))
#define TDMA_RX_CRX(r)			(0x6108 + 0x10 * (r))
#define TDMA_GLO_CFG			0x6204
#define TDMA_GLO_TX_EN			BIT(0)
#define TDMA_GLO_TX_BUSY		BIT(1)
#define TDMA_GLO_RX_EN			BIT(2)
#define TDMA_GLO_RX_BUSY		BIT(3)
#define TDMA_PREF_TX_CFG		0x62d0
#define TDMA_PREF_RX_CFG		0x62dc
#define TDMA_PREF_EN			BIT(0)
#define TDMA_PREF_BUSY			BIT(1)
#define TDMA_WRBK_TX_CFG		0x6300
#define TDMA_WRBK_RX_CFG		0x6344
#define TDMA_WRBK_EN			BIT(30)
#define TDMA_WRBK_BUSY			BIT(0)
#define TDMA_RX_DDONE			BIT(31)
#define TDMA_RX_LS0			BIT(30)
#define TDMA_RX_BUF_LEN			1600
/* PSE output queue status 5 (pse_oq_sta + 0x14): port 10 in bits 11:0, in pages */
#define PSE_OQ_STA_TDMA			0x01b4
#define PSE_OQ_TDMA_PAGES		GENMASK(11, 0)

#define WDT_IRQ_STATUS			0x0140b0
#define TOP_WDT_MODE			0x012000
#define CLUST_WDT_MODE(x)		(0x512000 + 0x100 * (x))
#define WDT_MODE_KEY			0x22000000

static bool load_fw = true;
module_param(load_fw, bool, 0444);
MODULE_PARM_DESC(load_fw,
		 "load and start the firmware (default); 0: power and memory test only");

static char *fw_mgmt = NPU_MGMT_IMG;
module_param(fw_mgmt, charp, 0444);
MODULE_PARM_DESC(fw_mgmt, "image for the management core (default " NPU_MGMT_IMG ")");

static char *fw_offload = NPU_OFFLOAD_IMG;
module_param(fw_offload, charp, 0444);
MODULE_PARM_DESC(fw_offload,
		 "image for the four offload cores (default " NPU_OFFLOAD_IMG ")");

static bool wait_init = true;
module_param(wait_init, bool, 0444);
MODULE_PARM_DESC(wait_init,
		 "wait for INIT_DONE from every core and stop them without it (default); 0: leave the cores running, for images that do not use the MediaTek mailbox protocol");

/* Used by the imported firmware, mailbox and memory test code. */
struct npu npu;

static const char * const npu_clk_names[] = {
	"bus", "sram", "xdma", "offload", "mgmt",
};

static const char * const npu_pd_names[] = { "tops0", "tops1" };

/*
 * netsys registers read before and after the start of the cores, and the
 * changes logged: those the MT7988 firmware images store to (the TDMA block
 * and two CDM settings), and those that decide which traffic reaches the
 * cores and how it leaves them: PSE input/output queue status, the CDM6 (TOPS
 * port) state, the forward configuration of the three GDMs, GLO_MEM_CFG (CLS,
 * DIP filter, CDRT), the default CPU port and the TPORT table of each PPE.
 * None of them clears on read.
 */
static const struct {
	u32 start;
	u32 end;
} npu_netsys_watch[] = {
	{ 0x0180, 0x01bc },	/* PSE_IQ_STA, PSE_OQ_STA */
	{ 0x0328, 0x0328 },	/* CDM6 FSM */
	{ 0x0500, 0x0500 },	/* GDMA1_FWD_CFG */
	{ 0x0540, 0x0540 },	/* GDMA3_FWD_CFG */
	{ 0x0600, 0x0600 },	/* GLO_MEM_CFG */
	{ 0x1500, 0x1500 },	/* GDMA2_FWD_CFG */
	{ 0x162c, 0x162c },
	{ 0x1650, 0x1650 },
	{ 0x2248, 0x224c },	/* PPE0 default CPU port */
	{ 0x2258, 0x225c },	/* PPE0 TPORT table */
	{ 0x2648, 0x264c },	/* PPE1 */
	{ 0x2658, 0x265c },
	{ 0x2e48, 0x2e4c },	/* PPE2 */
	{ 0x2e58, 0x2e5c },
	{ 0x6000, 0x63fc },	/* TDMA */
};

static const char * const npu_core_names[CORE_NPU_NUM] = {
	[CORE_OFFLOAD_0] = "offload0",
	[CORE_OFFLOAD_1] = "offload1",
	[CORE_OFFLOAD_2] = "offload2",
	[CORE_OFFLOAD_3] = "offload3",
	[CORE_MGMT] = "mgmt",
};

struct mtk_npu {
	struct device *dev;
	void __iomem *netsys;
	struct clk_bulk_data clks[ARRAY_SIZE(npu_clk_names)];
	struct dev_pm_domain_list *pds;
	struct mailbox_dev mgmt_mdev;
	struct mailbox_dev offload_mdev[CORE_OFFLOAD_NUM];
	struct dentry *dbg;
	wait_queue_head_t wait;
	spinlock_t lock;		/* the fields below, set from IRQs */
	u32 init_done;			/* BIT(core) that reported INIT_DONE */
	u32 other_msg;			/* BIT(core) that sent anything else */
	u32 last_msg[CORE_NPU_NUM][2];
	u32 msgs[CORE_NPU_NUM];		/* messages received per core */
	u32 wdt_cores;
	int mbox_irq;
	int wdt_irq;
	bool mbox_irq_on;
	bool wdt_irq_on;
	bool powered;
	bool running;
	s64 boot_us;
	u32 *netsys_before;
	u32 *netsys_after;
	unsigned int netsys_words;
	u32 mem_off;			/* debugfs mem: what to read */
	u32 mem_words;
	struct work_struct tops_work;	/* consumer state to mtk_eth_soc */
	int tops_want;			/* 1 live, 0 gone */
};

static inline u32 npu_read(u32 reg)
{
	return readl(npu.base + reg);
}

static inline void npu_write(u32 reg, u32 val)
{
	writel(val, npu.base + reg);
}

static u32 npu_init_mask(struct mtk_npu *n)
{
	unsigned long flags;
	u32 mask;

	spin_lock_irqsave(&n->lock, flags);
	mask = n->init_done;
	spin_unlock_irqrestore(&n->lock, flags);

	return mask;
}

static bool npu_init_settled(struct mtk_npu *n)
{
	unsigned long flags;
	bool settled;

	spin_lock_irqsave(&n->lock, flags);
	settled = n->init_done == CORE_NPU_MASK || n->other_msg ||
		  n->wdt_cores;
	spin_unlock_irqrestore(&n->lock, flags);

	return settled;
}

static enum mbox_msg_cnt npu_core_ctrl_msg(struct mailbox_dev *mdev,
					   struct mailbox_msg *msg)
{
	struct mtk_npu *n = mdev->priv;
	unsigned long flags;

	spin_lock_irqsave(&n->lock, flags);
	n->last_msg[mdev->core][0] = msg->msg1;
	n->last_msg[mdev->core][1] = msg->msg2;
	n->msgs[mdev->core]++;
	if (msg->msg1 == NPU_MSG_TOPS_LIVE || msg->msg1 == NPU_MSG_TOPS_STOP) {
		WRITE_ONCE(n->tops_want, msg->msg1 == NPU_MSG_TOPS_LIVE);
		schedule_work(&n->tops_work);
	}
	if (msg->msg1 == MCU_CMD_TYPE_INIT_DONE)
		n->init_done |= BIT(mdev->core);
	else
		n->other_msg |= BIT(mdev->core);
	spin_unlock_irqrestore(&n->lock, flags);

	wake_up(&n->wait);

	return MBOX_NO_RET_MSG;
}

static irqreturn_t npu_wdt_irq(int irq, void *data)
{
	struct mtk_npu *n = data;
	u32 status;
	int i;

	status = npu_read(WDT_IRQ_STATUS);
	if (!status)
		return IRQ_NONE;

	if (status & BIT(CORE_MGMT))
		npu_write(TOP_WDT_MODE, npu_read(TOP_WDT_MODE) | WDT_MODE_KEY);
	for (i = 0; i < CORE_OFFLOAD_NUM; i++)
		if (status & BIT(i))
			npu_write(CLUST_WDT_MODE(i),
				  npu_read(CLUST_WDT_MODE(i)) | WDT_MODE_KEY);

	spin_lock(&n->lock);
	n->wdt_cores |= status;
	spin_unlock(&n->lock);

	dev_err(n->dev, "watchdog timeout, cores 0x%x\n", status);
	WRITE_ONCE(n->tops_want, 0);
	schedule_work(&n->tops_work);
	wake_up(&n->wait);

	return IRQ_HANDLED;
}

static int npu_power_on(struct mtk_npu *n)
{
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(n->clks), n->clks);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(n->dev);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(n->clks), n->clks);
		return ret;
	}

	n->powered = true;

	return 0;
}

static void npu_power_off(struct mtk_npu *n)
{
	pm_runtime_put_sync(n->dev);
	clk_bulk_disable_unprepare(ARRAY_SIZE(n->clks), n->clks);
	n->powered = false;
}

/* Stall every core and hold it in reset, the state before a load. */
static void npu_stop_cores(void)
{
	int i;

	npu_write(TOP_CORE_NPU_CTRL, 1);
	npu_write(TOP_CORE_NPU_SW_RST, 1);
	for (i = 0; i < CORE_OFFLOAD_NUM; i++) {
		npu_write(CLUST_CORE_NPU_CTRL(i), 1);
		npu_write(CLUST_CORE_NPU_SW_RST(i), 1);
	}
}

static void npu_netsys_read(struct mtk_npu *n, u32 *dst)
{
	unsigned int i, w = 0;
	u32 reg;

	for (i = 0; i < ARRAY_SIZE(npu_netsys_watch); i++)
		for (reg = npu_netsys_watch[i].start;
		     reg <= npu_netsys_watch[i].end; reg += 4)
			dst[w++] = readl(n->netsys + reg);
}

static void npu_netsys_report(struct mtk_npu *n)
{
	unsigned int i, w = 0, changed = 0;
	u32 reg;

	for (i = 0; i < ARRAY_SIZE(npu_netsys_watch); i++) {
		for (reg = npu_netsys_watch[i].start;
		     reg <= npu_netsys_watch[i].end; reg += 4, w++) {
			if (n->netsys_before[w] == n->netsys_after[w])
				continue;
			dev_info(n->dev, "netsys 0x%04x: 0x%08x -> 0x%08x\n",
				 reg, n->netsys_before[w], n->netsys_after[w]);
			changed++;
		}
	}
	dev_info(n->dev, "netsys: %u of %u watched registers changed\n",
		 changed, n->netsys_words);
}

static int npu_netsys_init(struct mtk_npu *n)
{
	struct device_node *np;
	unsigned int i;

	np = of_parse_phandle(n->dev->of_node, "mediatek,netsys", 0);
	if (!np)
		return 0;

	/* the ethernet driver owns the region: map it without a request */
	n->netsys = of_iomap(np, 0);
	of_node_put(np);
	if (!n->netsys)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(npu_netsys_watch); i++)
		n->netsys_words += (npu_netsys_watch[i].end -
				    npu_netsys_watch[i].start) / 4 + 1;

	n->netsys_before = devm_kcalloc(n->dev, n->netsys_words, sizeof(u32),
					GFP_KERNEL);
	n->netsys_after = devm_kcalloc(n->dev, n->netsys_words, sizeof(u32),
				       GFP_KERNEL);
	if (!n->netsys_before || !n->netsys_after) {
		iounmap(n->netsys);
		n->netsys = NULL;
		return -ENOMEM;
	}

	return 0;
}

static int npu_boot(struct mtk_npu *n)
{
	unsigned long flags;
	ktime_t start;
	u32 done;
	int ret;

	mtk_npu_mbox_clear_all_cmd();

	spin_lock_irqsave(&n->lock, flags);
	n->init_done = 0;
	n->other_msg = 0;
	n->wdt_cores = 0;
	memset(n->msgs, 0, sizeof(n->msgs));
	spin_unlock_irqrestore(&n->lock, flags);

	if (n->netsys)
		npu_netsys_read(n, n->netsys_before);

	start = ktime_get();
	ret = mtk_npu_fw_bring_up_cores(fw_mgmt, fw_offload);
	if (ret) {
		npu_stop_cores();
		return ret;
	}
	n->running = true;

	if (!wait_init) {
		dev_info(n->dev, "cores started, not waiting for INIT_DONE\n");
		return 0;
	}

	wait_event_timeout(n->wait, npu_init_settled(n),
			   msecs_to_jiffies(NPU_INIT_TIMEOUT_MS));
	n->boot_us = ktime_us_delta(ktime_get(), start);

	if (n->netsys) {
		npu_netsys_read(n, n->netsys_after);
		npu_netsys_report(n);
	}

	done = npu_init_mask(n);
	if (done != CORE_NPU_MASK) {
		dev_err(n->dev,
			"INIT_DONE from cores 0x%x of 0x%lx after %lld us (other 0x%x, watchdog 0x%x)\n",
			done, CORE_NPU_MASK, n->boot_us, n->other_msg,
			n->wdt_cores);
		npu_stop_cores();
		n->running = false;
		mtk_npu_fw_clean_up();
		return -ETIMEDOUT;
	}

	dev_info(n->dev, "all %d cores reported INIT_DONE in %lld us\n",
		 CORE_NPU_NUM, n->boot_us);

	return 0;
}

static void npu_show_fw(struct seq_file *s, enum npu_role_type role,
			const char *name)
{
	const char *ver = mtk_npu_fw_attr_get_value(role, "version");
	struct tm tm = {};

	mtk_npu_fw_get_built_date(role, &tm);
	seq_printf(s, "firmware %-8s %s git %016llx built %04ld-%02d-%02d %02d:%02d:%02d\n",
		   name, ver ? ver : "-", mtk_npu_fw_get_git_commit_id(role),
		   tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
		   tm.tm_hour, tm.tm_min, tm.tm_sec);
}

static int npu_status_show(struct seq_file *s, void *data)
{
	struct mtk_npu *n = s->private;
	unsigned long flags;
	u32 done, other, wdt;
	u32 last[CORE_NPU_NUM][2], msgs[CORE_NPU_NUM];
	int i;

	spin_lock_irqsave(&n->lock, flags);
	done = n->init_done;
	other = n->other_msg;
	wdt = n->wdt_cores;
	memcpy(last, n->last_msg, sizeof(last));
	memcpy(msgs, n->msgs, sizeof(msgs));
	spin_unlock_irqrestore(&n->lock, flags);

	seq_printf(s, "powered %s, running %s\n", str_yes_no(n->powered),
		   str_yes_no(n->running));
	if (!n->running)
		return 0;

	seq_printf(s, "init_done 0x%x of 0x%lx in %lld us, other 0x%x, watchdog 0x%x\n",
		   done, CORE_NPU_MASK, n->boot_us, other, wdt);
	npu_show_fw(s, NPU_ROLE_TYPE_MGMT, "mgmt");
	npu_show_fw(s, NPU_ROLE_TYPE_CLUSTER, "offload");

	for (i = 0; i < CORE_NPU_NUM; i++) {
		u32 rst, ctrl, vec;

		if (i == CORE_MGMT) {
			rst = npu_read(TOP_CORE_NPU_SW_RST);
			ctrl = npu_read(TOP_CORE_NPU_CTRL);
			vec = npu_read(TOP_CORE_M_RESET_VECTOR);
		} else {
			rst = npu_read(CLUST_CORE_NPU_SW_RST(i));
			ctrl = npu_read(CLUST_CORE_NPU_CTRL(i));
			vec = npu_read(CLUST_CORE_X_RESET_VECTOR(i));
		}
		seq_printf(s, "%-8s %-9s sw_rst %u ctrl 0x%x vector 0x%08x msgs %u last 0x%x 0x%x\n",
			   npu_core_names[i],
			   done & BIT(i) ? "init_done" : "-",
			   rst, ctrl, vec, msgs[i], last[i][0], last[i][1]);
	}

	seq_printf(s, "wdt status 0x%x\n", npu_read(WDT_IRQ_STATUS));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(npu_status);

static int npu_netsys_show(struct seq_file *s, void *data)
{
	struct mtk_npu *n = s->private;
	unsigned int i, w = 0;
	u32 reg;

	if (!n->netsys)
		return 0;

	for (i = 0; i < ARRAY_SIZE(npu_netsys_watch); i++)
		for (reg = npu_netsys_watch[i].start;
		     reg <= npu_netsys_watch[i].end; reg += 4, w++)
			seq_printf(s, "0x%04x 0x%08x 0x%08x%s\n", reg,
				   n->netsys_before[w], n->netsys_after[w],
				   n->netsys_before[w] != n->netsys_after[w] ?
				   " *" : "");

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(npu_netsys);

/*
 * The memories of the cluster in the host window, the only ranges the mem
 * file reads: the rest of the window holds registers.
 */
static const struct {
	u32 start;
	u32 len;
} npu_mem_ranges[] = {
	{ TOP_L2SRAM_COM, L2SRAM_COM_LEN },
	{ TOP_CORE_M_DTCM, CORE_M_XTCM_LEN },
	{ TOP_CORE_M_ITCM, CORE_M_XTCM_LEN },
	{ CLUST_L2SRAM_PKT, L2SRAM_PKT_LEN },
	{ CLUST_L2SRAM_COM, L2SRAM_COM_LEN },
	{ CLUST_CORE_X_DTCM(0), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_ITCM(0), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_DTCM(1), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_ITCM(1), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_DTCM(2), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_ITCM(2), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_DTCM(3), CORE_X_XTCM_LEN },
	{ CLUST_CORE_X_ITCM(3), CORE_X_XTCM_LEN },
};

#define NPU_MEM_MAX_WORDS	1024

static bool npu_mem_valid(u32 off, u32 words)
{
	u64 end = (u64)off + 4ULL * words;
	int i;

	if (off & 3 || !words || words > NPU_MEM_MAX_WORDS)
		return false;
	for (i = 0; i < ARRAY_SIZE(npu_mem_ranges); i++)
		if (off >= npu_mem_ranges[i].start &&
		    end <= (u64)npu_mem_ranges[i].start + npu_mem_ranges[i].len)
			return true;

	return false;
}

/* write "<offset> [words]" (offset in the host window), then read */
static int npu_mem_show(struct seq_file *s, void *data)
{
	struct mtk_npu *n = s->private;
	u32 off = READ_ONCE(n->mem_off), words = READ_ONCE(n->mem_words);
	u32 i;

	if (!n->powered || !npu_mem_valid(off, words))
		return -EINVAL;

	for (i = 0; i < words; i++) {
		if (!(i % 4))
			seq_printf(s, "%s0x%06x:", i ? "\n" : "", off + 4 * i);
		seq_printf(s, " %08x", npu_read(off + 4 * i));
	}
	seq_putc(s, '\n');

	return 0;
}

static int npu_mem_open(struct inode *inode, struct file *file)
{
	return single_open(file, npu_mem_show, inode->i_private);
}

static ssize_t npu_mem_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct mtk_npu *n = ((struct seq_file *)file->private_data)->private;
	char buf[32];
	u32 off, words = 16;
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	ret = sscanf(buf, "%x %u", &off, &words);
	if (ret < 1 || !npu_mem_valid(off, words))
		return -EINVAL;

	WRITE_ONCE(n->mem_off, off);
	WRITE_ONCE(n->mem_words, words);

	return count;
}

/*
 * write "<core> <msg1> [msg2]" (core 0-3 offload, 4 management): a CORE_CTRL
 * message from the host. For images of our own only: the MediaTek firmware
 * takes msg1 as an MCU command.
 */
static ssize_t npu_send_write(struct file *file, const char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	struct mtk_npu *n = file->private_data;
	u32 core, msg1, msg2 = 0, set, msg;
	char buf[48];

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	if (sscanf(buf, "%u %i %i", &core, &msg1, &msg2) < 2 ||
	    core >= CORE_NPU_NUM)
		return -EINVAL;
	if (!n->running)
		return -ENODEV;

	if (core == CORE_MGMT) {
		set = NPU_TOP_AP_TO_CM_CMD_SET;
		msg = NPU_TOP_AP_TO_CM_MSG_N(0);
	} else {
		set = NPU_CLUST0_AP_TO_CX_CMD_SET(core);
		msg = NPU_CLUST0_AP_TO_CX_MSG_N(core, 0);
	}
	/* the core has not taken the last one yet */
	if (npu_read(set))
		return -EBUSY;

	npu_write(msg, MBOX_AP2CM_CMD_CORE_CTRL);
	npu_write(msg + 0x4, msg1);
	npu_write(msg + 0x8, msg2);
	npu_write(set, BIT(MBOX_AP2CM_CMD_CORE_CTRL));

	return count;
}

static const struct file_operations npu_send_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = npu_send_write,
	.llseek = noop_llseek,
};

static const struct file_operations npu_mem_fops = {
	.owner = THIS_MODULE,
	.open = npu_mem_open,
	.read = seq_read,
	.write = npu_mem_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int npu_check_fuse(struct mtk_npu *n)
{
	u32 val;
	int ret;

	ret = nvmem_cell_read_u32(n->dev, "disable", &val);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return dev_err_probe(n->dev, ret, "reading the NPU fuse\n");
	if (val)
		return dev_err_probe(n->dev, -ENODEV,
				     "NPU fused off (0x%x)\n", val);

	return 0;
}

static void npu_mbox_init_devs(struct mtk_npu *n)
{
	int i;

	n->mgmt_mdev.core = CORE_MGMT;
	n->mgmt_mdev.cmd_id = MBOX_CM2AP_CMD_CORE_CTRL;
	n->mgmt_mdev.mbox_handler = npu_core_ctrl_msg;
	n->mgmt_mdev.priv = n;

	for (i = 0; i < CORE_OFFLOAD_NUM; i++) {
		n->offload_mdev[i].core = CORE_OFFLOAD_0 + i;
		n->offload_mdev[i].cmd_id = MBOX_CX2AP_CMD_CORE_CTRL;
		n->offload_mdev[i].mbox_handler = npu_core_ctrl_msg;
		n->offload_mdev[i].priv = n;
	}
}

static int npu_mbox_register(struct mtk_npu *n)
{
	int ret;
	int i;

	ret = register_mbox_dev(MBOX_RECV, &n->mgmt_mdev);
	if (ret)
		return ret;

	for (i = 0; i < CORE_OFFLOAD_NUM; i++) {
		ret = register_mbox_dev(MBOX_RECV, &n->offload_mdev[i]);
		if (ret) {
			while (--i >= 0)
				unregister_mbox_dev(MBOX_RECV,
						    &n->offload_mdev[i]);
			unregister_mbox_dev(MBOX_RECV, &n->mgmt_mdev);
			return ret;
		}
	}

	return 0;
}

static void npu_mbox_unregister(struct mtk_npu *n)
{
	int i;

	for (i = 0; i < CORE_OFFLOAD_NUM; i++)
		unregister_mbox_dev(MBOX_RECV, &n->offload_mdev[i]);
	unregister_mbox_dev(MBOX_RECV, &n->mgmt_mdev);
}

static void npu_tops_work(struct work_struct *work)
{
	struct mtk_npu *n = container_of(work, struct mtk_npu, tops_work);

	mtk_ppe_tops_consumer(READ_ONCE(n->tops_want));
}

/*
 * After the cores stopped: take what is left off the TDMA RX rings from the
 * host until the PSE queue in front of the TDMA is empty, then switch the
 * TDMA off in the order of the MediaTek driver. Packets left in that queue
 * hold PSE buffers that every port shares (a WAN that stops receiving).
 * Bounded: 1 s of draining, 10 ms per busy bit.
 */
static void npu_tdma_drain_stop(struct mtk_npu *n)
{
	unsigned long end = jiffies + msecs_to_jiffies(1000);
	u32 glo, oq, frames = 0, v;
	int r, err = 0;

	if (!n->netsys)
		return;
	glo = readl(n->netsys + TDMA_GLO_CFG);
	if (!(glo & (TDMA_GLO_TX_EN | TDMA_GLO_RX_EN)))
		return;

	for (;;) {
		u32 moved = 0;

		for (r = 0; r < 4; r++) {
			u32 base = readl(n->netsys + TDMA_RX_BASE(r));
			u32 cnt = readl(n->netsys + TDMA_RX_CNT(r));
			u32 crx = readl(n->netsys + TDMA_RX_CRX(r));

			if (!cnt || cnt > 1024 || base < NPU_PHYS_BASE ||
			    !npu_mem_valid(base - NPU_PHYS_BASE, cnt * 8))
				continue;
			for (;;) {
				u32 i = (crx + 1) % cnt;
				u32 d = base - NPU_PHYS_BASE + i * 32;

				if (!(npu_read(d + 4) & TDMA_RX_DDONE))
					break;
				npu_write(d + 12, 0);
				npu_write(d + 16, 0);
				npu_write(d + 28, 0);
				npu_write(d + 4, TDMA_RX_BUF_LEN << 8);
				/* the descriptor before the index that hands it back */
				wmb();
				writel(i, n->netsys + TDMA_RX_CRX(r));
				crx = i;
				moved++;
				frames++;
			}
		}
		oq = readl(n->netsys + PSE_OQ_STA_TDMA) & PSE_OQ_TDMA_PAGES;
		if ((!moved && !oq) || time_after(jiffies, end))
			break;
		if (!moved)
			usleep_range(100, 200);
	}

	writel(readl(n->netsys + TDMA_PREF_TX_CFG) & ~TDMA_PREF_EN,
	       n->netsys + TDMA_PREF_TX_CFG);
	writel(readl(n->netsys + TDMA_PREF_RX_CFG) & ~TDMA_PREF_EN,
	       n->netsys + TDMA_PREF_RX_CFG);
	err |= readl_poll_timeout(n->netsys + TDMA_PREF_TX_CFG, v,
				  !(v & TDMA_PREF_BUSY), 10, 10000);
	err |= readl_poll_timeout(n->netsys + TDMA_PREF_RX_CFG, v,
				  !(v & TDMA_PREF_BUSY), 10, 10000);
	err |= readl_poll_timeout(n->netsys + TDMA_GLO_CFG, v,
				  !(v & TDMA_GLO_RX_BUSY), 10, 10000);
	writel(readl(n->netsys + TDMA_GLO_CFG) & ~TDMA_GLO_RX_EN,
	       n->netsys + TDMA_GLO_CFG);
	err |= readl_poll_timeout(n->netsys + TDMA_GLO_CFG, v,
				  !(v & TDMA_GLO_TX_BUSY), 10, 10000);
	writel(readl(n->netsys + TDMA_GLO_CFG) & ~TDMA_GLO_TX_EN,
	       n->netsys + TDMA_GLO_CFG);
	writel(readl(n->netsys + TDMA_WRBK_TX_CFG) & ~TDMA_WRBK_EN,
	       n->netsys + TDMA_WRBK_TX_CFG);
	writel(readl(n->netsys + TDMA_WRBK_RX_CFG) & ~TDMA_WRBK_EN,
	       n->netsys + TDMA_WRBK_RX_CFG);

	dev_info(n->dev, "TDMA drained (%u frames, PSE port 10 queue %u) and stopped%s\n",
		 frames, oq, err ? ", a busy bit did not clear" : "");
}

static void npu_teardown(struct mtk_npu *n)
{
	/* no steering to TOPS from here on, before the cores stop serving */
	cancel_work_sync(&n->tops_work);
	mtk_ppe_tops_consumer(false);

	if (n->wdt_irq_on)
		disable_irq(n->wdt_irq);
	if (n->mbox_irq_on)
		disable_irq(n->mbox_irq);

	if (n->running) {
		npu_stop_cores();
		n->running = false;
		mtk_npu_fw_clean_up();
	}
	cancel_work_sync(&n->tops_work);
	if (n->powered)
		npu_tdma_drain_stop(n);

	npu_mbox_unregister(n);
	npu_power_off(n);
}

static int mtk_npu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_attach_data pd_data = {
		.pd_names = npu_pd_names,
		.num_pd_names = ARRAY_SIZE(npu_pd_names),
	};
	struct mtk_npu *n;
	ktime_t start;
	int ret;
	int i;

	n = devm_kzalloc(dev, sizeof(*n), GFP_KERNEL);
	if (!n)
		return -ENOMEM;

	n->dev = dev;
	spin_lock_init(&n->lock);
	INIT_WORK(&n->tops_work, npu_tops_work);
	init_waitqueue_head(&n->wait);
	npu_mbox_init_devs(n);
	platform_set_drvdata(pdev, n);

	ret = npu_check_fuse(n);
	if (ret)
		return ret;

	npu.dev = dev;
	npu.base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(npu.base))
		return PTR_ERR(npu.base);

	for (i = 0; i < ARRAY_SIZE(npu_clk_names); i++)
		n->clks[i].id = npu_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(n->clks), n->clks);
	if (ret)
		return dev_err_probe(dev, ret, "getting the clocks\n");

	ret = devm_pm_domain_attach_list(dev, &pd_data, &n->pds);
	if (ret < 0)
		return dev_err_probe(dev, ret, "attaching the power domains\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	n->wdt_irq = platform_get_irq_byname(pdev, "wdt");
	if (n->wdt_irq < 0)
		return n->wdt_irq;
	n->mbox_irq = platform_get_irq_byname(pdev, "mbox");
	if (n->mbox_irq < 0)
		return n->mbox_irq;

	ret = npu_netsys_init(n);
	if (ret)
		return ret;

	ret = npu_power_on(n);
	if (ret) {
		dev_err(dev, "power on failed: %d\n", ret);
		goto err_unmap;
	}

	/* the mailbox and watchdog registers answer only with power on */
	ret = mtk_npu_mbox_init(pdev);
	if (ret)
		goto err_power_off;
	n->mbox_irq_on = true;

	ret = devm_request_irq(dev, n->wdt_irq, npu_wdt_irq, 0,
			       dev_name(dev), n);
	if (ret)
		goto err_teardown;
	n->wdt_irq_on = true;

	ret = npu_mbox_register(n);
	if (ret)
		goto err_teardown;

	start = ktime_get();
	ret = mtk_npu_mem_test();
	if (ret) {
		dev_err(dev, "memory test failed: %d\n", ret);
		goto err_teardown;
	}
	if (IS_ENABLED(CONFIG_MTK_NPU_MEM_TEST))
		dev_info(dev, "memory test passed in %lld us\n",
			 ktime_us_delta(ktime_get(), start));

	if (load_fw) {
		ret = npu_boot(n);
		if (ret)
			goto err_teardown;
	}

	n->dbg = debugfs_create_dir("mtk-npu", NULL);
	debugfs_create_file("status", 0400, n->dbg, n, &npu_status_fops);
	n->mem_off = CLUST_CORE_X_DTCM(0);
	n->mem_words = 16;
	debugfs_create_file("mem", 0600, n->dbg, n, &npu_mem_fops);
	debugfs_create_file("send", 0200, n->dbg, n, &npu_send_fops);
	if (n->netsys)
		debugfs_create_file("netsys", 0400, n->dbg, n,
				    &npu_netsys_fops);

	return 0;

err_teardown:
	npu_teardown(n);
	goto err_unmap;

err_power_off:
	npu_power_off(n);
err_unmap:
	if (n->netsys)
		iounmap(n->netsys);
	return ret;
}

static void mtk_npu_remove(struct platform_device *pdev)
{
	struct mtk_npu *n = platform_get_drvdata(pdev);

	debugfs_remove(n->dbg);
	npu_teardown(n);
	if (n->netsys)
		iounmap(n->netsys);
}

static const struct of_device_id mtk_npu_match[] = {
	{ .compatible = "mediatek,mt7988-npu" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_npu_match);

static struct platform_driver mtk_npu_driver = {
	.probe = mtk_npu_probe,
	.remove = mtk_npu_remove,
	.driver = {
		.name = "mtk-npu",
		.of_match_table = mtk_npu_match,
	},
};
module_platform_driver(mtk_npu_driver);

MODULE_FIRMWARE("mediatek/tops-mgmt.img");
MODULE_FIRMWARE("mediatek/tops-offload.img");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT7988 NPU (TOPS) bring-up");
