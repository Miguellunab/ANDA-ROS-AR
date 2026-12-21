/* SPDX-License-Identifier: GPL-2.0-only */
/* Lab only. One request is consumed at the next DSI0 power-on, even on mismatch. */
#include <linux/moduleparam.h>
#include <linux/jiffies.h>
#include "anda_dsi.h"

static DEFINE_MUTEX(anda_lock);
static unsigned int anda_pending;
static unsigned long anda_deadline;
static unsigned int anda_readback;

static int anda_arm(const char *val, const struct kernel_param *kp)
{
	unsigned int req;
	int ret = kstrtouint(val, 10, &req);

	if (ret)
		return ret;
	if (req && req != 31 && req != 32 && req != 21 && req != 22)
		return -EINVAL;
	if (!of_machine_is_compatible("arduino,imola"))
		return -ENODEV;
	if (req && READ_ONCE(anda_readback))
		return -EBUSY;
	mutex_lock(&anda_lock);
	anda_pending = req;
	anda_deadline = jiffies + 5 * HZ;
	mutex_unlock(&anda_lock);
	return 0;
}

static const struct kernel_param_ops anda_ops = {
	.set = anda_arm,
};
module_param_cb(anda_dsc_arm, &anda_ops, NULL, 0200);
MODULE_PARM_DESC(anda_dsc_arm, "UNO Q lab: one modeset, 5 s expiry. 0 cancels, ratio*10+packets");
module_param_named(anda_dsc_active, anda_readback, uint, 0400);
MODULE_PARM_DESC(anda_dsc_active, "DSI0 video compression register readback after host enable");

static void anda_prepare(struct msm_dsi_host *h, bool bonded)
{
	unsigned int req;
	u32 ctrl, old;

	if (h->id)
		return;
	mutex_lock(&anda_lock);
	req = time_before(jiffies, anda_deadline) ? anda_pending : 0;
	anda_pending = 0;
	mutex_unlock(&anda_lock);
	if (!req || bonded || h->dsc || h->channel || h->lanes != 4 ||
	    h->cphy_mode || h->format != MIPI_DSI_FMT_RGB888 ||
	    !(h->mode_flags & MIPI_DSI_MODE_VIDEO) ||
	    !of_machine_is_compatible("arduino,imola"))
		return;
	ctrl = anda_packet_ctrl(h->mode, req);
	if (!ctrl)
		return;
	old = dsi_read(h, REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
	if (old & DSI_VIDEO_COMPRESSION_MODE_CTRL_EN)
		return;

	h->anda_saved = old;
	h->anda_expected = ctrl;
	dsi_write(h, REG_DSI_VIDEO_COMPRESSION_MODE_CTRL, ctrl);
}

static void anda_restore(struct msm_dsi_host *h)
{
	if (!h->anda_expected)
		return;
	dsi_write(h, REG_DSI_VIDEO_COMPRESSION_MODE_CTRL, h->anda_saved);
	if (dsi_read(h, REG_DSI_VIDEO_COMPRESSION_MODE_CTRL) != h->anda_saved)
		dev_err(&h->pdev->dev, "ANDA: restore failed\n");
	h->anda_expected = 0;
	WRITE_ONCE(anda_readback, 0);
}

static int anda_verify(struct msm_dsi_host *h)
{
	u32 actual;

	if (!h->anda_expected)
		return 0;
	actual = dsi_read(h, REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
	if (actual != h->anda_expected) {
		dev_err(&h->pdev->dev, "ANDA: wanted %#x, read %#x\n",
			h->anda_expected, actual);
		return -EIO;
	}
	WRITE_ONCE(anda_readback, actual);
	return 0;
}
