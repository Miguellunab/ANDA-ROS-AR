// SPDX-License-Identifier: GPL-2.0-only
/* Single live DSI video packetizer test on Arduino Imola, Linux f56a3e0c99c6.
 * Leave the display and USB-C drivers bound. Never change link clocks here. */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/io.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_crtc.h>
#include <video/mipi_display.h>
#include "msm_drv.h"
#include "dsi.xml.h"
#include "../anda_dsi.h"

static unsigned int request, active;
module_param(request, uint, 0400);
module_param(active, uint, 0400);
static void expire(struct work_struct *work);
static DECLARE_DELAYED_WORK(limit, expire);
static bool armed;

static int change(bool restore)
{
	struct device *dpu, *dsi;
	struct msm_drm_private *priv;
	struct drm_crtc *crtc;
	struct drm_device *drm;
	struct resource *res;
	void __iomem *base;
	u32 old, ctrl = 0, ah, av, total, readback;
	int ret = -ENODEV;

	dpu = bus_find_device_by_name(&platform_bus_type, NULL, "5e01000.display-controller");
	dsi = bus_find_device_by_name(&platform_bus_type, NULL, "5e94000.dsi");
	if (!dpu || !dsi)
		goto out;
	res = platform_get_resource(to_platform_device(dsi), IORESOURCE_MEM, 0);
	if (!res || res->start != 0x05e94000 || resource_size(res) != 0x400)
		goto out;
	device_lock(dpu);
	if (!dpu->driver || strcmp(dpu->driver->name, "msm_dpu"))
		goto unlock;
	priv = dev_get_drvdata(dpu);
	if (!priv || !priv->dev)
		goto unlock;
	drm = priv->dev;
	drm_modeset_lock_all(drm);
	if (pm_runtime_get_if_in_use(dsi) <= 0)
		goto modeset;
	base = ioremap(res->start + 4, resource_size(res) - 4); /* DSI_6G_REG_SHIFT */
	if (!base)
		goto pm;
	old = readl(base + REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
	ah = readl(base + REG_DSI_ACTIVE_H);
	av = readl(base + REG_DSI_ACTIVE_V);
	total = readl(base + REG_DSI_TOTAL);
	pr_info("anda_lab: old=%08x H=%08x V=%08x total=%08x\n", old, ah, av, total);
	ret = -EINVAL;
	if (restore) {
		if (old != active && old != 0xb00)
			goto unmap;
		ctrl = 0xb00;
	} else if (!request) {
		ret = old == 0xb00 ? 0 : -EBUSY;
		goto unmap;
	} else {
		const struct drm_display_mode *m = NULL;
		u32 start;

		drm_for_each_crtc(crtc, drm) {
			if (crtc->state && crtc->state->active) {
				m = &crtc->state->mode;
				ctrl = anda_packet_ctrl(m, request);
			}
		}
		pr_info("anda_lab: mode %s %d %u/%u/%u flags=%x want=%08x ctrl=%08x cfg0=%08x\n",
			m ? m->name : "-", m ? m->clock : 0, m ? m->hsync_start : 0,
			m ? m->hsync_end : 0, m ? m->htotal : 0, m ? m->flags : 0, ctrl,
			readl(base + REG_DSI_CTRL), readl(base + REG_DSI_VID_CFG0));
		if (!ctrl || old != 0xb00 || av != 0x04610029 ||
		    readl(base + REG_DSI_CTRL) != 0x1f3 ||
		    readl(base + REG_DSI_VID_CFG0) != 0x10009030)
			goto unmap;
		/* El transporte debe corresponder exactamente al modo DRM. */
		start = m->htotal - m->hsync_start;
		if (ah != ((start + m->hdisplay) << 16 | start) ||
		    total != ((u32)(m->vtotal - 1) << 16 | (m->htotal - 1)))
			goto unmap;
	}
	writel(ctrl, base + REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
	readback = readl(base + REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
	pr_info("anda_lab: target=%08x read=%08x\n", ctrl, readback);
	if (readback != ctrl) {
		writel(0xb00, base + REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
		readl(base + REG_DSI_VIDEO_COMPRESSION_MODE_CTRL);
		ret = -EIO;
		goto unmap;
	}
	WRITE_ONCE(active, restore ? 0 : ctrl);
	armed = !restore;
	ret = 0;
unmap:
	iounmap(base);
pm:
	pm_runtime_put(dsi);
modeset:
	drm_modeset_unlock_all(drm);
unlock:
	device_unlock(dpu);
out:
	put_device(dsi);
	put_device(dpu);
	return ret;
}

static void expire(struct work_struct *work)
{
	if (armed && change(true))
		pr_err("anda_lab: register recovery failed\n");
}

static int __init start_lab(void)
{
	int ret;

	if (!of_machine_is_compatible("arduino,imola") || active ||
	    (request && request != 32 && request != 31 && request != 22 && request != 21))
		return -EINVAL;
	ret = change(false);
	if (!ret && armed)
		schedule_delayed_work(&limit, 15 * HZ);
	return ret;
}

static void __exit end_lab(void)
{
	cancel_delayed_work_sync(&limit);
	expire(NULL);
}
module_init(start_lab);
module_exit(end_lab);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Temporary Imola video packetizer bench test");
