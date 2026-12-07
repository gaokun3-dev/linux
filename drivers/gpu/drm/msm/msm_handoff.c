// SPDX-License-Identifier: GPL-2.0-only
/*
 * Keep the display the firmware left lit until something else needs the
 * display hardware: see struct msm_handoff in msm_drv.h.
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/screen_info.h>
#include <linux/sysfb.h>

#include "msm_drv.h"
#include "msm_kms.h"

static bool fw_handoff = true;
module_param(fw_handoff, bool, 0444);
MODULE_PARM_DESC(fw_handoff,
		 "Keep the display the firmware left lit at probe (default: true)");

struct msm_handoff msm_handoff;
static DEFINE_MUTEX(msm_handoff_lock);

/*
 * The framebuffer the firmware scans out: from the EFI GOP when the kernel was
 * booted through EFI with one, else from the device tree's simple-framebuffer.
 */
bool msm_handoff_fw_fb(phys_addr_t *base, size_t *size)
{
	struct device_node *np;
	u64 start = 0, len = 0;

#if defined(CONFIG_SYSFB) && !defined(CONFIG_X86)
	const struct screen_info *si = &sysfb_primary_display.screen;

	if (si->orig_video_isVGA == VIDEO_TYPE_EFI) {
		start = __screen_info_lfb_base(si);
		len = __screen_info_lfb_size(si, screen_info_video_type(si));
	}
#endif

	if (!start || !len) {
		for_each_compatible_node(np, NULL, "simple-framebuffer") {
			struct resource res;

			if (!of_device_is_available(np) ||
			    of_address_to_resource(np, 0, &res))
				continue;
			start = res.start;
			len = resource_size(&res);
			of_node_put(np);
			break;
		}
	}

	if (!start || !len)
		return false;

	*base = ALIGN_DOWN(start, PAGE_SIZE);
	*size = PAGE_ALIGN(start + len) - *base;
	return true;
}

/*
 * Whether MDSS may skip its core reset at probe and keep a pipeline the
 * firmware left running: on the first MDSS with a DSI controller to probe,
 * again when its probe was deferred, with a core reset to do later and a
 * firmware framebuffer.  Not with an eDP panel: it is probed over AUX before
 * the DPU initialises, and the reset the DPU does when there is no pipeline
 * to keep would hit its controller.
 */
bool msm_handoff_allowed(struct device *mdss_dev)
{
	struct device_node *child, *aux, *panel;
	bool dsi = false, edp = false;
	phys_addr_t base;
	size_t size;

	if (!fw_handoff ||
	    (msm_handoff.mdss_dev &&
	     (msm_handoff.mdss_dev != mdss_dev || !msm_handoff.candidate)) ||
	    !of_property_present(mdss_dev->of_node, "resets"))
		return false;

	for_each_available_child_of_node(mdss_dev->of_node, child) {
		if (of_device_is_compatible(child, "qcom,mdss-dsi-ctrl"))
			dsi = true;
		/* as msm_dp_display_get_connector_type() tells eDP */
		aux = of_get_child_by_name(child, "aux-bus");
		panel = of_get_child_by_name(aux, "panel");
		if (panel)
			edp = true;
		of_node_put(panel);
		of_node_put(aux);
	}

	return dsi && !edp && msm_handoff_fw_fb(&base, &size);
}

/* Whether @mdss_dev skipped its core reset and still keeps the firmware's pipeline */
bool msm_handoff_owns(struct device *mdss_dev)
{
	return msm_handoff.candidate && msm_handoff.mdss_dev == mdss_dev;
}

/*
 * Until the display controller's own runtime PM holds them, nothing in Linux
 * holds the clocks the firmware pipeline runs on.  Some are shared: the
 * display AXI clock is also a DSI host's bus clock, and that host's probe
 * enables and disables it once, which gates it and stops the pipeline.  Hold
 * all of the display controller's clocks from the MDSS probe on.  Those held
 * stay held across a deferred MDSS probe, which comes back for the others.
 */
int msm_handoff_hold_dpu_clocks(struct device *mdss_dev)
{
	struct device_node *np;
	struct clk *clk;
	int i, n, ret = 0;

	np = of_get_child_by_name(mdss_dev->of_node, "display-controller");
	if (!np)
		return 0;

	n = of_count_phandle_with_args(np, "clocks", "#clock-cells");
	n = min_t(int, n, ARRAY_SIZE(msm_handoff.dpu_clks));
	for (i = 0; i < n; i++) {
		if (msm_handoff.dpu_clks[i])
			continue;

		clk = of_clk_get(np, i);
		if (IS_ERR(clk)) {
			if (PTR_ERR(clk) == -EPROBE_DEFER)
				ret = -EPROBE_DEFER;
			else
				dev_warn(mdss_dev, "cannot get display controller clock %d: %pe\n",
					 i, clk);
			continue;
		}
		if (clk_prepare_enable(clk)) {
			dev_warn(mdss_dev, "cannot hold display controller clock %d\n", i);
			clk_put(clk);
			continue;
		}
		msm_handoff.dpu_clks[i] = clk;
	}
	of_node_put(np);

	return ret;
}

void msm_handoff_release_dpu_clocks(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(msm_handoff.dpu_clks); i++) {
		struct clk *clk = msm_handoff.dpu_clks[i];

		if (!clk)
			continue;
		clk_disable_unprepare(clk);
		clk_put(clk);
		msm_handoff.dpu_clks[i] = NULL;
	}
}

/*
 * Wait until the firmware's timing engine is early in the vertical front
 * porch, where the display does not fetch, so that an IOMMU attach and the
 * mapping that has to follow it complete before the next frame is fetched.
 * Without the line counter of a timing engine, or when its front porch is too
 * short to wait for, return at once.
 */
void msm_handoff_wait_blank(void)
{
	u32 line;

	if (!msm_handoff.line_count)
		return;

	if (read_poll_timeout(readl, line,
			      line >= msm_handoff.blank_start &&
			      line < msm_handoff.blank_end,
			      10, 100 * USEC_PER_MSEC, false,
			      msm_handoff.line_count))
		pr_warn("msm: no vertical blanking of the firmware display seen\n");
}

/* @kms holds the firmware pipeline now, see msm_handoff_end() */
void msm_handoff_start(struct msm_kms *kms)
{
	guard(mutex)(&msm_handoff_lock);
	msm_handoff.kms = kms;
	msm_handoff.active = true;
}

/*
 * Stop the firmware pipeline and drop what was held for it, before anything
 * else uses the display hardware: the first modeset of any display, a
 * DisplayPort controller resuming, system suspend, shutdown or teardown.  As
 * nothing else uses it yet, the display core reset this involves cannot hit
 * another display.
 */
void msm_handoff_end(void)
{
	guard(mutex)(&msm_handoff_lock);
	if (!msm_handoff.active)
		return;

	msm_handoff.kms->funcs->handoff_end(msm_handoff.kms);
	msm_handoff.active = false;
	msm_handoff.kms = NULL;
}
