/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#ifndef __MSM_DRV_H__
#define __MSM_DRV_H__

#include <linux/kernel.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/devfreq.h>
#include <linux/module.h>
#include <linux/component.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/list.h>
#include <linux/iommu.h>
#include <linux/types.h>
#include <linux/of_graph.h>
#include <linux/of_device.h>
#include <linux/sizes.h>
#include <linux/kthread.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/display/drm_dsc.h>
#include <drm/msm_drm.h>
#include <drm/drm_gem.h>

extern struct fault_attr fail_gem_alloc;
extern struct fault_attr fail_gem_iova;

struct drm_fb_helper;
struct drm_fb_helper_surface_size;

struct msm_kms;
struct msm_gpu;
struct msm_mmu;
struct msm_mdss;
struct msm_rd_state;
struct msm_gem_submit;
struct msm_fence_context;
struct msm_disp_state;

#define MAX_CRTCS      8

#define FRAC_16_16(mult, div)    (((mult) << 16) / (div))

enum msm_dp_controller {
	MSM_DP_CONTROLLER_0,
	MSM_DP_CONTROLLER_1,
	MSM_DP_CONTROLLER_2,
	MSM_DP_CONTROLLER_3,
	MSM_DP_CONTROLLER_COUNT,
};

enum msm_dsi_controller {
	MSM_DSI_CONTROLLER_0,
	MSM_DSI_CONTROLLER_1,
	MSM_DSI_CONTROLLER_COUNT,
};

#define MSM_GPU_MAX_RINGS 4

struct msm_drm_private {

	struct drm_device *dev;

	struct msm_kms *kms;
	int (*kms_init)(struct drm_device *dev);

	/* subordinate devices, if present: */
	struct platform_device *gpu_pdev;

	/* when we have more than one 'msm_gpu' these need to be an array: */
	struct msm_gpu *gpu;

	/* gpu is only set on open(), but we need this info earlier */
	bool is_a2xx;
	bool has_cached_coherent;

	struct msm_rd_state *rd;       /* debugfs to dump all submits */
	struct msm_rd_state *hangrd;   /* debugfs to dump hanging submits */

	/**
	 * total_mem: Total/global amount of memory backing GEM objects.
	 */
	atomic64_t total_mem;

	/**
	 * List of all GEM objects (mainly for debugfs, protected by obj_lock
	 * (acquire before per GEM object lock)
	 */
	struct list_head objects;
	struct mutex obj_lock;

	/**
	 * lru:
	 *
	 * The various LRU's that a GEM object is in at various stages of
	 * it's lifetime.  Objects start out in the unbacked LRU.  When
	 * pinned (for scannout or permanently mapped GPU buffers, like
	 * ringbuffer, memptr, fw, etc) it moves to the pinned LRU.  When
	 * unpinned, it moves into willneed or dontneed LRU depending on
	 * madvise state.  When backing pages are evicted (willneed) or
	 * purged (dontneed) it moves back into the unbacked LRU.
	 *
	 * The dontneed LRU is considered by the shrinker for objects
	 * that are candidate for purging, and the willneed LRU is
	 * considered for objects that could be evicted.
	 */
	struct {
		/**
		 * unbacked:
		 *
		 * The LRU for GEM objects without backing pages allocated.
		 * This mostly exists so that objects are always is one
		 * LRU.
		 */
		struct drm_gem_lru unbacked;

		/**
		 * pinned:
		 *
		 * The LRU for pinned GEM objects
		 */
		struct drm_gem_lru pinned;

		/**
		 * willneed:
		 *
		 * The LRU for unpinned GEM objects which are in madvise
		 * WILLNEED state (ie. can be evicted)
		 */
		struct drm_gem_lru willneed;

		/**
		 * dontneed:
		 *
		 * The LRU for unpinned GEM objects which are in madvise
		 * DONTNEED state (ie. can be purged)
		 */
		struct drm_gem_lru dontneed;
	} lru;

	struct notifier_block vmap_notifier;
	struct shrinker *shrinker;

	/**
	 * hangcheck_period: For hang detection, in ms
	 *
	 * Note that in practice, a submit/job will get at least two hangcheck
	 * periods, due to checking for progress being implemented as simply
	 * "have the CP position registers changed since last time?"
	 */
	unsigned int hangcheck_period;

	/** gpu_devfreq_config: Devfreq tuning config for the GPU. */
	struct devfreq_simple_ondemand_data gpu_devfreq_config;

	/**
	 * gpu_clamp_to_idle: Enable clamping to idle freq when inactive
	 */
	bool gpu_clamp_to_idle;

	/**
	 * disable_err_irq:
	 *
	 * Disable handling of GPU hw error interrupts, to force fallback to
	 * sw hangcheck timer.  Written (via debugfs) by igt tests to test
	 * the sw hangcheck mechanism.
	 */
	bool disable_err_irq;

	/**
	 * @fault_stall_lock:
	 *
	 * Serialize changes to stall-on-fault state.
	 */
	spinlock_t fault_stall_lock;

	/**
	 * @fault_stall_reenable_time:
	 *
	 * If stall_enabled is false, when to reenable stall-on-fault.
	 * Protected by @fault_stall_lock.
	 */
	ktime_t stall_reenable_time;

	/**
	 * @stall_enabled:
	 *
	 * Whether stall-on-fault is currently enabled. Protected by
	 * @fault_stall_lock.
	 */
	bool stall_enabled;
};

const struct msm_format *mdp_get_format(struct msm_kms *kms, uint32_t format, uint64_t modifier);

struct msm_pending_timer;

int msm_atomic_init_pending_timer(struct msm_pending_timer *timer,
		struct msm_kms *kms, int crtc_idx);
void msm_atomic_destroy_pending_timer(struct msm_pending_timer *timer);
void msm_atomic_commit_tail(struct drm_atomic_commit *state);
int msm_atomic_check(struct drm_device *dev, struct drm_atomic_commit *state);
struct drm_atomic_commit *msm_atomic_state_alloc(struct drm_device *dev);

int msm_crtc_enable_vblank(struct drm_crtc *crtc);
void msm_crtc_disable_vblank(struct drm_crtc *crtc);

int msm_register_mmu(struct drm_device *dev, struct msm_mmu *mmu);
void msm_unregister_mmu(struct drm_device *dev, struct msm_mmu *mmu);

struct drm_gpuvm *msm_kms_init_vm(struct drm_device *dev, struct device *mdss_dev);
struct msm_kms;
void msm_kms_handoff_unmap(struct msm_kms *kms);

/*
 * Keeping the display the firmware left lit (msm_handoff.c).
 *
 * The UEFI firmware leaves a DSI panel lit, with the DPU scanning out its
 * framebuffer.  Instead of resetting MDSS at probe, keep that pipeline running
 * until anything else needs the display hardware: the first modeset of any
 * display, a DisplayPort controller resuming (which probing its connector
 * does, just before the first modeset of a DRM client), system suspend,
 * shutdown or teardown.  msm_handoff_end() then stops the pipeline and resets
 * MDSS, and everything is initialised from scratch, as without this.
 *
 * With msm.fw_handoff=2, DisplayPort controllers resuming do not end it; the
 * MDSS reset at its end then sets up again those that are active.  And the
 * first modeset of the display takes the pipeline over as it runs, without
 * stopping it, when it runs the mode asked for through the blocks assigned to
 * it, but for the vertical front porch; see msm_handoff_adopt().
 */
struct msm_handoff {
	struct device *mdss_dev;	/* whose core reset was skipped at probe */
	bool candidate;		/* until the handoff is abandoned or ends */
	bool active;		/* the firmware pipeline was found, its resources are held */
	struct msm_kms *kms;	/* holding them */
	phys_addr_t fb_base;	/* firmware scanout buffer, identity-mapped until the end */
	size_t fb_size;
	struct msm_mmu *mmu;	/* set when it is mapped */
	struct drm_mm_node fb_node;
	/* the display controller's clocks by index, held from the MDSS probe on */
	struct clk *dpu_clks[8];
	/* the firmware timing engine, to time the IOMMU attach into blanking */
	void __iomem *line_count;
	u32 blank_start, blank_end;	/* lines early in its vertical front porch */
	/* the CRTCs of the commit taking the pipeline over, until it is taken */
	u32 adopted_crtcs;
};

extern struct msm_handoff msm_handoff;
bool msm_handoff_allowed(struct device *mdss_dev);
bool msm_handoff_owns(struct device *mdss_dev);
bool msm_handoff_fw_fb(phys_addr_t *base, size_t *size);
int msm_handoff_hold_dpu_clocks(struct device *mdss_dev);
void msm_handoff_release_dpu_clocks(void);
void msm_handoff_wait_blank(void);
void msm_handoff_start(struct msm_kms *kms);
void msm_handoff_end(void);
bool msm_handoff_keeps_dp(void);
bool msm_handoff_may_adopt(void);
void msm_handoff_dp_resume_begin(void);
void msm_handoff_dp_resume_end(void);
void msm_handoff_end_locked(void);
void msm_handoff_lock(void);
void msm_handoff_unlock(void);
bool msm_handoff_active_locked(void);
void msm_handoff_adopt(u32 crtc_mask);
void msm_handoff_commit_done(u32 crtc_mask);
void msm_mdss_handoff_reset(struct device *mdss_dev);
bool msm_use_mmu(struct drm_device *dev);

int msm_ioctl_gem_submit(struct drm_device *dev, void *data,
			 struct drm_file *file);
int msm_ioctl_vm_bind(struct drm_device *dev, void *data,
		      struct drm_file *file);

int msm_perfcntr_resume(struct msm_gpu *gpu);
void msm_perfcntr_suspend(struct msm_gpu *gpu);
int msm_ioctl_perfcntr_config(struct drm_device *dev, void *data,
			     struct drm_file *file);

struct msm_perfcntr_state * msm_perfcntr_init(struct msm_gpu *gpu);
void msm_perfcntr_cleanup(struct msm_gpu *gpu);

#ifdef CONFIG_DEBUG_FS
unsigned long msm_gem_shrinker_shrink(struct drm_device *dev, unsigned long nr_to_scan);
#endif

int msm_gem_shrinker_init(struct drm_device *dev);
void msm_gem_shrinker_cleanup(struct drm_device *dev);

struct sg_table *msm_gem_prime_get_sg_table(struct drm_gem_object *obj);
int msm_gem_prime_vmap(struct drm_gem_object *obj, struct iosys_map *map);
void msm_gem_prime_vunmap(struct drm_gem_object *obj, struct iosys_map *map);
struct drm_gem_object *msm_gem_prime_import(struct drm_device *dev, struct dma_buf *buf);
struct drm_gem_object *msm_gem_prime_import_sg_table(struct drm_device *dev,
		struct dma_buf_attachment *attach, struct sg_table *sg);
struct dma_buf *msm_gem_prime_export(struct drm_gem_object *obj, int flags);
int msm_gem_prime_pin(struct drm_gem_object *obj);
void msm_gem_prime_unpin(struct drm_gem_object *obj);

int msm_framebuffer_prepare(struct drm_framebuffer *fb, bool needs_dirtyfb);
void msm_framebuffer_cleanup(struct drm_framebuffer *fb, bool needed_dirtyfb);
uint32_t msm_framebuffer_iova(struct drm_framebuffer *fb, int plane);
struct drm_gem_object *msm_framebuffer_bo(struct drm_framebuffer *fb, int plane);
const struct msm_format *msm_framebuffer_format(struct drm_framebuffer *fb);
struct drm_framebuffer *msm_framebuffer_create(struct drm_device *dev,
		struct drm_file *file, const struct drm_format_info *info,
		const struct drm_mode_fb_cmd2 *mode_cmd);

#ifdef CONFIG_DRM_MSM_KMS_FBDEV
int msm_fbdev_driver_fbdev_probe(struct drm_fb_helper *helper,
				 struct drm_fb_helper_surface_size *sizes);
#define MSM_FBDEV_DRIVER_OPS \
	.fbdev_probe = msm_fbdev_driver_fbdev_probe
#else
#define MSM_FBDEV_DRIVER_OPS \
	.fbdev_probe = NULL
#endif

struct hdmi;
#ifdef CONFIG_DRM_MSM_HDMI
int msm_hdmi_modeset_init(struct hdmi *hdmi, struct drm_device *dev,
		struct drm_encoder *encoder);
void __init msm_hdmi_register(void);
void __exit msm_hdmi_unregister(void);
#else
static inline int msm_hdmi_modeset_init(struct hdmi *hdmi, struct drm_device *dev,
		struct drm_encoder *encoder)
{
	return -EINVAL;
}
static inline void __init msm_hdmi_register(void) {}
static inline void __exit msm_hdmi_unregister(void) {}
#endif

struct msm_dsi;
#ifdef CONFIG_DRM_MSM_DSI
int dsi_dev_attach(struct platform_device *pdev);
void dsi_dev_detach(struct platform_device *pdev);
void __init msm_dsi_register(void);
void __exit msm_dsi_unregister(void);
int msm_dsi_modeset_init(struct msm_dsi *msm_dsi, struct drm_device *dev,
			 struct drm_encoder *encoder);
void msm_dsi_snapshot(struct msm_disp_state *disp_state, struct msm_dsi *msm_dsi);
bool msm_dsi_is_cmd_mode(struct msm_dsi *msm_dsi);
bool msm_dsi_is_bonded_dsi(struct msm_dsi *msm_dsi);
bool msm_dsi_is_master_dsi(struct msm_dsi *msm_dsi);
bool msm_dsi_wide_bus_enabled(struct msm_dsi *msm_dsi);
struct drm_dsc_config *msm_dsi_get_dsc_config(struct msm_dsi *msm_dsi);
const char *msm_dsi_get_te_source(struct msm_dsi *msm_dsi);
void msm_dsi_handoff_hold(struct msm_dsi *msm_dsi);
void msm_dsi_handoff_release(struct msm_dsi *msm_dsi);
int msm_dsi_handoff_check_adopt(struct msm_dsi *msm_dsi,
				const struct drm_display_mode *mode,
				char *msg, size_t len);
void msm_dsi_handoff_adopt(struct msm_dsi *msm_dsi);
int msm_dsi_check_retime(struct msm_dsi *msm_dsi,
			 const struct drm_display_mode *old_mode,
			 const struct drm_display_mode *new_mode);
int msm_dsi_retime_begin(struct msm_dsi *msm_dsi,
			 const struct drm_display_mode *mode);
bool msm_dsi_retime_commit(struct msm_dsi *msm_dsi);
void msm_dsi_retime_end(struct msm_dsi *msm_dsi, bool done);
#else
static inline void __init msm_dsi_register(void)
{
}
static inline void __exit msm_dsi_unregister(void)
{
}
static inline int msm_dsi_modeset_init(struct msm_dsi *msm_dsi,
				       struct drm_device *dev,
				       struct drm_encoder *encoder)
{
	return -EINVAL;
}
static inline void msm_dsi_snapshot(struct msm_disp_state *disp_state, struct msm_dsi *msm_dsi)
{
}
static inline bool msm_dsi_is_cmd_mode(struct msm_dsi *msm_dsi)
{
	return false;
}
static inline bool msm_dsi_is_bonded_dsi(struct msm_dsi *msm_dsi)
{
	return false;
}
static inline bool msm_dsi_is_master_dsi(struct msm_dsi *msm_dsi)
{
	return false;
}
static inline bool msm_dsi_wide_bus_enabled(struct msm_dsi *msm_dsi)
{
	return false;
}

static inline struct drm_dsc_config *msm_dsi_get_dsc_config(struct msm_dsi *msm_dsi)
{
	return NULL;
}

static inline void msm_dsi_handoff_hold(struct msm_dsi *msm_dsi)
{
}

static inline void msm_dsi_handoff_release(struct msm_dsi *msm_dsi)
{
}

static inline int msm_dsi_handoff_check_adopt(struct msm_dsi *msm_dsi,
					      const struct drm_display_mode *mode,
					      char *msg, size_t len)
{
	return -ENODEV;
}

static inline void msm_dsi_handoff_adopt(struct msm_dsi *msm_dsi)
{
}

static inline const char *msm_dsi_get_te_source(struct msm_dsi *msm_dsi)
{
	return NULL;
}

static inline int msm_dsi_check_retime(struct msm_dsi *msm_dsi,
				       const struct drm_display_mode *old_mode,
				       const struct drm_display_mode *new_mode)
{
	return -ENODEV;
}

static inline int msm_dsi_retime_begin(struct msm_dsi *msm_dsi,
				       const struct drm_display_mode *mode)
{
	return -ENODEV;
}

static inline bool msm_dsi_retime_commit(struct msm_dsi *msm_dsi)
{
	return false;
}

static inline void msm_dsi_retime_end(struct msm_dsi *msm_dsi, bool done)
{
}
#endif

struct msm_dp;
#ifdef CONFIG_DRM_MSM_DP
int __init msm_dp_register(void);
void __exit msm_dp_unregister(void);
int msm_dp_modeset_init(struct msm_dp *dp_display, struct drm_device *dev,
			 struct drm_encoder *encoder, bool yuv_supported);
void msm_dp_snapshot(struct msm_disp_state *disp_state, struct msm_dp *dp_display);
bool msm_dp_needs_periph_flush(const struct msm_dp *dp_display,
			       const struct drm_display_mode *mode);
bool msm_dp_wide_bus_available(const struct msm_dp *dp_display);
bool msm_dp_handoff_reset_begin(struct msm_dp *dp_display);
void msm_dp_handoff_reset_end(struct msm_dp *dp_display);

#else
static inline int __init msm_dp_register(void)
{
	return -EINVAL;
}
static inline void __exit msm_dp_unregister(void)
{
}
static inline int msm_dp_modeset_init(struct msm_dp *dp_display,
				       struct drm_device *dev,
				       struct drm_encoder *encoder,
				       bool yuv_supported)
{
	return -EINVAL;
}

static inline void msm_dp_snapshot(struct msm_disp_state *disp_state, struct msm_dp *dp_display)
{
}

static inline bool msm_dp_needs_periph_flush(const struct msm_dp *dp_display,
					     const struct drm_display_mode *mode)
{
	return false;
}

static inline bool msm_dp_wide_bus_available(const struct msm_dp *dp_display)
{
	return false;
}

static inline bool msm_dp_handoff_reset_begin(struct msm_dp *dp_display)
{
	return false;
}

static inline void msm_dp_handoff_reset_end(struct msm_dp *dp_display)
{
}

#endif

#ifdef CONFIG_DRM_MSM_MDP4
void msm_mdp4_register(void);
void msm_mdp4_unregister(void);
int msm_count_mdp4(void);
#else
static inline void msm_mdp4_register(void) {}
static inline void msm_mdp4_unregister(void) {}
static inline int msm_count_mdp4(void) { return 0; }
#endif

#ifdef CONFIG_DRM_MSM_MDP5
void msm_mdp_register(void);
void msm_mdp_unregister(void);
#else
static inline void msm_mdp_register(void) {}
static inline void msm_mdp_unregister(void) {}
#endif

#ifdef CONFIG_DRM_MSM_DPU
void msm_dpu_register(void);
void msm_dpu_unregister(void);
#else
static inline void msm_dpu_register(void) {}
static inline void msm_dpu_unregister(void) {}
#endif

#ifdef CONFIG_DRM_MSM_MDSS
void msm_mdss_register(void);
void msm_mdss_unregister(void);
int msm_count_mdss(void);
#else
static inline void msm_mdss_register(void) {}
static inline void msm_mdss_unregister(void) {}
static inline int msm_count_mdss(void) { return 0; }
#endif

#ifdef CONFIG_DEBUG_FS
void msm_framebuffer_describe(struct drm_framebuffer *fb, struct seq_file *m);
int msm_debugfs_late_init(struct drm_device *dev);
int msm_rd_debugfs_init(struct drm_minor *minor);
void msm_rd_debugfs_cleanup(struct msm_drm_private *priv);
__printf(3, 4)
void msm_rd_dump_submit(struct msm_rd_state *rd, struct msm_gem_submit *submit,
		const char *fmt, ...);
#else
static inline int msm_debugfs_late_init(struct drm_device *dev) { return 0; }
__printf(3, 4)
static inline void msm_rd_dump_submit(struct msm_rd_state *rd,
			struct msm_gem_submit *submit,
			const char *fmt, ...) {}
static inline void msm_rd_debugfs_cleanup(struct msm_drm_private *priv) {}
#endif

struct clk *msm_clk_get(struct platform_device *pdev, const char *name);

struct clk *msm_clk_bulk_get_clock(struct clk_bulk_data *bulk, int count,
	const char *name);
void __iomem *msm_ioremap(struct platform_device *pdev, const char *name);
void __iomem *msm_ioremap_size(struct platform_device *pdev, const char *name,
		phys_addr_t *size);
void __iomem *msm_ioremap_quiet(struct platform_device *pdev, const char *name);
void __iomem *msm_ioremap_mdss(struct platform_device *mdss_pdev,
			       struct platform_device *dev,
			       const char *name);

struct icc_path *msm_icc_get(struct device *dev, const char *name);

static inline void msm_rmw(void __iomem *addr, u32 mask, u32 or)
{
	u32 val = readl(addr);

	val &= ~mask;
	writel(val | or, addr);
}

/**
 * struct msm_hrtimer_work - a helper to combine an hrtimer with kthread_work
 *
 * @timer: hrtimer to control when the kthread work is triggered
 * @work:  the kthread work
 * @worker: the kthread worker the work will be scheduled on
 */
struct msm_hrtimer_work {
	struct hrtimer timer;
	struct kthread_work work;
	struct kthread_worker *worker;
};

void msm_hrtimer_queue_work(struct msm_hrtimer_work *work,
			    ktime_t wakeup_time,
			    enum hrtimer_mode mode);
void msm_hrtimer_work_init(struct msm_hrtimer_work *work,
			   struct kthread_worker *worker,
			   kthread_work_func_t fn,
			   clockid_t clock_id,
			   enum hrtimer_mode mode);

/* Helper for returning a UABI error with optional logging which can make
 * it easier for userspace to understand what it is doing wrong.
 */
#define UERR(err, drm, fmt, ...) \
	({ DRM_DEV_DEBUG_DRIVER((drm)->dev, fmt, ##__VA_ARGS__); -(err); })

#define DBG(fmt, ...) DRM_DEBUG_DRIVER(fmt"\n", ##__VA_ARGS__)
#define VERB(fmt, ...) if (0) DRM_DEBUG_DRIVER(fmt"\n", ##__VA_ARGS__)

/* for the generated headers: */
#define INVALID_IDX(idx) ({BUG(); 0;})
#define fui(x)                ({BUG(); 0;})
#define _mesa_float_to_half(x) ({BUG(); 0;})


#define FIELD(val, name) (((val) & name ## __MASK) >> name ## __SHIFT)

/* for conditionally setting boolean flag(s): */
#define COND(bool, val) ((bool) ? (val) : 0)

static inline unsigned long timeout_to_jiffies(const ktime_t *timeout)
{
	ktime_t now = ktime_get();

	if (ktime_compare(*timeout, now) <= 0)
		return 0;

	ktime_t rem = ktime_sub(*timeout, now);
	s64 remaining_jiffies = ktime_divns(rem, NSEC_PER_SEC / HZ);
	return clamp(remaining_jiffies, 1LL, (s64)INT_MAX);
}

/* Driver helpers */

extern const struct component_master_ops msm_drm_ops;

int msm_kms_pm_prepare(struct device *dev);
void msm_kms_pm_complete(struct device *dev);

int msm_gpu_probe(struct platform_device *pdev,
		  const struct component_ops *ops);
void msm_gpu_remove(struct platform_device *pdev,
		    const struct component_ops *ops);
int msm_drv_probe(struct device *dev,
	int (*kms_init)(struct drm_device *dev),
	struct msm_kms *kms);
void msm_kms_shutdown(struct platform_device *pdev);

bool msm_disp_drv_should_bind(struct device *dev, bool dpu_driver);

bool msm_separate_gpu_kms_components(void);

#endif /* __MSM_DRV_H__ */
