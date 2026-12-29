// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the OSD layer of the Sunplus GEMINI 8368-U
 *
 * The timing generator and the panel are set up by the boot loader. The OSD
 * block reads a small header from memory once per frame. It describes the
 * size, the format and the address of the picture, all in big endian order.
 *
 * The interrupt of the timing generator is not known, so that the end of a
 * frame is derived from its line counter with a timer.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* OSD */
#define OSD_ENABLE		0x04
#define OSD_HEADER_ADDR		0x08

/* Timing generator */
#define TGEN_LINE		0x34
#define TGEN_LINE_MASK		GENMASK(11, 0)

/* Header, the words are stored in big endian order */
#define HDR_WORDS		8
#define HDR0_FORMAT		GENMASK(31, 24)
#define HDR0_FORMAT_RGB565	0x8
#define HDR0_FORMAT_ARGB8888	0xe
#define HDR0_PIXEL_ALPHA	BIT(12)
#define HDR1_HEIGHT		GENMASK(31, 16)
#define HDR1_WIDTH		GENMASK(15, 0)
#define HDR5_ENABLE		BIT(16)
#define HDR5_STRIDE		GENMASK(15, 0)
#define HDR6_LAST		0xffffffe0

#define GEMINI_HDISPLAY		800
#define GEMINI_VDISPLAY		480
#define GEMINI_HTOTAL		1099
#define GEMINI_VTOTAL		548

struct gemini_drm {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode mode;

	void __iomem *osd;
	void __iomem *tgen;
	__be32 *header;
	dma_addr_t header_dma;

	struct hrtimer timer;
	u32 line_ns;
};

#define to_gemini(d) container_of(d, struct gemini_drm, drm)

static u32 gemini_line(struct gemini_drm *g)
{
	return FIELD_GET(TGEN_LINE_MASK, readl(g->tgen + TGEN_LINE));
}

/* Time until the picture has been sent and the blanking has begun */
static ktime_t gemini_time_to_vblank(struct gemini_drm *g)
{
	u32 line = gemini_line(g);
	u32 lines = GEMINI_VDISPLAY + 2;

	if (line >= GEMINI_VDISPLAY)
		lines += GEMINI_VTOTAL;

	return ns_to_ktime((u64)(lines - line) * g->line_ns);
}

static enum hrtimer_restart gemini_vblank_timer(struct hrtimer *timer)
{
	struct gemini_drm *g = container_of(timer, struct gemini_drm, timer);

	/* The timer and the panel run from different clocks */
	if (gemini_line(g) >= GEMINI_VDISPLAY)
		drm_crtc_handle_vblank(&g->crtc);
	hrtimer_forward_now(timer, gemini_time_to_vblank(g));

	return HRTIMER_RESTART;
}

static int gemini_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct gemini_drm *g = to_gemini(crtc->dev);

	hrtimer_start(&g->timer, gemini_time_to_vblank(g), HRTIMER_MODE_REL);

	return 0;
}

static void gemini_crtc_disable_vblank(struct drm_crtc *crtc)
{
	/* The timer takes the vblank locks, do not wait for it here */
	hrtimer_try_to_cancel(&to_gemini(crtc->dev)->timer);
}

static void gemini_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	drm_crtc_vblank_on(crtc);
}

static void gemini_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	drm_crtc_vblank_off(crtc);
}

static void gemini_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct drm_pending_vblank_event *event = crtc->state->event;

	if (!event)
		return;

	crtc->state->event = NULL;
	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->active && !drm_crtc_vblank_get(crtc))
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs gemini_crtc_helper_funcs = {
	.atomic_check = drm_crtc_helper_atomic_check,
	.atomic_enable = gemini_crtc_atomic_enable,
	.atomic_disable = gemini_crtc_atomic_disable,
	.atomic_flush = gemini_crtc_atomic_flush,
};

static const struct drm_crtc_funcs gemini_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = gemini_crtc_enable_vblank,
	.disable_vblank = gemini_crtc_disable_vblank,
};

static int gemini_plane_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;

	if (new->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);

	return drm_atomic_helper_check_plane_state(new, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, false);
}

static void gemini_plane_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct gemini_drm *g = to_gemini(plane->dev);
	struct drm_framebuffer *fb = new->fb;
	u32 format = HDR0_FORMAT_ARGB8888;

	if (!fb)
		return;

	if (fb->format->format == DRM_FORMAT_RGB565)
		format = HDR0_FORMAT_RGB565;

	g->header[0] = cpu_to_be32(FIELD_PREP(HDR0_FORMAT, format) |
				   HDR0_PIXEL_ALPHA);
	g->header[1] = cpu_to_be32(FIELD_PREP(HDR1_HEIGHT, GEMINI_VDISPLAY) |
				   FIELD_PREP(HDR1_WIDTH, GEMINI_HDISPLAY));
	g->header[5] = cpu_to_be32(HDR5_ENABLE |
				   FIELD_PREP(HDR5_STRIDE, fb->pitches[0] /
					      fb->format->cpp[0]));
	g->header[6] = cpu_to_be32(HDR6_LAST);
	g->header[7] = cpu_to_be32(drm_fb_dma_get_gem_addr(fb, new, 0));
	dma_wmb();

	writel(g->header_dma, g->osd + OSD_HEADER_ADDR);
	writel(1, g->osd + OSD_ENABLE);
}

static void gemini_plane_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	writel(0, to_gemini(plane->dev)->osd + OSD_ENABLE);
}

static const struct drm_plane_helper_funcs gemini_plane_helper_funcs = {
	.atomic_check = gemini_plane_atomic_check,
	.atomic_update = gemini_plane_atomic_update,
	.atomic_disable = gemini_plane_atomic_disable,
};

static const struct drm_plane_funcs gemini_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 gemini_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
};

static int gemini_connector_get_modes(struct drm_connector *connector)
{
	struct gemini_drm *g = to_gemini(connector->dev);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &g->mode);
	if (!mode)
		return 0;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_connector_helper_funcs gemini_connector_helper_funcs = {
	.get_modes = gemini_connector_get_modes,
};

static const struct drm_connector_funcs gemini_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_funcs gemini_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_mode_config_funcs gemini_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* The pixel clock belongs to the boot loader, measure it */
static int gemini_measure_mode(struct gemini_drm *g)
{
	struct drm_display_mode *mode = &g->mode;
	u32 line, wraps = 0, last = gemini_line(g);
	ktime_t start = 0, end = 0, limit = ktime_add_ms(ktime_get(), 500);
	u64 frame;

	while (wraps < 5) {
		line = gemini_line(g);
		if (line < last) {
			end = ktime_get();
			if (!wraps++)
				start = end;
		} else if (ktime_after(ktime_get(), limit)) {
			return -ETIMEDOUT;
		}
		last = line;
	}

	frame = div_u64(ktime_to_ns(ktime_sub(end, start)), 4);
	g->line_ns = div_u64(frame, GEMINI_VTOTAL);

	mode->hdisplay = GEMINI_HDISPLAY;
	mode->hsync_start = GEMINI_HDISPLAY + 40;
	mode->hsync_end = GEMINI_HDISPLAY + 88;
	mode->htotal = GEMINI_HTOTAL;
	mode->vdisplay = GEMINI_VDISPLAY;
	mode->vsync_start = GEMINI_VDISPLAY + 13;
	mode->vsync_end = GEMINI_VDISPLAY + 16;
	mode->vtotal = GEMINI_VTOTAL;
	mode->clock = div64_u64((u64)GEMINI_HTOTAL * GEMINI_VTOTAL * USEC_PER_SEC,
				frame);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);

	return 0;
}

DEFINE_DRM_GEM_DMA_FOPS(gemini_fops);

static const struct drm_driver gemini_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &gemini_fops,
	.name = "sunplus-gemini",
	.desc = "Sunplus GEMINI display",
	.major = 1,
	.minor = 0,
	DRM_GEM_DMA_DRIVER_OPS,
};

static int gemini_modeset_init(struct gemini_drm *g)
{
	struct drm_device *drm = &g->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = GEMINI_HDISPLAY;
	drm->mode_config.max_width = GEMINI_HDISPLAY;
	drm->mode_config.min_height = GEMINI_VDISPLAY;
	drm->mode_config.max_height = GEMINI_VDISPLAY * 3;
	drm->mode_config.funcs = &gemini_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &g->plane, 1, &gemini_plane_funcs,
				       gemini_formats, ARRAY_SIZE(gemini_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&g->plane, &gemini_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(drm, &g->crtc, &g->plane, NULL,
					&gemini_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&g->crtc, &gemini_crtc_helper_funcs);

	ret = drm_encoder_init(drm, &g->encoder, &gemini_encoder_funcs,
			       DRM_MODE_ENCODER_DPI, NULL);
	if (ret)
		return ret;
	g->encoder.possible_crtcs = drm_crtc_mask(&g->crtc);

	ret = drm_connector_init(drm, &g->connector, &gemini_connector_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret)
		return ret;
	drm_connector_helper_add(&g->connector, &gemini_connector_helper_funcs);
	g->connector.display_info.width_mm = 148;
	g->connector.display_info.height_mm = 89;

	ret = drm_connector_attach_encoder(&g->connector, &g->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

static int gemini_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gemini_drm *g;
	int ret;

	g = devm_drm_dev_alloc(dev, &gemini_driver, struct gemini_drm, drm);
	if (IS_ERR(g))
		return PTR_ERR(g);

	g->osd = devm_platform_ioremap_resource_byname(pdev, "osd");
	if (IS_ERR(g->osd))
		return PTR_ERR(g->osd);

	g->tgen = devm_platform_ioremap_resource_byname(pdev, "tgen");
	if (IS_ERR(g->tgen))
		return PTR_ERR(g->tgen);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	g->header = dmam_alloc_coherent(dev, HDR_WORDS * sizeof(*g->header),
					&g->header_dma, GFP_KERNEL);
	if (!g->header)
		return -ENOMEM;

	hrtimer_setup(&g->timer, gemini_vblank_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	ret = gemini_measure_mode(g);
	if (ret)
		return dev_err_probe(dev, ret, "the display is not running\n");

	ret = gemini_modeset_init(g);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, g);

	return drm_dev_register(&g->drm, 0);
}

static void gemini_remove(struct platform_device *pdev)
{
	struct gemini_drm *g = platform_get_drvdata(pdev);

	drm_dev_unplug(&g->drm);
	drm_atomic_helper_shutdown(&g->drm);
	hrtimer_cancel(&g->timer);
}

static void gemini_shutdown(struct platform_device *pdev)
{
	struct gemini_drm *g = platform_get_drvdata(pdev);

	if (g)
		drm_atomic_helper_shutdown(&g->drm);
}

static const struct of_device_id gemini_of_match[] = {
	{ .compatible = "sunplus,gemini-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_of_match);

static struct platform_driver gemini_platform_driver = {
	.probe = gemini_probe,
	.remove = gemini_remove,
	.shutdown = gemini_shutdown,
	.driver = {
		.name = "sunplus-gemini-drm",
		.of_match_table = gemini_of_match,
	},
};
module_platform_driver(gemini_platform_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U display driver");
MODULE_LICENSE("GPL");
