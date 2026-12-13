// SPDX-License-Identifier: GPL-2.0-only
/*
 * OPTIONAL, not for upstream: DRM front end for the Sharp Zaurus (Cxx00) LCD.
 *
 * The LCD is a 480x640 portrait panel that is scanned out by pxafb. Most
 * people use it as 640x480 landscape. This driver exposes a rotated landscape
 * KMS device on top of pxafb: the panel hardware stays with pxafb (timings,
 * QVGA switch, power), this driver only owns a shadow buffer, converts and
 * rotates the damaged rectangles into the pxafb frame buffer.
 *
 *   logical (DRM)   physical (pxafb)
 *   640x480         480x640        (rotate 1 or 3)
 *   320x240         240x320        QVGA, the panel doubles the pixels
 *
 * Rotation numbers follow fbcon: 0 normal, 1 clockwise (the usual Zaurus
 * landscape), 2 upside down, 3 counter clockwise. Kernel parameter
 * pxafb_drm.rotate=N.
 *
 * The device is created by pxafb at probe time with a pointer to its fb_info.
 */

#include <linux/console.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/delay.h>
#include <linux/fbcon.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/platform_device.h>
#include <linux/platform_data/pxafb-drm.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_rect.h>

#define DRIVER_NAME	"pxafb-drm"

static unsigned int rotate = CONFIG_DRM_PXAFB_ROTATE_DEFAULT;
module_param(rotate, uint, 0444);
MODULE_PARM_DESC(rotate, "content rotation 0..3 as in fbcon, 1 = clockwise (default from Kconfig)");

/*
 * After a QVGA <-> VGA switch the first picture is shifted by half a line.
 * The panel timing chip (corgi_lcd) only gets its resolution and phase
 * registers re-sent on a mode change, boot uses the full power-on sequence
 * and is always aligned. So blank and unblank the LCD after such a switch:
 * the lcd class then runs the full power off / on. Value: milliseconds to
 * wait after each step, 0 = off (A/B test:
 * echo 0 > /sys/module/pxafb_drm/parameters/modeset_blank).
 */
static unsigned int modeset_blank = 200;
module_param(modeset_blank, uint, 0644);
MODULE_PARM_DESC(modeset_blank, "ms to wait after blank and unblank around a QVGA/VGA switch, 0 = off");

static unsigned int pxadrm_dbg = 12;	/* first flushes are logged */
module_param_named(debug, pxadrm_dbg, uint, 0644);
MODULE_PARM_DESC(debug, "number of flush calls still to be logged");

#define MAX_MODES	2
#define TILE		32	/* pixels per tile side: keeps source and destination in the cache */

struct pxadrm_mode {
	u32 nw, nh;	/* native (pxafb) size */
	u32 w, h;	/* logical (DRM) size */
	struct drm_display_mode dm;
};

struct pxadrm {
	struct drm_device drm;
	struct fb_info *fb;
	struct device *fbdev;		/* DMA device of pxafb */
	unsigned int rot;
	struct pxadrm_mode modes[MAX_MODES];
	unsigned int nmodes;
	struct pxadrm_mode *cur;	/* mode last programmed into pxafb */
	void *scratch;			/* RGB565 copy of an XRGB8888 frame (logical size) */
	dma_addr_t dma;			/* streaming mapping of the pxafb memory, 0 if not needed */
	size_t dma_len;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
};

static inline struct pxadrm *to_pxadrm(struct drm_device *drm)
{
	return container_of(drm, struct pxadrm, drm);
}

/* ---- rotation kernels, 16 bpp, 4x4 pixel blocks through 32-bit words ---- */

/* clockwise: logical (x, y) -> native (H - 1 - y, x). r = source block, o = destination block. */
static inline void blk_cw(const u8 *r, unsigned int ss, u8 *o, unsigned int ds)
{
	const u32 *d = (const u32 *)r;
	const u32 *c = (const u32 *)(r + ss);
	const u32 *b = (const u32 *)(r + 2 * ss);
	const u32 *a = (const u32 *)(r + 3 * ss);
	u32 a0 = a[0], a1 = a[1], b0 = b[0], b1 = b[1];
	u32 c0 = c[0], c1 = c[1], d0 = d[0], d1 = d[1];
	u32 *o0 = (u32 *)o, *o1 = (u32 *)(o + ds);
	u32 *o2 = (u32 *)(o + 2 * ds), *o3 = (u32 *)(o + 3 * ds);

	o0[0] = (a0 & 0xffff) | (b0 << 16);
	o0[1] = (c0 & 0xffff) | (d0 << 16);
	o1[0] = (a0 >> 16) | (b0 & 0xffff0000);
	o1[1] = (c0 >> 16) | (d0 & 0xffff0000);
	o2[0] = (a1 & 0xffff) | (b1 << 16);
	o2[1] = (c1 & 0xffff) | (d1 << 16);
	o3[0] = (a1 >> 16) | (b1 & 0xffff0000);
	o3[1] = (c1 >> 16) | (d1 & 0xffff0000);
}

/* counter clockwise: logical (x, y) -> native (y, W - 1 - x). o = destination block, lowest native row first. */
static inline void blk_ccw(const u8 *r, unsigned int ss, u8 *o, unsigned int ds)
{
	const u32 *p0 = (const u32 *)r;
	const u32 *p1 = (const u32 *)(r + ss);
	const u32 *p2 = (const u32 *)(r + 2 * ss);
	const u32 *p3 = (const u32 *)(r + 3 * ss);
	u32 a0 = p0[0], a1 = p0[1], b0 = p1[0], b1 = p1[1];
	u32 c0 = p2[0], c1 = p2[1], d0 = p3[0], d1 = p3[1];
	u32 *o0 = (u32 *)o, *o1 = (u32 *)(o + ds);
	u32 *o2 = (u32 *)(o + 2 * ds), *o3 = (u32 *)(o + 3 * ds);

	/* o0 holds logical column x+3, o3 column x */
	o3[0] = (a0 & 0xffff) | (b0 << 16);
	o3[1] = (c0 & 0xffff) | (d0 << 16);
	o2[0] = (a0 >> 16) | (b0 & 0xffff0000);
	o2[1] = (c0 >> 16) | (d0 & 0xffff0000);
	o1[0] = (a1 & 0xffff) | (b1 << 16);
	o1[1] = (c1 & 0xffff) | (d1 << 16);
	o0[0] = (a1 >> 16) | (b1 & 0xffff0000);
	o0[1] = (c1 >> 16) | (d1 & 0xffff0000);
}

/*
 * Rotate the logical rectangle clip (multiples of 4 in x and y) of an RGB565
 * source of logical size w x h into the native frame buffer.
 */
static void pxadrm_rotate(struct pxadrm *p, const u8 *src, unsigned int sp,
			  const struct drm_rect *clip, u32 w, u32 h)
{
	u8 *dst = (u8 __force *)p->fb->screen_base;
	unsigned int dp = p->fb->fix.line_length;
	int tx, ty, x, y;

	switch (p->rot) {
	case 1:
		for (ty = clip->y1; ty < clip->y2; ty += TILE)
			for (tx = clip->x1; tx < clip->x2; tx += TILE)
				for (y = ty; y < min(ty + TILE, clip->y2); y += 4)
					for (x = tx; x < min(tx + TILE, clip->x2); x += 4)
						blk_cw(src + y * sp + x * 2, sp,
						       dst + x * dp + (h - 4 - y) * 2, dp);
		break;
	case 3:
		for (ty = clip->y1; ty < clip->y2; ty += TILE)
			for (tx = clip->x1; tx < clip->x2; tx += TILE)
				for (y = ty; y < min(ty + TILE, clip->y2); y += 4)
					for (x = tx; x < min(tx + TILE, clip->x2); x += 4)
						blk_ccw(src + y * sp + x * 2, sp,
							dst + (w - 4 - x) * dp + y * 2, dp);
		break;
	case 2:
		for (y = clip->y1; y < clip->y2; y++) {
			const u16 *s = (const u16 *)(src + y * sp);
			u16 *d = (u16 *)(dst + (h - 1 - y) * dp);

			for (x = clip->x1; x < clip->x2; x++)
				d[w - 1 - x] = s[x];
		}
		break;
	default:
		for (y = clip->y1; y < clip->y2; y++)
			memcpy(dst + y * dp + clip->x1 * 2, src + y * sp + clip->x1 * 2,
			       (clip->x2 - clip->x1) * 2);
		break;
	}
}

/* Native rows touched by a logical rectangle, for the cache clean. */
static void pxadrm_native_rows(struct pxadrm *p, const struct drm_rect *c, u32 w, u32 h,
			       unsigned int *r1, unsigned int *r2)
{
	switch (p->rot) {
	case 1:
		*r1 = c->x1;
		*r2 = c->x2;
		break;
	case 3:
		*r1 = w - c->x2;
		*r2 = w - c->x1;
		break;
	case 2:
		*r1 = h - c->y2;
		*r2 = h - c->y1;
		break;
	default:
		*r1 = c->y1;
		*r2 = c->y2;
		break;
	}
}

static void pxadrm_flush(struct drm_framebuffer *fb, const struct iosys_map *vmap,
			 const struct drm_rect *rect, struct drm_format_conv_state *state)
{
	struct pxadrm *p = to_pxadrm(fb->dev);
	struct pxadrm_mode *m = p->cur;
	struct drm_rect clip = *rect;
	unsigned int r1, r2;
	const u8 *src;
	unsigned int sp;

	if (!m || fb->width != m->w || fb->height != m->h) {
		if (pxadrm_dbg && pxadrm_dbg--)
			drm_info(fb->dev, "flush skipped: cur %ux%u, fb %ux%u\n", m ? m->w : 0,
				 m ? m->h : 0, fb->width, fb->height);
		return;
	}

	/* 4x4 blocks: widen the rectangle to multiples of 4 (the mode sizes are multiples of 4) */
	clip.x1 &= ~3;
	clip.y1 &= ~3;
	clip.x2 = min_t(int, ALIGN(clip.x2, 4), m->w);
	clip.y2 = min_t(int, ALIGN(clip.y2, 4), m->h);

	if (fb->format->format == DRM_FORMAT_XRGB8888) {
		struct iosys_map dmap = IOSYS_MAP_INIT_VADDR(p->scratch);
		unsigned int dpitch = m->w * 2;

		/*
		 * The converter writes the clip at the start of the destination:
		 * point src back so that src + y * sp + x * 2 is right for the clip.
		 */
		drm_fb_xrgb8888_to_rgb565(&dmap, &dpitch, vmap, fb, &clip, state);
		sp = dpitch;
		src = (const u8 *)p->scratch - clip.y1 * sp - clip.x1 * 2;
	} else {
		src = vmap->vaddr;
		sp = fb->pitches[0];
	}

	if (pxadrm_dbg && pxadrm_dbg--)
		drm_info(fb->dev, "flush %c%c%c%c clip %d,%d-%d,%d fb %ux%u pitch %u vaddr %p scratch %p rot %u native pitch %u screen %p\n",
			 fb->format->format & 0xff, (fb->format->format >> 8) & 0xff,
			 (fb->format->format >> 16) & 0xff, (fb->format->format >> 24) & 0xff,
			 clip.x1, clip.y1, clip.x2, clip.y2, fb->width, fb->height, fb->pitches[0],
			 vmap->vaddr, p->scratch, p->rot, p->fb->fix.line_length, p->fb->screen_base);

	pxadrm_rotate(p, src, sp, &clip, m->w, m->h);

	if (p->dma) {
		unsigned int ll = p->fb->fix.line_length;

		pxadrm_native_rows(p, &clip, m->w, m->h, &r1, &r2);
		dma_sync_single_range_for_device(p->fbdev, p->dma, r1 * ll, (r2 - r1) * ll,
						 DMA_TO_DEVICE);
	}
}

/* ---- pxafb coupling ---- */

static int pxadrm_set_native_mode(struct pxadrm *p, struct pxadrm_mode *m)
{
	struct fb_var_screeninfo var = p->fb->var;
	int ret;

	if (p->cur == m)
		return 0;

	/*
	 * pxafb already runs this size (fbset, fbcon): do not restart the
	 * controller with a copy of its own var. The first picture after
	 * fbset was shifted when we did (_418).
	 */
	if (p->fb->var.xres == m->nw && p->fb->var.yres == m->nh &&
	    p->fb->var.bits_per_pixel == 16) {
		p->cur = m;
		return 0;
	}

	var.xres = m->nw;
	var.xres_virtual = m->nw;
	var.yres = m->nh;
	var.yres_virtual = m->nh;
	var.xoffset = 0;
	var.yoffset = 0;
	var.bits_per_pixel = 16;
	var.activate = FB_ACTIVATE_NOW;

	console_lock();
	lock_fb_info(p->fb);
	/* 7.0: the ioctl path does these three steps itself (7.3: fb_set_var_from_user) */
	ret = fbcon_modechange_possible(p->fb, &var);
	if (!ret)
		ret = fb_set_var(p->fb, &var);
	if (!ret)
		fbcon_update_vcs(p->fb, false);
	unlock_fb_info(p->fb);
	console_unlock();
	if (ret)
		return ret;

	/* QVGA <-> VGA: run the panel's full power off / on through a blank cycle */
	if (modeset_blank && p->cur && p->cur->nw != m->nw) {
		drm_info(&p->drm,
			 "panel mode %ux%u -> %ux%u: blank cycle (%u ms)\n",
			 p->cur->nw, p->cur->nh, m->nw, m->nh, modeset_blank);
		console_lock();
		lock_fb_info(p->fb);
		fb_blank(p->fb, FB_BLANK_POWERDOWN);
		unlock_fb_info(p->fb);
		console_unlock();
		msleep(modeset_blank);
		console_lock();
		lock_fb_info(p->fb);
		fb_blank(p->fb, FB_BLANK_UNBLANK);
		unlock_fb_info(p->fb);
		console_unlock();
		msleep(modeset_blank);
	}

	p->cur = m;
	return 0;
}

/*
 * fbcon scrolls by panning (ypan/ywrap): after some console output the LCD
 * DMA starts at yoffset != 0 and a rotated picture would be shown shifted.
 * Pan back to the origin before drawing.
 */
static void pxadrm_reset_pan(struct pxadrm *p, bool force)
{
	struct fb_var_screeninfo var;

	/*
	 * force: after a mode change var.yoffset can say 0 while the LCD DMA
	 * still starts elsewhere (pxafb_pan_display() ignores a pan while the
	 * controller restarts, fbcon moved the start before), so pan anyway.
	 */
	if (!force && !p->fb->var.xoffset && !p->fb->var.yoffset &&
	    !(p->fb->var.vmode & FB_VMODE_YWRAP))
		return;

	if (pxadrm_dbg)
		drm_info(&p->drm,
			 "pan to origin (force %d): var offset %u,%u vmode 0x%x res %ux%u virt %ux%u bpp %u accel 0x%x line_length %u smem_len %u smem_start 0x%lx cur %ux%u\n",
			 force, p->fb->var.xoffset, p->fb->var.yoffset, p->fb->var.vmode,
			 p->fb->var.xres, p->fb->var.yres, p->fb->var.xres_virtual,
			 p->fb->var.yres_virtual, p->fb->var.bits_per_pixel,
			 p->fb->var.accel_flags, p->fb->fix.line_length, p->fb->fix.smem_len,
			 p->fb->fix.smem_start, p->cur ? p->cur->nw : 0, p->cur ? p->cur->nh : 0);

	console_lock();
	lock_fb_info(p->fb);
	var = p->fb->var;
	var.xoffset = 0;
	var.yoffset = 0;
	var.vmode &= ~FB_VMODE_YWRAP;
	if (fb_pan_display(p->fb, &var))
		drm_warn(&p->drm, "cannot pan pxafb back to the origin\n");
	if (pxadrm_dbg)
		drm_info(&p->drm, "after pan: var offset %u,%u line_length %u\n", p->fb->var.xoffset,
			 p->fb->var.yoffset, p->fb->fix.line_length);
	unlock_fb_info(p->fb);
	console_unlock();
}

/* ---- KMS ---- */

static const u32 pxadrm_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_RGB565,
};

static struct pxadrm_mode *pxadrm_find_mode(struct pxadrm *p, const struct drm_display_mode *dm)
{
	unsigned int i;

	for (i = 0; i < p->nmodes; i++)
		if (p->modes[i].w == dm->hdisplay && p->modes[i].h == dm->vdisplay)
			return &p->modes[i];
	return NULL;
}

static int pxadrm_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct pxadrm *p = to_pxadrm(plane->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, &p->crtc);

	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, false, false);
}

static void pxadrm_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *ps = plane->state;
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);
	struct pxadrm *p = to_pxadrm(plane->dev);
	struct drm_rect rect;

	if (!p->crtc.state->active || !ps->fb)
		return;

	/*
	 * The helpers update planes before they enable the CRTC: program the
	 * pxafb mode here already, or the first frame is lost (cur == NULL) or
	 * rotated for the old size.
	 */
	if (p->crtc.state->mode_changed || !p->cur) {
		struct pxadrm_mode *m = pxadrm_find_mode(p, &p->crtc.state->mode);

		if (m && pxadrm_set_native_mode(p, m))
			drm_err(plane->dev, "cannot set the pxafb mode %ux%u\n", m->nw, m->nh);
	}

	pxadrm_reset_pan(p, drm_atomic_crtc_needs_modeset(p->crtc.state));

	if (drm_atomic_helper_damage_merged(old, ps, &rect))
		pxadrm_flush(ps->fb, sps->data, &rect, &sps->fmtcnv_state);
}

static const struct drm_plane_helper_funcs pxadrm_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = pxadrm_plane_atomic_check,
	.atomic_update = pxadrm_plane_atomic_update,
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
};

static const struct drm_plane_funcs pxadrm_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static enum drm_mode_status pxadrm_crtc_mode_valid(struct drm_crtc *crtc,
						   const struct drm_display_mode *mode)
{
	return pxadrm_find_mode(to_pxadrm(crtc->dev), mode) ? MODE_OK : MODE_BAD;
}

static int pxadrm_crtc_check(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->enable)
		return 0;
	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void pxadrm_crtc_enable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct pxadrm *p = to_pxadrm(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct pxadrm_mode *m = pxadrm_find_mode(p, &cs->mode);

	if (!m)
		return;
	if (pxadrm_dbg)
		drm_info(crtc->dev, "crtc enable %ux%u -> pxafb %ux%u\n", m->w, m->h, m->nw, m->nh);
	if (pxadrm_set_native_mode(p, m))
		drm_err(crtc->dev, "cannot set the pxafb mode %ux%u\n", m->nw, m->nh);
}

static void pxadrm_crtc_disable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	/* The LCD stays on, as it does with fbcon. */
}

static const struct drm_crtc_helper_funcs pxadrm_crtc_helper_funcs = {
	.mode_valid = pxadrm_crtc_mode_valid,
	.atomic_check = pxadrm_crtc_check,
	.atomic_enable = pxadrm_crtc_enable,
	.atomic_disable = pxadrm_crtc_disable,
};

static const struct drm_crtc_funcs pxadrm_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs pxadrm_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int pxadrm_connector_get_modes(struct drm_connector *connector)
{
	struct pxadrm *p = to_pxadrm(connector->dev);
	unsigned int i;
	int n = 0;

	for (i = 0; i < p->nmodes; i++) {
		struct drm_display_mode *dm = drm_mode_duplicate(connector->dev, &p->modes[i].dm);

		if (!dm)
			break;
		if (i == 0)
			dm->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, dm);
		n++;
	}
	return n;
}

static const struct drm_connector_helper_funcs pxadrm_connector_helper_funcs = {
	.get_modes = pxadrm_connector_get_modes,
};

static const struct drm_connector_funcs pxadrm_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs pxadrm_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_FOPS(pxadrm_fops);

static const struct drm_driver pxadrm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &pxadrm_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
	.name = DRIVER_NAME,
	.desc = "Zaurus LCD, rotated KMS front end of pxafb",
	.major = 1,
	.minor = 0,
};

/* Fake but consistent timing: the real scan-out is pxafb's, the compositor only needs a refresh rate. */
static void pxadrm_fill_mode(struct drm_display_mode *dm, u32 w, u32 h)
{
	memset(dm, 0, sizeof(*dm));
	dm->hdisplay = w;
	dm->hsync_start = w + 16;
	dm->hsync_end = w + 32;
	dm->htotal = w + 48;
	dm->vdisplay = h;
	dm->vsync_start = h + 4;
	dm->vsync_end = h + 8;
	dm->vtotal = h + 12;
	dm->clock = DIV_ROUND_CLOSEST(dm->htotal * dm->vtotal * 60, 1000);
	dm->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_set_name(dm);
}

/* Which native sizes does pxafb accept? Ask its check_var, as fbset would. */
static void pxadrm_probe_modes(struct pxadrm *p)
{
	static const u32 sizes[MAX_MODES][2] = { { 480, 640 }, { 240, 320 } };
	unsigned int i;

	for (i = 0; i < MAX_MODES; i++) {
		struct fb_var_screeninfo var = p->fb->var;
		struct pxadrm_mode *m = &p->modes[p->nmodes];

		var.xres = sizes[i][0];
		var.xres_virtual = sizes[i][0];
		var.yres = sizes[i][1];
		var.yres_virtual = sizes[i][1];
		var.bits_per_pixel = 16;
		var.activate = FB_ACTIVATE_TEST;
		if (p->fb->fbops->fb_check_var(&var, p->fb))
			continue;
		if (var.xres != sizes[i][0] || var.yres != sizes[i][1])
			continue;

		m->nw = sizes[i][0];
		m->nh = sizes[i][1];
		m->w = (p->rot & 1) ? m->nh : m->nw;
		m->h = (p->rot & 1) ? m->nw : m->nh;
		pxadrm_fill_mode(&m->dm, m->w, m->h);
		p->nmodes++;
	}
}

static int pxadrm_probe(struct platform_device *pdev)
{
	struct pxafb_drm_pdata *pd = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct pxadrm *p;
	struct drm_device *drm;
	u32 maxw = 0, maxh = 0;
	unsigned int i;
	int ret;

	if (!pd || !pd->fb)
		return -ENODEV;
	if (rotate > 3) {
		dev_err(dev, "rotate=%u is not 0..3\n", rotate);
		return -EINVAL;
	}

	p = devm_drm_dev_alloc(dev, &pxadrm_driver, struct pxadrm, drm);
	if (IS_ERR(p))
		return PTR_ERR(p);
	drm = &p->drm;
	p->fb = pd->fb;
	p->fbdev = dev->parent;		/* the pxafb platform device (fb_info.device is not set by pxafb) */
	p->rot = rotate;
	platform_set_drvdata(pdev, p);

	if (p->fb->var.bits_per_pixel != 16) {
		dev_err(dev, "pxafb runs with %u bpp, only 16 bpp is supported\n",
			p->fb->var.bits_per_pixel);
		return -ENODEV;
	}

	pxadrm_probe_modes(p);
	if (!p->nmodes)
		return dev_err_probe(dev, -ENODEV, "pxafb accepts no known mode\n");

	for (i = 0; i < p->nmodes; i++) {
		maxw = max(maxw, p->modes[i].w);
		maxh = max(maxh, p->modes[i].h);
	}

	p->scratch = devm_kzalloc(dev, maxw * maxh * 2, GFP_KERNEL);
	if (!p->scratch)
		return -ENOMEM;

	/*
	 * pxafb with wc_memory=0 uses cached lowmem: the LCD DMA reads RAM, so
	 * every rotated row range must be cleaned from the data cache. With
	 * wc_memory=1 the memory is write-combined and nothing is needed.
	 */
	if (virt_addr_valid((void __force *)p->fb->screen_base)) {
		p->dma_len = p->fb->fix.smem_len;
		p->dma = dma_map_single(p->fbdev, (void __force *)p->fb->screen_base, p->dma_len,
					DMA_TO_DEVICE);
		if (dma_mapping_error(p->fbdev, p->dma))
			return dev_err_probe(dev, -ENOMEM, "cannot map the pxafb memory\n");
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		goto err_unmap;

	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = maxw;
	drm->mode_config.max_height = maxh;
	drm->mode_config.funcs = &pxadrm_mode_config_funcs;

	drm_plane_helper_add(&p->plane, &pxadrm_plane_helper_funcs);
	ret = drm_universal_plane_init(drm, &p->plane, 0, &pxadrm_plane_funcs, pxadrm_formats,
				       ARRAY_SIZE(pxadrm_formats), NULL, DRM_PLANE_TYPE_PRIMARY,
				       NULL);
	if (ret)
		goto err_unmap;
	drm_plane_enable_fb_damage_clips(&p->plane);

	drm_crtc_helper_add(&p->crtc, &pxadrm_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &p->crtc, &p->plane, NULL, &pxadrm_crtc_funcs, NULL);
	if (ret)
		goto err_unmap;

	p->encoder.possible_crtcs = drm_crtc_mask(&p->crtc);
	ret = drm_encoder_init(drm, &p->encoder, &pxadrm_encoder_funcs, DRM_MODE_ENCODER_NONE,
			       NULL);
	if (ret)
		goto err_unmap;

	ret = drm_connector_init(drm, &p->connector, &pxadrm_connector_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret)
		goto err_unmap;
	drm_connector_helper_add(&p->connector, &pxadrm_connector_helper_funcs);
	/* C3x00 panel: 3.7 inch, about 75 x 56 mm in landscape */
	p->connector.display_info.width_mm = (p->rot & 1) ? 75 : 56;
	p->connector.display_info.height_mm = (p->rot & 1) ? 56 : 75;
	ret = drm_connector_attach_encoder(&p->connector, &p->encoder);
	if (ret)
		goto err_unmap;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_unmap;

	dev_info(dev, "rotate %u, %u mode(s), preferred %ux%u (pxafb %ux%u), %s\n", p->rot,
		 p->nmodes, p->modes[0].w, p->modes[0].h, p->modes[0].nw, p->modes[0].nh,
		 p->dma ? "cache clean per update" : "uncached frame buffer");
	return 0;

err_unmap:
	if (p->dma)
		dma_unmap_single(p->fbdev, p->dma, p->dma_len, DMA_TO_DEVICE);
	return ret;
}

static void pxadrm_remove(struct platform_device *pdev)
{
	struct pxadrm *p = platform_get_drvdata(pdev);

	drm_dev_unplug(&p->drm);
	drm_atomic_helper_shutdown(&p->drm);
	if (p->dma)
		dma_unmap_single(p->fbdev, p->dma, p->dma_len, DMA_TO_DEVICE);
}

static void pxadrm_shutdown(struct platform_device *pdev)
{
	struct pxadrm *p = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&p->drm);
}

static int pxadrm_pm_suspend(struct device *dev)
{
	struct pxadrm *p = dev_get_drvdata(dev);

	return drm_mode_config_helper_suspend(&p->drm);
}

static int pxadrm_pm_resume(struct device *dev)
{
	struct pxadrm *p = dev_get_drvdata(dev);

	p->cur = NULL;	/* pxafb restarted the controller: program the mode again */
	return drm_mode_config_helper_resume(&p->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(pxadrm_pm_ops, pxadrm_pm_suspend, pxadrm_pm_resume);

static struct platform_driver pxadrm_platform_driver = {
	.driver = {
		.name = DRIVER_NAME,
		.pm = pm_sleep_ptr(&pxadrm_pm_ops),
	},
	.probe = pxadrm_probe,
	.remove = pxadrm_remove,
	.shutdown = pxadrm_shutdown,
};
module_platform_driver(pxadrm_platform_driver);

MODULE_DESCRIPTION("Rotated KMS front end for the Zaurus pxafb LCD (optional, not for upstream)");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" DRIVER_NAME);
