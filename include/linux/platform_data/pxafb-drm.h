/* SPDX-License-Identifier: GPL-2.0-only */
/* OPTIONAL, not for upstream: platform data of the "pxafb-drm" device that pxafb creates. */
#ifndef __LINUX_PLATFORM_DATA_PXAFB_DRM_H
#define __LINUX_PLATFORM_DATA_PXAFB_DRM_H

struct fb_info;

struct pxafb_drm_pdata {
	struct fb_info *fb;
};

#endif
