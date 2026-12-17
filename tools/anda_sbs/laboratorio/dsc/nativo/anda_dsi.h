/* SPDX-License-Identifier: GPL-2.0-only */
/* Included from dsi_host.c and from the offline register tests. */
static u32 anda_packet_ctrl(const struct drm_display_mode *m, unsigned int request)
{
	unsigned int ratio = request / 10;
	unsigned int packets = request % 10;
	u32 line_bytes;

	if (!m || (packets != 1 && packets != 2) ||
	    m->vdisplay != 1080 || m->vsync_start != 1089 ||
	    m->vsync_end != 1094 || m->vtotal != 1130 ||
	    m->flags != (DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC))
		return 0;

	if (ratio == 3) {
		/* Borrado corto (22/4/28) o el que fuerza Analogix con DSC,
		 * 177/90/297 en la salida, 59/30/99 comprimido. */
		bool corto = m->hsync_start == 1302 && m->hsync_end == 1306 &&
			     m->htotal == 1334 && m->clock == 90445;
		bool largo = m->hsync_start == 1339 && m->hsync_end == 1369 &&
			     m->htotal == 1468 && m->clock == 99530;

		if (m->hdisplay != 1280 || (!corto && !largo))
			return 0;
	} else if (ratio == 2) {
		/* Distinguish the carrier from the normal 135600 kHz 2D mode. */
		if (m->hdisplay != 1920 || m->hsync_start != 1952 ||
		    m->hsync_end != 1957 || m->htotal != 2000 || m->clock != 135601)
			return 0;
	} else {
		return 0;
	}

	/* The DPU already feeds packed bytes, three per pixel clock. */
	line_bytes = 3 * m->hdisplay;
	return DSI_VIDEO_COMPRESSION_MODE_CTRL_WC(line_bytes / packets) |
		DSI_VIDEO_COMPRESSION_MODE_CTRL_DATATYPE(MIPI_DSI_COMPRESSED_PIXEL_STREAM) |
		DSI_VIDEO_COMPRESSION_MODE_CTRL_PKT_PER_LINE(packets >> 1) |
		DSI_VIDEO_COMPRESSION_MODE_CTRL_EOL_BYTE_NUM(line_bytes % 3) |
		DSI_VIDEO_COMPRESSION_MODE_CTRL_EN;
}
