// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2025 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/soc/qcom/ubwc.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>

#include "iris_buffer.h"
#include "iris_common.h"
#include "iris_ctrls.h"
#include "iris_instance.h"
#include "iris_power.h"
#include "iris_venc.h"
#include "iris_vpu_buffer.h"

int iris_venc_inst_init(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;
	struct v4l2_format *f;

	inst->fmt_src = kzalloc_obj(*inst->fmt_src);
	inst->fmt_dst = kzalloc_obj(*inst->fmt_dst);
	if (!inst->fmt_src || !inst->fmt_dst) {
		kfree(inst->fmt_src);
		kfree(inst->fmt_dst);
		return -ENOMEM;
	}

	f = inst->fmt_dst;
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	f->fmt.pix_mp.width = DEFAULT_WIDTH;
	f->fmt.pix_mp.height = DEFAULT_HEIGHT;
	f->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
	inst->codec = f->fmt.pix_mp.pixelformat;
	f->fmt.pix_mp.num_planes = 1;
	f->fmt.pix_mp.plane_fmt[0].bytesperline = 0;
	f->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_OUTPUT);
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	inst->buffers[BUF_OUTPUT].min_count = iris_vpu_buf_count(inst, BUF_OUTPUT);
	inst->buffers[BUF_OUTPUT].size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	f = inst->fmt_src;
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	f->fmt.pix_mp.width = ALIGN(DEFAULT_WIDTH, 128);
	f->fmt.pix_mp.height = ALIGN(DEFAULT_HEIGHT, 32);
	f->fmt.pix_mp.num_planes = 1;
	f->fmt.pix_mp.plane_fmt[0].bytesperline = ALIGN(DEFAULT_WIDTH, 128);
	f->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_INPUT);
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	inst->buffers[BUF_INPUT].min_count = iris_vpu_buf_count(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	inst->crop.left = 0;
	inst->crop.top = 0;
	inst->crop.width = DEFAULT_WIDTH;
	inst->crop.height = DEFAULT_HEIGHT;

	inst->operating_rate = DEFAULT_FPS;
	inst->frame_rate = DEFAULT_FPS;

	inst->enc_raw_width = DEFAULT_WIDTH;
	inst->enc_raw_height = DEFAULT_HEIGHT;
	inst->enc_scale_width = DEFAULT_WIDTH;
	inst->enc_scale_height = DEFAULT_HEIGHT;

	memcpy(&inst->fw_caps[0], &core->inst_fw_caps_enc[0],
	       INST_FW_CAP_MAX * sizeof(struct platform_inst_fw_cap));

	return iris_ctrls_init(inst);
}

static const u32 iris_venc_formats_cap[] = {
	V4L2_PIX_FMT_H264,
	V4L2_PIX_FMT_HEVC,
};

static const u32 iris_venc_formats_out[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_QC08C,
	V4L2_PIX_FMT_P010,
};

static const u32 iris_venc_formats_noubwc_out[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_P010,
};

static bool iris_venc_is_gen1(struct iris_inst *inst)
{
	return inst->core->iris_firmware_data == &iris_hfi_gen1_data;
}

/*
 * P010 input is offered for HEVC (Main 10 is the only 10-bit profile) on HFI
 * gen1 cores with four VPP pipes (SM8250, SC8280XP). The gen1 firmware can
 * refuse 10-bit encoding on smaller cores at the first frame, and gen2 has no
 * 10-bit input format setup. The list depends on the coded format, which the
 * stateful encoder interface has the client set on CAPTURE first.
 */
static bool iris_venc_input_fmt_allowed(struct iris_inst *inst, u32 pixfmt, u32 codec)
{
	if (pixfmt != V4L2_PIX_FMT_P010)
		return true;

	return iris_venc_is_gen1(inst) &&
	       inst->core->iris_platform_data->num_vpp_pipe == 4 &&
	       codec == V4L2_PIX_FMT_HEVC;
}

static bool check_format(struct iris_inst *inst, u32 pixfmt, u32 type)
{
	const struct qcom_ubwc_cfg_data *ubwc = inst->core->ubwc_cfg;
	unsigned int size, i;
	const u32 *fmt;

	switch (type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (!iris_venc_input_fmt_allowed(inst, pixfmt, inst->codec))
			return false;
		if (ubwc->ubwc_enc_version) {
			fmt = iris_venc_formats_out;
			size = ARRAY_SIZE(iris_venc_formats_out);
		} else {
			fmt = iris_venc_formats_noubwc_out;
			size = ARRAY_SIZE(iris_venc_formats_noubwc_out);
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = iris_venc_formats_cap;
		size = ARRAY_SIZE(iris_venc_formats_cap);
		break;
	default:
		return false;
	}

	for (i = 0; i < size; i++) {
		if (fmt[i] == pixfmt)
			return true;
	}

	return false;
}

static u32 find_format_by_index(struct iris_inst *inst, u32 index, u32 type)
{
	const struct qcom_ubwc_cfg_data *ubwc = inst->core->ubwc_cfg;
	unsigned int size;
	const u32 *fmt;

	switch (type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (ubwc->ubwc_enc_version) {
			fmt = iris_venc_formats_out;
			size = ARRAY_SIZE(iris_venc_formats_out);
		} else {
			fmt = iris_venc_formats_noubwc_out;
			size = ARRAY_SIZE(iris_venc_formats_noubwc_out);
		}
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = iris_venc_formats_cap;
		size = ARRAY_SIZE(iris_venc_formats_cap);
		break;
	default:
		return 0;
	}

	if (index >= size)
		return 0;

	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    !iris_venc_input_fmt_allowed(inst, fmt[index], inst->codec))
		return 0;

	return fmt[index];
}

int iris_venc_enum_fmt(struct iris_inst *inst, struct v4l2_fmtdesc *f)
{
	u32 fmt;

	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		fmt = find_format_by_index(inst, f->index, f->type);
		if (!fmt)
			return -EINVAL;

		f->pixelformat = fmt;
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		fmt = find_format_by_index(inst, f->index, f->type);
		if (!fmt)
			return -EINVAL;

		f->pixelformat = fmt;
		f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_ENC_CAP_FRAME_INTERVAL;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/*
 * The encoder does no colour conversion: the client describes the raw frames
 * on OUTPUT, the stream carries that description, and CAPTURE reports it.
 */
static void iris_venc_set_colorimetry(struct v4l2_pix_format_mplane *pixmp,
				      const struct v4l2_pix_format_mplane *src)
{
	pixmp->colorspace = src->colorspace;
	pixmp->xfer_func = src->xfer_func;
	pixmp->ycbcr_enc = src->ycbcr_enc;
	pixmp->quantization = src->quantization;
}

static void iris_venc_check_colorimetry(struct v4l2_pix_format_mplane *pixmp)
{
	/* As v4l_sanitize_colorspace(): no colorspace, no colorimetry. */
	if (pixmp->colorspace >= V4L2_COLORSPACE_LAST ||
	    pixmp->colorspace == V4L2_COLORSPACE_BT878) {
		pixmp->colorspace = V4L2_COLORSPACE_DEFAULT;
		pixmp->xfer_func = V4L2_XFER_FUNC_DEFAULT;
		pixmp->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pixmp->quantization = V4L2_QUANTIZATION_DEFAULT;
		return;
	}
	if (pixmp->xfer_func >= V4L2_XFER_FUNC_LAST)
		pixmp->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	if (pixmp->ycbcr_enc >= V4L2_YCBCR_ENC_LAST)
		pixmp->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	if (pixmp->quantization > V4L2_QUANTIZATION_LIM_RANGE)
		pixmp->quantization = V4L2_QUANTIZATION_DEFAULT;
}

int iris_venc_try_fmt(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pixmp = &f->fmt.pix_mp;
	struct v4l2_format *f_inst;
	bool supported;

	memset(pixmp->reserved, 0, sizeof(pixmp->reserved));
	supported = check_format(inst, pixmp->pixelformat, f->type);
	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		if (!supported) {
			f_inst = inst->fmt_src;
			f->fmt.pix_mp.width = f_inst->fmt.pix_mp.width;
			f->fmt.pix_mp.height = f_inst->fmt.pix_mp.height;
			f->fmt.pix_mp.pixelformat = f_inst->fmt.pix_mp.pixelformat;
		}
		/* The P010 plane constraints allow a stride of 8192 bytes at most. */
		if (pixmp->pixelformat == V4L2_PIX_FMT_P010)
			pixmp->width = min(pixmp->width, IRIS_VENC_P010_MAX_WIDTH);
		iris_venc_check_colorimetry(pixmp);
		break;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		if (!supported) {
			f_inst = inst->fmt_dst;
			f->fmt.pix_mp.width = f_inst->fmt.pix_mp.width;
			f->fmt.pix_mp.height = f_inst->fmt.pix_mp.height;
			f->fmt.pix_mp.pixelformat = f_inst->fmt.pix_mp.pixelformat;
		}
		iris_venc_set_colorimetry(pixmp, &inst->fmt_src->fmt.pix_mp);
		break;
	default:
		return -EINVAL;
	}

	if (pixmp->field == V4L2_FIELD_ANY)
		pixmp->field = V4L2_FIELD_NONE;

	pixmp->num_planes = 1;

	return 0;
}

/*
 * The raw formats depend on the coded format (P010 is HEVC only). When a new
 * coded format does not take the current raw format, the raw format falls
 * back to NV12 at the same size, as the stateful encoder interface lets
 * S_FMT on CAPTURE change the OUTPUT format.
 */
static void iris_venc_reset_input_fmt(struct iris_inst *inst)
{
	struct v4l2_format *fmt = inst->fmt_src;

	fmt->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	fmt->fmt.pix_mp.plane_fmt[0].bytesperline = ALIGN(fmt->fmt.pix_mp.width, 128);
	fmt->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].min_count = iris_vpu_buf_count(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].size = fmt->fmt.pix_mp.plane_fmt[0].sizeimage;
}

static int iris_venc_s_fmt_output(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_format *fmt;
	bool reset_input;
	u32 codec_align;
	bool supported;

	iris_venc_try_fmt(inst, f);

	supported = check_format(inst, f->fmt.pix_mp.pixelformat, f->type);
	if (!supported)
		return -EINVAL;

	reset_input = !iris_venc_input_fmt_allowed(inst, inst->fmt_src->fmt.pix_mp.pixelformat,
						   f->fmt.pix_mp.pixelformat);
	if (reset_input &&
	    vb2_is_busy(v4l2_m2m_get_vq(inst->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)))
		return -EBUSY;

	codec_align = (f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_HEVC) ? 32 : 16;

	fmt = inst->fmt_dst;
	fmt->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/*
	 * If output format size != input format size,
	 * it is considered a scaling case,
	 * and the scaled size needs to be saved.
	 */
	if (f->fmt.pix_mp.width != inst->fmt_src->fmt.pix_mp.width ||
	    f->fmt.pix_mp.height != inst->fmt_src->fmt.pix_mp.height) {
		inst->enc_scale_width = f->fmt.pix_mp.width;
		inst->enc_scale_height = f->fmt.pix_mp.height;
		fmt->fmt.pix_mp.width = ALIGN(f->fmt.pix_mp.width, codec_align);
		fmt->fmt.pix_mp.height = ALIGN(f->fmt.pix_mp.height, codec_align);
	}
	fmt->fmt.pix_mp.num_planes = 1;
	fmt->fmt.pix_mp.pixelformat = f->fmt.pix_mp.pixelformat;
	inst->codec = f->fmt.pix_mp.pixelformat;
	if (reset_input)
		iris_venc_reset_input_fmt(inst);
	/* The size depends on the coded format and on the input bit depth. */
	fmt->fmt.pix_mp.plane_fmt[0].bytesperline = 0;
	fmt->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_OUTPUT);

	iris_venc_set_colorimetry(&fmt->fmt.pix_mp, &inst->fmt_src->fmt.pix_mp);

	inst->buffers[BUF_OUTPUT].min_count = iris_vpu_buf_count(inst, BUF_OUTPUT);
	inst->buffers[BUF_OUTPUT].size = fmt->fmt.pix_mp.plane_fmt[0].sizeimage;
	memcpy(f, fmt, sizeof(struct v4l2_format));

	return 0;
}

static int iris_venc_s_fmt_input(struct iris_inst *inst, struct v4l2_format *f)
{
	struct v4l2_format *fmt, *output_fmt;
	bool was_10bit;

	iris_venc_try_fmt(inst, f);

	if (!check_format(inst, f->fmt.pix_mp.pixelformat, f->type))
		return -EINVAL;

	fmt = inst->fmt_src;
	was_10bit = iris_fmt_is_10bit(fmt->fmt.pix_mp.pixelformat);
	fmt->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	fmt->fmt.pix_mp.width = ALIGN(f->fmt.pix_mp.width, 128);
	fmt->fmt.pix_mp.height = ALIGN(f->fmt.pix_mp.height, 32);
	fmt->fmt.pix_mp.num_planes = 1;
	fmt->fmt.pix_mp.pixelformat = f->fmt.pix_mp.pixelformat;
	/* P010 has two bytes per sample and a 256-byte aligned stride, as for decoding. */
	if (f->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_P010)
		fmt->fmt.pix_mp.plane_fmt[0].bytesperline =
			ALIGN(f->fmt.pix_mp.width * 2, 256);
	else
		fmt->fmt.pix_mp.plane_fmt[0].bytesperline = ALIGN(f->fmt.pix_mp.width, 128);
	fmt->fmt.pix_mp.plane_fmt[0].sizeimage = iris_get_buffer_size(inst, BUF_INPUT);

	iris_venc_set_colorimetry(&fmt->fmt.pix_mp, &f->fmt.pix_mp);

	output_fmt = inst->fmt_dst;
	output_fmt->fmt.pix_mp.width = fmt->fmt.pix_mp.width;
	output_fmt->fmt.pix_mp.height = fmt->fmt.pix_mp.height;
	iris_venc_set_colorimetry(&output_fmt->fmt.pix_mp, &fmt->fmt.pix_mp);

	inst->buffers[BUF_INPUT].min_count = iris_vpu_buf_count(inst, BUF_INPUT);
	inst->buffers[BUF_INPUT].size = fmt->fmt.pix_mp.plane_fmt[0].sizeimage;

	inst->enc_raw_width = f->fmt.pix_mp.width;
	inst->enc_raw_height = f->fmt.pix_mp.height;
	inst->enc_scale_width = f->fmt.pix_mp.width;
	inst->enc_scale_height = f->fmt.pix_mp.height;

	if (f->fmt.pix_mp.width != inst->crop.width ||
	    f->fmt.pix_mp.height != inst->crop.height) {
		inst->crop.top = 0;
		inst->crop.left = 0;
		inst->crop.width = fmt->fmt.pix_mp.width;
		inst->crop.height = fmt->fmt.pix_mp.height;

		iris_venc_s_fmt_output(inst, output_fmt);
	} else if (iris_fmt_is_10bit(fmt->fmt.pix_mp.pixelformat) != was_10bit) {
		/* The bitstream buffer size depends on the input bit depth. */
		output_fmt->fmt.pix_mp.plane_fmt[0].sizeimage =
			iris_get_buffer_size(inst, BUF_OUTPUT);
		inst->buffers[BUF_OUTPUT].size = output_fmt->fmt.pix_mp.plane_fmt[0].sizeimage;
	}

	memcpy(f, fmt, sizeof(struct v4l2_format));

	return 0;
}

int iris_venc_s_fmt(struct iris_inst *inst, struct v4l2_format *f)
{
	struct vb2_queue *q;

	q = v4l2_m2m_get_vq(inst->m2m_ctx, f->type);

	if (vb2_is_busy(q))
		return -EBUSY;

	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		return iris_venc_s_fmt_input(inst, f);
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		return iris_venc_s_fmt_output(inst, f);
	default:
		return -EINVAL;
	}
}

int iris_venc_validate_format(struct iris_inst *inst, u32 pixelformat)
{
	bool supported;

	supported = check_format(inst, pixelformat, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (!supported)
		supported = check_format(inst, pixelformat, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	return supported ? 0 : -EINVAL;
}

int iris_venc_subscribe_event(struct iris_inst *inst,
			      const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(&inst->fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(&inst->fh, sub);
	default:
		return -EINVAL;
	}
}

int iris_venc_s_selection(struct iris_inst *inst, struct v4l2_selection *s)
{
	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r.left = 0;
		s->r.top = 0;

		if (s->r.width > inst->fmt_src->fmt.pix_mp.width ||
		    s->r.height > inst->fmt_src->fmt.pix_mp.height)
			return -EINVAL;

		inst->crop.left = s->r.left;
		inst->crop.top = s->r.top;
		inst->crop.width = s->r.width;
		inst->crop.height = s->r.height;
		inst->fmt_dst->fmt.pix_mp.width = inst->crop.width;
		inst->fmt_dst->fmt.pix_mp.height = inst->crop.height;
		return iris_venc_s_fmt_output(inst, inst->fmt_dst);
	default:
		return -EINVAL;
	}
}

int iris_venc_s_param(struct iris_inst *inst, struct v4l2_streamparm *s_parm)
{
	struct platform_inst_caps *caps = inst->core->iris_platform_data->inst_caps;
	struct vb2_queue *src_q = v4l2_m2m_get_src_vq(inst->m2m_ctx);
	struct vb2_queue *dst_q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
	struct v4l2_fract *timeperframe = NULL;
	u32 default_rate = DEFAULT_FPS;
	bool is_frame_rate = false;
	u32 fps, max_rate;

	int ret = 0;

	if (s_parm->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		timeperframe = &s_parm->parm.output.timeperframe;
		max_rate = caps->max_operating_rate;
		s_parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	} else {
		timeperframe = &s_parm->parm.capture.timeperframe;
		is_frame_rate = true;
		max_rate = caps->max_frame_rate;
		s_parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	}

	if (!timeperframe->denominator || !timeperframe->numerator) {
		if (!timeperframe->numerator)
			timeperframe->numerator = 1;
		if (!timeperframe->denominator)
			timeperframe->denominator = default_rate;
	}

	fps = timeperframe->denominator / timeperframe->numerator;
	if (!fps)
		return -EINVAL;

	if (fps > max_rate) {
		ret = -ENOMEM;
		goto reset_rate;
	}

	if (is_frame_rate)
		inst->frame_rate = fps;
	else
		inst->operating_rate = fps;

	if ((s_parm->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE && vb2_is_streaming(src_q)) ||
	    (s_parm->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE && vb2_is_streaming(dst_q))) {
		ret = iris_check_core_mbpf(inst);
		if (ret)
			goto reset_rate;
		ret = iris_check_core_mbps(inst);
		if (ret)
			goto reset_rate;
	}

	return 0;

reset_rate:
	if (ret) {
		if (is_frame_rate)
			inst->frame_rate = default_rate;
		else
			inst->operating_rate = default_rate;
	}

	return ret;
}

int iris_venc_g_param(struct iris_inst *inst, struct v4l2_streamparm *s_parm)
{
	struct v4l2_fract *timeperframe = NULL;

	if (s_parm->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		timeperframe = &s_parm->parm.output.timeperframe;
		timeperframe->numerator = 1;
		timeperframe->denominator = inst->operating_rate;
		s_parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	} else {
		timeperframe = &s_parm->parm.capture.timeperframe;
		timeperframe->numerator = 1;
		timeperframe->denominator = inst->frame_rate;
		s_parm->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	}

	return 0;
}

/*
 * The gen1 firmware runs an HEVC Main 10 session as 10-bit whatever the input
 * format (for 8-bit input it warns that the encoded data will be random), and
 * the internal buffers are sized from the input format. Require 10-bit input
 * exactly for HEVC Main 10.
 */
static int iris_venc_check_bit_depth(struct iris_inst *inst)
{
	u32 pixfmt = inst->fmt_src->fmt.pix_mp.pixelformat;
	bool ten_bit_in = iris_fmt_is_10bit(pixfmt);
	bool main10 = inst->codec == V4L2_PIX_FMT_HEVC &&
		      inst->fw_caps[PROFILE_HEVC].value == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10;

	if (!iris_venc_is_gen1(inst) || ten_bit_in == main10)
		return 0;

	if (ten_bit_in)
		dev_err(inst->core->dev,
			"%p4cc input needs HEVC Main 10 (coded format %p4cc)\n",
			&pixfmt, &inst->codec);
	else
		dev_err(inst->core->dev,
			"HEVC Main 10 needs 10-bit input, not %p4cc\n", &pixfmt);

	return -EINVAL;
}

int iris_venc_streamon_input(struct iris_inst *inst)
{
	int ret;

	ret = iris_venc_check_bit_depth(inst);
	if (ret)
		return ret;

	ret = iris_set_properties(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_alloc_and_queue_persist_bufs(inst, BUF_ARP);
	if (ret)
		return ret;

	iris_get_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	ret = iris_destroy_dequeued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_create_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_queue_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	return iris_process_streamon_input(inst);
}

int iris_venc_streamon_output(struct iris_inst *inst)
{
	int ret;

	ret = iris_venc_check_bit_depth(inst);
	if (ret)
		return ret;

	ret = iris_set_properties(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_alloc_and_queue_persist_bufs(inst, BUF_ARP);
	if (ret)
		return ret;

	iris_get_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	ret = iris_destroy_dequeued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_create_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_queue_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (ret)
		goto error;

	ret = iris_process_streamon_output(inst);
	if (ret)
		goto error;

	return ret;

error:
	iris_session_streamoff(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	return ret;
}

int iris_venc_qbuf(struct iris_inst *inst, struct vb2_v4l2_buffer *vbuf)
{
	struct iris_buffer *buf = to_iris_buffer(vbuf);
	struct vb2_buffer *vb2 = &vbuf->vb2_buf;
	struct vb2_queue *q;
	int ret;

	ret = iris_vb2_buffer_to_driver(vb2, buf);
	if (ret)
		return ret;

	if (buf->type == BUF_INPUT)
		iris_set_ts_metadata(inst, vbuf);

	q = v4l2_m2m_get_vq(inst->m2m_ctx, vb2->type);
	if (!vb2_is_streaming(q)) {
		buf->attr |= BUF_ATTR_DEFERRED;
		return 0;
	}

	iris_scale_power(inst);

	return iris_queue_buffer(inst, buf);
}

int iris_venc_start_cmd(struct iris_inst *inst)
{
	const struct iris_hfi_session_ops *hfi_ops = inst->hfi_session_ops;
	enum iris_inst_sub_state clear_sub_state = 0;
	struct vb2_queue *dst_vq;
	int ret;

	dst_vq = v4l2_m2m_get_dst_vq(inst->m2m_ctx);

	if (inst->sub_state & IRIS_INST_SUB_DRAIN &&
	    inst->sub_state & IRIS_INST_SUB_DRAIN_LAST) {
		vb2_clear_last_buffer_dequeued(dst_vq);
		clear_sub_state = IRIS_INST_SUB_DRAIN | IRIS_INST_SUB_DRAIN_LAST;
		if (inst->sub_state & IRIS_INST_SUB_INPUT_PAUSE) {
			if (hfi_ops->session_resume_drain) {
				ret = hfi_ops->session_resume_drain(inst,
					V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
				if (ret)
					return ret;
			}
			clear_sub_state |= IRIS_INST_SUB_INPUT_PAUSE;
		}
		if (inst->sub_state & IRIS_INST_SUB_OUTPUT_PAUSE) {
			if (hfi_ops->session_resume_drain) {
				ret = hfi_ops->session_resume_drain(inst,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
				if (ret)
					return ret;
			}
			clear_sub_state |= IRIS_INST_SUB_OUTPUT_PAUSE;
		}
	} else {
		dev_err(inst->core->dev, "start called before receiving last_flag\n");
		iris_inst_change_state(inst, IRIS_INST_ERROR);
		return -EBUSY;
	}

	inst->last_buffer_dequeued = false;

	return iris_inst_change_sub_state(inst, clear_sub_state, 0);
}

int iris_venc_stop_cmd(struct iris_inst *inst)
{
	const struct iris_hfi_session_ops *hfi_ops = inst->hfi_session_ops;
	int ret;

	ret = hfi_ops->session_drain(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;

	ret = iris_inst_change_sub_state(inst, 0, IRIS_INST_SUB_DRAIN);

	iris_scale_power(inst);

	return ret;
}
