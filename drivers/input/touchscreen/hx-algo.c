// SPDX-License-Identifier: GPL-2.0
/*
 * Himax HX83121A touch algorithm implementation.
 *
 * This file contains the pure signal-processing pipeline:
 *   Phase 1: preprocessing  (baseline subtraction, CMF, IIR)
 *   Phase 2: touch solving  (macro-zone BFS, palm rejection, peak detection)
 *   Phase 3: tracking       (greedy distance-matching)
 *
 * No SPI, no IRQ, no input_dev — all driver glue lives in himax-spi-core.c.
 */

#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "hx-algo.h"

/* Raw baseline value output by the firmware when no touch is present. */
#define HX_BASELINE  0x7ffe

/*
 * Default tracking constants — exposed through hx_algo fields so they can
 * be overridden at runtime via sysfs without reloading the module.
 *
 * A contact within HIMAX_TRACK_MATCH_RADIUS pixels (scaled by coord_scale;
 * 1 px = 0.104 mm) of a track is taken as the same finger.  A finger stays
 * within about 6 mm of the prediction from one frame to the next; a wider
 * radius lets a finger landing near one that has just lifted (whose track
 * lingers for HIMAX_TRACK_LOST_FRAMES) take over that track, and the tap is
 * lost.
 */
#define HIMAX_TRACK_MATCH_RADIUS  115
#define HIMAX_TRACK_LOST_FRAMES   3
#define HIMAX_NEW_TOUCH_DEBOUNCE  2

/* ======================================================================== */
/* Initialisation                                                            */
/* ======================================================================== */

void hx_algo_set_coord_scale(struct hx_algo *algo, u8 scale)
{
	s32 s = (scale == 10) ? 10 : 1;

	algo->coord_scale = s;
	algo->track_dist2_max = (HIMAX_TRACK_MATCH_RADIUS * s) *
				(HIMAX_TRACK_MATCH_RADIUS * s);
	algo->track_tap_radius = 20 * s;   /* ~2 mm */
	algo->track_tap_speed = 15 * s;    /* ~1.5 mm in one frame */
	algo->track_tap_hard = 22 * s;     /* ~2.3 mm */
	algo->track_filter_beta = 30 / s;
}

void hx_algo_init_defaults(struct hx_algo *algo)
{
	algo->baseline_mode      = 2;    /* adaptive, CMF before the gate */
	algo->baseline_fw_finger = true;
	algo->baseline_gate      = 305;
	algo->cmf_enabled        = true;
	algo->cmf_mode           = 3;    /* rows and columns            */
	algo->cmf_exclusion      = 250;
	algo->cmf_max_correction = 500;
	algo->iir_enabled        = false;
	algo->iir_decay_weight   = 200;
	algo->iir_decay_step     = 80;
	algo->iir_noise_floor    = 5;
	algo->iir_gate_floor     = 200;
	algo->iir_gate_ratio_q8  = 26;
	algo->macro_threshold    = 280;
	algo->peak_threshold     = 280;
	algo->peak_edge_threshold = 300;
	algo->peak_drift_limit   = 1000;
	algo->peak_merge_radius  = 5;
	memset(algo->peak_merge_holds, 0, sizeof(algo->peak_merge_holds));
	algo->min_area           = 2;
	algo->iso_nbr_ratio_q8   = 8;    /* legacy (z >> 5) behaviour  */
	algo->edge_min_area      = 1;    /* legacy: border cell exempt */
	algo->palm_enabled       = true;
	algo->palm_zone_scan     = false;  /* legacy: palm zones yield no peaks */
	algo->palm_contact_area  = 0;      /* legacy: no per-contact palm test  */
	algo->palm_area_threshold    = 50;
	algo->palm_signal_threshold  = 80000;
	algo->palm_density_low       = 400;
	algo->hand_enabled       = true;
	algo->hand_margin        = 2;   /* ~9 mm around a palm or hand blob  */
	algo->hand_hold_frames   = 36;  /* ~300 ms at 120 Hz                 */
	algo->hand_land_frames   = 12;  /* ~100 ms either side of a landing  */
	algo->hand_land_dist     = 25;  /* ~11 cm: a flat hand's fingertips  */
	hx_hand_reset(algo);
	algo->pressure_enabled   = false;
	algo->edge_comp_enabled = true;
	algo->edge_boost_pct   = 50;   /* 50% signal boost on border pixels  */
	algo->edge_push_q8     = 128;  /* push up to 0.5 grid cells outward  */
	algo->edge_blend_q8    = 512;  /* blend over 2 grid cells from edge  */
	algo->edge_comp_mode   = 0;
	algo->edge_peak_mode   = 0;
	algo->zone_split       = true;
	algo->track_lost_frames = HIMAX_TRACK_LOST_FRAMES;
	algo->track_fw_lost_frames = 1;   /* a lone wrong flag must not cut a touch */
	algo->debounce_base     = HIMAX_NEW_TOUCH_DEBOUNCE;
	algo->ghost_row_filter  = false;
	algo->debounce_strong   = 3000;
	algo->track_min_signal  = 1500;
	algo->track_smoothing   = false;  /* the position filter replaces it */
	algo->track_active_guard   = true;
	algo->track_start_debounce = 2;
	algo->track_jump_dist2     = 0;  /* disabled by default */
	algo->track_tap_fall       = 50;
	algo->track_tap_floor      = 35;
	algo->track_tap_snap       = true;
	algo->track_filter_mincutoff = 1000;  /* 1 Hz at rest */
	algo->track_filter_dcutoff   = 30000;
	hx_algo_set_coord_scale(algo, 1);
	algo->idle_ms                = 3000;
}

/* ======================================================================== */
/* Phase 1A — baseline subtraction                                          */
/* ======================================================================== */

/*
 * Adaptive baseline (baseline_mode 1), after the EGoTouchRev service's
 * BaselineTracker.
 *
 * Each cell tracks its own baseline in 1/256 units.  While the panel has a
 * finger on it, the median of (raw - baseline) over the whole panel is taken
 * as common-mode and removed; a cell that is then more than baseline_gate
 * above its baseline passes through with its baseline frozen, and every
 * other cell reads 0 while its baseline follows it -- slowly when it rises
 * (temperature), faster when it falls (a lifting finger), and fast for the
 * first frames of a touch or while nothing passes the gate (recovery), so a
 * weak contact is absorbed rather than reported.  A cell that passed the
 * gate is held for HX_BASE_HOLD frames after it drops below it: a sharp dip
 * then passes through instead of being absorbed.  Without a finger every
 * cell reads 0 and the baseline follows quickly.
 *
 * The firmware says whether it sees a finger; baseline_fw_finger decides
 * whether to trust it.  Without it every frame is treated as touched, so
 * there is no finger-off transition to start recovery from: recovery runs
 * whenever nothing passed the gate the frame before, which also stands in
 * for the fast no-finger tracking.  A cell that stays above the gate
 * without a finger (a step in the panel's drift) is then never released;
 * with the flag it is, the next time the firmware sees no finger.
 *
 * The baseline starts from the first frame rather than the service's
 * fixed 0x7fee: without the flag there is no finger-free phase in which a
 * cell whose idle level lies more than the gate above that could settle,
 * and it would read as a touch from the start.  A finger on the panel at
 * that moment is absorbed instead and reads negative once lifted.
 *
 * baseline_mode 2 runs the CMF on every cell before the gate instead of on
 * the gated frame after it.  Coupled through a PC's USB ground, the panel
 * carries row and column offsets that lift cells next to a finger over the
 * gate; there the gated frame has nothing left to estimate them from.
 */
#define HX_BASE_DEADBAND	90	/* |delta| up to this is noise       */
#define HX_BASE_NEG_DEADBAND	13	/* a held cell this far down passes  */
#define HX_BASE_HOLD		60	/* frames                            */
#define HX_BASE_RECOVERY	30	/* frames                            */

static void hx_apply_cmf(struct hx_algo *algo);

static void hx_base_update(struct hx_algo *algo, int i, s32 delta,
			   int shift, s32 max_step)
{
	s32 step = (delta * 256) >> shift;

	if (max_step > 0)
		step = clamp_t(s32, step, -max_step * 256, max_step * 256);
	algo->base_q8[i] = clamp_t(s32, algo->base_q8[i] + step, 0, 0xffff << 8);
}

/* The median of raw - baseline over the panel, clamped to the histogram. */
static s32 hx_base_median(struct hx_algo *algo, const u16 *raw)
{
	int i, half = HX_BASE_HIST / 2;
	u32 seen = 0;

	memset(algo->base_hist, 0, sizeof(algo->base_hist));
	for (i = 0; i < HX_PIXELS; i++) {
		s32 d = (s32)le16_to_cpup(raw + i) - (algo->base_q8[i] >> 8);

		algo->base_hist[clamp_t(s32, d + half, 0, HX_BASE_HIST - 1)]++;
	}
	for (i = 0; i < HX_BASE_HIST; i++) {
		seen += algo->base_hist[i];
		if (seen > HX_PIXELS / 2)
			break;
	}
	return i - half;
}

static void hx_track_baseline(struct hx_algo *algo, const u16 *raw, u8 mode)
{
	bool finger = !algo->baseline_fw_finger || algo->fw_finger;
	s16 *out = &algo->frame[0][0];
	bool recovery = false, freeze = false;
	s32 common;
	int i;

	if (!algo->base_init || algo->base_mode != mode) {
		for (i = 0; i < HX_PIXELS; i++)
			algo->base_q8[i] = (s32)le16_to_cpup(raw + i) << 8;
		memset(algo->base_hold, 0, sizeof(algo->base_hold));
		algo->base_prev_finger = false;
		algo->base_had_freeze = false;
		algo->base_recovery = 0;
		algo->base_mode = mode;
		algo->base_init = true;
	}

	if (!finger) {
		for (i = 0; i < HX_PIXELS; i++) {
			s32 delta = (s32)le16_to_cpup(raw + i) - (algo->base_q8[i] >> 8);

			algo->base_hold[i] = 0;
			if (abs(delta) > HX_BASE_DEADBAND)
				hx_base_update(algo, i, delta, 3, 512);
			else if (delta)
				hx_base_update(algo, i, delta, 6, 1);
			out[i] = 0;
		}
		algo->base_had_freeze = false;
		algo->base_recovery = 0;
		algo->base_prev_finger = false;
		return;
	}

	/*
	 * Recovery: a touch has just begun, or nothing passed the gate for
	 * fewer than HX_BASE_RECOVERY frames into it.  Without the flag:
	 * whenever nothing passed the gate last frame.
	 */
	if (!algo->baseline_fw_finger) {
		recovery = !algo->base_had_freeze;
	} else if (!algo->base_prev_finger) {
		recovery = true;
		algo->base_recovery = 0;
	} else if (!algo->base_had_freeze) {
		if (algo->base_recovery < U8_MAX)
			algo->base_recovery++;
		recovery = algo->base_recovery < HX_BASE_RECOVERY;
	}

	common = hx_base_median(algo, raw);
	if (mode == 2) {
		for (i = 0; i < HX_PIXELS; i++)
			out[i] = clamp_t(s32, (s32)le16_to_cpup(raw + i) -
					 (algo->base_q8[i] >> 8) - common,
					 SHRT_MIN, SHRT_MAX);
		out[0] = 0;
		if (algo->cmf_enabled)
			hx_apply_cmf(algo);
	}
	/* Cell 0 is not a real cell on this panel; it stays 0. */
	out[0] = 0;
	for (i = 1; i < HX_PIXELS; i++) {
		s32 delta = (s32)le16_to_cpup(raw + i) - (algo->base_q8[i] >> 8);
		s32 local = mode == 2 ? out[i] : delta - common;

		if (local > algo->baseline_gate) {
			/* Frozen: only follow the panel-wide shift. */
			freeze = true;
			algo->base_hold[i] = HX_BASE_HOLD;
			if (common)
				hx_base_update(algo, i, common, 3, 512);
			out[i] = clamp_t(s32, local, SHRT_MIN, SHRT_MAX);
			continue;
		}
		if (algo->base_hold[i]) {
			algo->base_hold[i]--;
			if (local < -HX_BASE_NEG_DEADBAND) {
				out[i] = clamp_t(s32, local, SHRT_MIN, SHRT_MAX);
				continue;
			}
		}
		if (recovery)
			hx_base_update(algo, i, delta, 2, 256);
		else if (abs(delta) > HX_BASE_DEADBAND)
			hx_base_update(algo, i, delta, delta > 0 ? 7 : 5, 20);
		else if (delta)
			hx_base_update(algo, i, delta, 6, 1);
		out[i] = 0;
	}
	algo->base_had_freeze = freeze;
	algo->base_prev_finger = true;
}

static void hx_prepare_frame_baseline(struct hx_algo *algo, const u16 *raw)
{
	u8 mode = READ_ONCE(algo->baseline_mode);
	int r, c;

	for (r = 0; r < HX_ROWS; r++) {
		for (c = 0; c < HX_COLS; c++) {
			int idx = r * HX_COLS + c;
			s32 sample = (s32)le16_to_cpup(raw + idx) - HX_BASELINE;

			algo->raw_frame[r][c] = clamp_t(s32, sample, SHRT_MIN, SHRT_MAX);
		}
	}

	/* pixel [0][0] is always invalid on this panel layout */
	algo->raw_frame[0][0] = 0;

	/*
	 * raw_frame[] keeps the frame against the fixed baseline for the
	 * diagnostic dump in either mode (a recording of it replays through
	 * both); everything after this point (CMF, edge boost, IIR) rewrites
	 * frame[] in place.
	 */
	if (mode) {
		hx_track_baseline(algo, raw, mode);
	} else {
		memcpy(algo->frame, algo->raw_frame, sizeof(algo->frame));
		algo->base_mode = 0;
	}
}

/* ======================================================================== */
/* Phase 1A½ — edge signal boost                                            */
/*                                                                           */
/* Compensate reduced capacitive sensitivity at sensor borders by scaling   */
/* border pixels upward.  Row 0/last and col 0/last get the full boost;    */
/* row 1/last-1 and col 1/last-1 get half.  Corner pixels (on two borders) */
/* are boosted once from each axis (multiplicative).                         */
/* ======================================================================== */

static void hx_edge_boost(struct hx_algo *algo)
{
	int r, c;
	s32 pct = algo->edge_boost_pct;
	s32 half_pct = pct / 2;

	if (!algo->edge_comp_enabled || pct <= 0)
		return;

	/* Boost border rows: row 0 and row HX_ROWS-1 (full), row 1 and HX_ROWS-2 (half) */
	for (c = 0; c < HX_COLS; c++) {
		s32 v;

		/* Top edge */
		v = algo->frame[0][c];
		if (v > 0)
			algo->frame[0][c] = clamp_t(s32, v + v * pct / 100, 0, SHRT_MAX);
		v = algo->frame[1][c];
		if (v > 0)
			algo->frame[1][c] = clamp_t(s32, v + v * half_pct / 100, 0, SHRT_MAX);

		/* Bottom edge */
		v = algo->frame[HX_ROWS - 1][c];
		if (v > 0)
			algo->frame[HX_ROWS - 1][c] = clamp_t(s32, v + v * pct / 100, 0, SHRT_MAX);
		v = algo->frame[HX_ROWS - 2][c];
		if (v > 0)
			algo->frame[HX_ROWS - 2][c] = clamp_t(s32, v + v * half_pct / 100, 0, SHRT_MAX);
	}

	/* Boost border columns: col 0 and col HX_COLS-1 (full), col 1 and HX_COLS-2 (half) */
	for (r = 0; r < HX_ROWS; r++) {
		s32 v;

		/* Left edge */
		v = algo->frame[r][0];
		if (v > 0)
			algo->frame[r][0] = clamp_t(s32, v + v * pct / 100, 0, SHRT_MAX);
		v = algo->frame[r][1];
		if (v > 0)
			algo->frame[r][1] = clamp_t(s32, v + v * half_pct / 100, 0, SHRT_MAX);

		/* Right edge */
		v = algo->frame[r][HX_COLS - 1];
		if (v > 0)
			algo->frame[r][HX_COLS - 1] = clamp_t(s32, v + v * pct / 100, 0, SHRT_MAX);
		v = algo->frame[r][HX_COLS - 2];
		if (v > 0)
			algo->frame[r][HX_COLS - 2] = clamp_t(s32, v + v * half_pct / 100, 0, SHRT_MAX);
	}
}

/* ======================================================================== */
/* Phase 1B — CMF (Common Mode Filter)                                      */
/*                                                                           */
/* Removes charger-induced common-mode noise by subtracting per-row and     */
/* per-column offsets computed from "quiet" pixels (|val| < exclusion).     */
/* DualDim mode: rows first, then columns.                                   */
/* ======================================================================== */

static void hx_apply_cmf(struct hx_algo *algo)
{
	int r, c;

	/* Row pass */
	for (r = 0; r < HX_ROWS && (algo->cmf_mode & 1); r++) {
		s32 sum = 0, count = 0, offset;

		for (c = 0; c < HX_COLS; c++) {
			s16 v = algo->frame[r][c];

			if (abs((int)v) < algo->cmf_exclusion) {
				sum += v;
				count++;
			}
		}
		if (!count)
			continue;

		offset = clamp_t(s32, sum / count,
				 -algo->cmf_max_correction,
				  algo->cmf_max_correction);
		for (c = 0; c < HX_COLS; c++) {
			s32 corrected = (s32)algo->frame[r][c] - offset;

			algo->frame[r][c] = clamp_t(s32, corrected, SHRT_MIN, SHRT_MAX);
		}
	}

	/* Column pass */
	for (c = 0; c < HX_COLS && (algo->cmf_mode & 2); c++) {
		s32 sum = 0, count = 0, offset;

		for (r = 0; r < HX_ROWS; r++) {
			s16 v = algo->frame[r][c];

			if (abs((int)v) < algo->cmf_exclusion) {
				sum += v;
				count++;
			}
		}
		if (!count)
			continue;

		offset = clamp_t(s32, sum / count,
				 -algo->cmf_max_correction,
				  algo->cmf_max_correction);
		for (r = 0; r < HX_ROWS; r++) {
			s32 corrected = (s32)algo->frame[r][c] - offset;

			algo->frame[r][c] = clamp_t(s32, corrected, SHRT_MIN, SHRT_MAX);
		}
	}
}

/* ======================================================================== */
/* Phase 1C — GridIIR temporal filter                                       */
/*                                                                           */
/* Per-pixel exponential decay for noise suppression.  Pixels above a       */
/* dynamic threshold (proportional to the frame maximum) bypass the filter  */
/* so real touch signals are never attenuated.                               */
/* ======================================================================== */

static void hx_apply_iir(struct hx_algo *algo)
{
	int r, c;
	s32 frame_max = 0;
	s32 dyn_threshold;
	u16 decay_weight, decay_step;

	if (!algo->iir_enabled) {
		memcpy(algo->iir_history, algo->frame, sizeof(algo->frame));
		algo->iir_initialized = true;
		return;
	}

	if (!algo->iir_initialized) {
		memcpy(algo->iir_history, algo->frame, sizeof(algo->frame));
		algo->iir_initialized = true;
		return;
	}

	for (r = 0; r < HX_ROWS; r++)
		for (c = 0; c < HX_COLS; c++)
			frame_max = max(frame_max, abs((int)algo->frame[r][c]));

	dyn_threshold = max((frame_max * algo->iir_gate_ratio_q8) >> 8,
			    (s32)algo->iir_gate_floor);
	decay_weight  = min_t(u16, algo->iir_decay_weight, 256);
	decay_step    = algo->iir_decay_step;

	for (r = 0; r < HX_ROWS; r++) {
		for (c = 0; c < HX_COLS; c++) {
			s32 cur = algo->frame[r][c];
			s32 output;

			if (cur >= dyn_threshold) {
				output = cur;
			} else {
				s32 hist  = algo->iir_history[r][c];
				s32 mixed = decay_weight * cur +
					    (256 - decay_weight) * hist;

				output = mixed >> 8;
				output = max(0, output - (s32)decay_step);
				if (output < algo->iir_noise_floor)
					output = 0;
			}

			algo->frame[r][c]       = clamp_t(s32, output, SHRT_MIN, SHRT_MAX);
			algo->iir_history[r][c] = algo->frame[r][c];
		}
	}
}

/* ======================================================================== */
/* Phase 1 entry point                                                       */
/* ======================================================================== */

void hx_preprocess_frame(struct hx_algo *algo, const u16 *raw)
{
	algo->stats.frames++;
	hx_prepare_frame_baseline(algo, raw);

	if (algo->cmf_enabled && algo->base_mode != 2)
		hx_apply_cmf(algo);

	hx_edge_boost(algo);

	hx_apply_iir(algo);
}

/* ======================================================================== */
/* Helpers                                                                   */
/* ======================================================================== */

/* Debug helper — kept for bring-up and signal-quality checks. */
static void __maybe_unused dump_frame(const struct hx_algo *algo)
{
	if (!IS_ENABLED(CONFIG_DYNAMIC_DEBUG))
		return;

	char buf[1024];

	pr_warn("Frame start\n");
	for (int i = 0, offset; i < HX_PIXELS; i++) {
		if (i % HX_COLS == 0) {
			if (i)
				pr_info("%s\n", buf);
			offset = sprintf(buf, "%04x:", i);
		}
		offset += sprintf(buf + offset, " %04x",
				  (u16)max_t(s16, 0,
					     algo->frame[i / HX_COLS][i % HX_COLS]));
	}
}

/*
 * Clamp-to-zero accessor: returns 0 for out-of-bounds or negative values so
 * neighbour lookups near the grid edge never need special-casing.
 */
static inline s16 hx_frame_at(const struct hx_algo *algo, int r, int c)
{
	s16 val;

	if (r < 0 || r >= HX_ROWS || c < 0 || c >= HX_COLS)
		return 0;
	val = algo->frame[r][c];
	return val > 0 ? val : 0;
}

/* ======================================================================== */
/* Phase 2A — macro-zone detection (8-connected BFS)                        */
/* ======================================================================== */

void hx_detect_macro_zones(struct hx_algo *algo)
{
	static const int dr[] = {-1, -1, -1, 0, 0, 1, 1, 1};
	static const int dc[] = {-1,  0,  1, -1, 1, -1, 0, 1};
	u16 head, tail;
	int r, c, d;
	u8 next_id = 0;

	memset(algo->visited, 0, sizeof(algo->visited));
	memset(algo->zone_of, 0, sizeof(algo->zone_of));
	algo->zone_count = 0;

	for (r = 0; r < HX_ROWS; r++) {
		for (c = 0; c < HX_COLS; c++) {
			int idx = r * HX_COLS + c;
			struct hx_macro_zone *zone;
			u8 weakest = 0;
			bool full;

			if (algo->visited[idx])
				continue;
			if (algo->frame[r][c] < algo->macro_threshold)
				continue;

			/*
			 * Once the table is full, build into the spare slot and keep
			 * the result only if it beats the weakest zone already held.
			 *
			 * The previous code returned from the function here, which
			 * abandoned the rest of the grid: with enough small noise
			 * zones ahead of it in scan order -- charger coupling being
			 * the usual source -- every real contact further down the
			 * panel was lost outright, and nothing recorded that it had
			 * happened.  Noise blobs sit just over macro_threshold and
			 * span a cell or two, so signal_sum separates them from a
			 * fingertip by an order of magnitude and is a safe key.
			 */
			full = algo->zone_count >= HX_MAX_ZONES;
			if (full) {
				u8 k;

				for (k = 1; k < HX_MAX_ZONES; k++)
					if (algo->zones[k].signal_sum <
					    algo->zones[weakest].signal_sum)
						weakest = k;
				zone = &algo->spare;
			} else {
				zone = &algo->zones[algo->zone_count];
			}

			zone->area       = 0;
			zone->signal_sum = 0;
			zone->is_palm    = false;
			zone->palm_rule  = 0;
			/*
			 * Ids are unique within the frame, also across eviction;
			 * past 255 zones the rest share id 0, i.e. "no zone".
			 */
			zone->id = next_id < U8_MAX ? ++next_id : 0;
			zone->min_r = r;  zone->max_r = r;
			zone->min_c = c;  zone->max_c = c;

			/* Ring-buffer BFS using the pre-allocated queue. */
			head = 0;
			tail = 0;
			algo->bfs_queue[tail++] = idx;
			algo->visited[idx] = 1;

			while (head != tail) {
				int ci = algo->bfs_queue[head++];
				int cr = ci / HX_COLS;
				int cc = ci % HX_COLS;
				s16 sig = algo->frame[cr][cc];

				if (zone->area < HX_ZONE_PX_MAX)
					zone->pixels[zone->area] = ci;
				zone->area++;
				algo->zone_of[ci] = zone->id;
				if (sig > 0)
					zone->signal_sum += sig;

				if (cr < zone->min_r) zone->min_r = cr;
				if (cr > zone->max_r) zone->max_r = cr;
				if (cc < zone->min_c) zone->min_c = cc;
				if (cc > zone->max_c) zone->max_c = cc;

				for (d = 0; d < 8; d++) {
					int nr = cr + dr[d];
					int nc = cc + dc[d];
					int ni;

					if (nr < 0 || nr >= HX_ROWS ||
					    nc < 0 || nc >= HX_COLS)
						continue;
					ni = nr * HX_COLS + nc;
					if (algo->visited[ni])
						continue;
					if (algo->frame[nr][nc] < algo->macro_threshold)
						continue;
					algo->visited[ni] = 1;
					algo->bfs_queue[tail++] = ni;
				}
			}

			algo->stats.zones++;
			if (!full) {
				algo->zone_count++;
			} else if (zone->signal_sum >
				   algo->zones[weakest].signal_sum) {
				algo->zones[weakest] = *zone;
				algo->stats.zones_evicted++;
			} else {
				algo->stats.zones_overflow++;
			}
		}
	}
}

/* ======================================================================== */
/* Phase 2B — palm rejection                                                 */
/*                                                                           */
/* Four integer-only rules.  A matching zone is *marked*, not discarded.    */
/*                                                                           */
/* Marking rather than deleting matters because hx_detect_macro_zones()     */
/* is 8-connected at macro_threshold: a fingertip touching down against     */
/* the heel of the hand ends up in the same zone as the palm, and deleting  */
/* the zone took the finger with it, with nothing left to show it had       */
/* happened.  The zone now survives with is_palm set, so the decision is    */
/* visible in the counters and reversible at runtime.                       */
/* Rule 1: area >= palm_area_threshold                (large footprint)     */
/* Rule 2: signal_sum >= palm_signal_threshold         (strong integrated)  */
/* Rule 3: area >= 20 && density < palm_density_low   (spread low signal)  */
/* Rule 4: area >= 10 && aspect-ratio >= 4:1           (elongated shape)   */
/* ======================================================================== */

/*
 * Two or more close fingers merged at the low macro_threshold can trip the
 * macro-zone area, signal, or aspect-ratio palm rules, whereas their
 * high-signal cores (>= max(1000, zmax/2)) remain separate fingertip-sized
 * islands (<= 20 cells each).  A real palm has a single broad core.
 */
static bool hx_zone_is_multi_finger(struct hx_algo *algo,
				    const struct hx_macro_zone *z)
{
	static const int dr[] = {-1, -1, -1, 0, 0, 1, 1, 1};
	static const int dc[] = {-1,  0,  1, -1, 1, -1, 0, 1};
	u16 pi, ncomp = 0, max_core = 0;
	s16 zmax = 0, thr;

	if (z->area > HX_ZONE_PX_MAX)
		return false;
	for (pi = 0; pi < z->area; pi++) {
		int idx = z->pixels[pi];
		s16 v = algo->frame[idx / HX_COLS][idx % HX_COLS];

		if (v > zmax)
			zmax = v;
	}
	thr = max_t(s16, 1000, zmax >> 1);

	memset(algo->zone_map, 0, sizeof(algo->zone_map));
	for (pi = 0; pi < z->area; pi++) {
		int idx = z->pixels[pi];

		if (algo->frame[idx / HX_COLS][idx % HX_COLS] >= thr)
			algo->zone_map[idx] = 1;
	}
	for (pi = 0; pi < z->area; pi++) {
		int seed = z->pixels[pi];
		u16 head = 0, tail = 0, cnt = 0;

		if (algo->zone_map[seed] != 1)
			continue;
		ncomp++;
		algo->zone_map[seed] = 2;
		algo->bfs_queue[tail++] = seed;
		while (head != tail) {
			int ci = algo->bfs_queue[head++];
			int cr = ci / HX_COLS, cc = ci % HX_COLS, d;

			cnt++;
			for (d = 0; d < 8; d++) {
				int nr = cr + dr[d], nc = cc + dc[d], ni;

				if (nr < 0 || nr >= HX_ROWS ||
				    nc < 0 || nc >= HX_COLS)
					continue;
				ni = nr * HX_COLS + nc;
				if (algo->zone_map[ni] != 1)
					continue;
				algo->zone_map[ni] = 2;
				algo->bfs_queue[tail++] = ni;
			}
		}
		if (cnt > max_core)
			max_core = cnt;
	}
	for (pi = 0; pi < z->area; pi++)
		algo->zone_map[z->pixels[pi]] = 0;

	return ncomp >= 2 && max_core <= 20;
}

void hx_reject_palms(struct hx_algo *algo)
{
	u8 i;

	if (!algo->palm_enabled)
		return;

	for (i = 0; i < algo->zone_count; i++) {
		struct hx_macro_zone *z = &algo->zones[i];
		u16 bbox_w, bbox_h, max_side, min_side;
		bool reject = false;
		u8 rule = 0;

		/* Rule 1 */
		if (z->area >= algo->palm_area_threshold) {
			reject = true;
			rule = 1;
			goto next;
		}

		/* Rule 2 */
		if (z->signal_sum >= algo->palm_signal_threshold) {
			reject = true;
			rule = 2;
			goto next;
		}

		/* Rule 3: density = signal_sum / area < palm_density_low
		 *         Rewritten without division: signal_sum < low * area
		 *
		 * NOTE: inert unless palm_density_low > macro_threshold.  Every
		 * pixel in a zone is >= macro_threshold by BFS construction, so
		 * signal_sum >= macro_threshold * area always holds.  It was
		 * inert at the old threshold of 800; at 280 it catches broad,
		 * weak zones, which in recordings were all resting palms.
		 */
		if (z->area >= 20 &&
		    z->signal_sum < (s32)algo->palm_density_low * z->area) {
			reject = true;
			rule = 3;
			goto next;
		}

		/* Rule 4: aspect ratio — fixed-point: max*256 >= 4*min*256 */
		bbox_w   = z->max_c - z->min_c + 1;
		bbox_h   = z->max_r - z->min_r + 1;
		max_side = max(bbox_w, bbox_h);
		min_side = min(bbox_w, bbox_h);
		if (z->area >= 10 && min_side > 0 &&
		    (u32)max_side * 256 >= 1024u * min_side) {
			reject = true;
			rule = 4;
		}

next:
		if (reject) {
			bool low_density = z->area >= 20 &&
				z->signal_sum < (s32)algo->palm_density_low * z->area;

			if (!low_density && hx_zone_is_multi_finger(algo, z)) {
				reject = false;
				rule = 0;
			}
		}
		z->is_palm   = reject;
		z->palm_rule = rule;
		if (reject)
			algo->stats.palm_rule[rule]++;
	}
}

/* ======================================================================== */
/* Phase 2B½ / 2C½ — hand map                                               */
/*                                                                           */
/* The palm rules above only ever catch the heel of the hand.  The rest of  */
/* a resting hand reaches the panel as fingertip-sized islands -- curled    */
/* fingers, knuckles, the fingers of a flat hand -- that no per-zone rule   */
/* can tell from a finger, and the palm itself passes through fingertip     */
/* size while it lands and while it lifts.  Each of those became a short    */
/* contact, and a press followed by a lift is a tap.                        */
/*                                                                           */
/* hand_age[] remembers where the hand has been: 0 = hand this frame,       */
/* n = n frames ago, U8_MAX = not within the last 255 frames.  Palm zones   */
/* are written into it every frame (hx_hand_update), together with the      */
/* zone of every peak that falls inside it (hx_hand_filter), so a blob      */
/* that belongs to the hand keeps itself marked for as long as it stays     */
/* down and for hand_hold_frames after.  A palm appearing after a quiet     */
/* spell is a landing; peaks and young tracks near it within                */
/* hand_land_frames belong to the same hand.                                */
/*                                                                           */
/* Nothing changes until a palm zone shows up, so finger-only use takes     */
/* none of these paths.                                                     */
/* ======================================================================== */

static void hx_reset_track(struct hx_track *trk);

void hx_hand_reset(struct hx_algo *algo)
{
	memset(algo->hand_age, U8_MAX, sizeof(algo->hand_age));
	algo->palm_seen = false;
}

/*
 * Zones are collected in mark_id[] and marked in one pass over the grid,
 * so a frame with many hand blobs costs no more than one with a few.
 * Id 0 ("no zone") is never set.
 */
static inline void hx_want_zone(struct hx_algo *algo, u8 id)
{
	if (id)
		algo->mark_id[id] = 1;
}

static void hx_mark_wanted(struct hx_algo *algo)
{
	int i;

	for (i = 0; i < HX_PIXELS; i++)
		if (algo->mark_id[algo->zone_of[i]])
			algo->hand_mark[i] = 1;
	memset(algo->mark_id, 0, sizeof(algo->mark_id));
}

/* Mark the square of hand_margin cells around (r, c). */
static void hx_mark_around(struct hx_algo *algo, int r, int c)
{
	int m = algo->hand_margin, dr, dc;

	for (dr = -m; dr <= m; dr++)
		for (dc = -m; dc <= m; dc++) {
			int nr = r + dr, nc = c + dc;

			if (nr >= 0 && nr < HX_ROWS && nc >= 0 && nc < HX_COLS)
				algo->hand_mark[nr * HX_COLS + nc] = 1;
		}
}

/* Grow hand_mark[] by hand_margin cells (square), write it to hand_age[]. */
static void hx_hand_commit(struct hx_algo *algo)
{
	int m = algo->hand_margin, r, c, k;

	/* separable max filter: rows into hand_tmp, then columns back */
	for (r = 0; r < HX_ROWS; r++)
		for (c = 0; c < HX_COLS; c++) {
			u8 v = 0;

			for (k = max(c - m, 0); k <= min(c + m, HX_COLS - 1) && !v; k++)
				v = algo->hand_mark[r * HX_COLS + k];
			algo->hand_tmp[r * HX_COLS + c] = v;
		}
	for (r = 0; r < HX_ROWS; r++)
		for (c = 0; c < HX_COLS; c++) {
			u8 v = 0;

			for (k = max(r - m, 0); k <= min(r + m, HX_ROWS - 1) && !v; k++)
				v = algo->hand_tmp[k * HX_COLS + c];
			if (v)
				algo->hand_age[r * HX_COLS + c] = 0;
		}
}

/* Within hand_land_dist cells (Chebyshev) of a palm zone's bounding box. */
static bool hx_near_palm(const struct hx_algo *algo, int r, int c)
{
	int d = algo->hand_land_dist;
	u8 i;

	for (i = 0; i < algo->zone_count; i++) {
		const struct hx_macro_zone *z = &algo->zones[i];

		if (z->is_palm &&
		    r >= z->min_r - d && r <= z->max_r + d &&
		    c >= z->min_c - d && c <= z->max_c + d)
			return true;
	}
	return false;
}

/* Grid cell under a track; inverse of the mapping in hx_expand_and_resolve(). */
static void hx_track_cell_xy(const struct hx_algo *algo, s32 x, s32 y,
			     int *r, int *c)
{
	s32 s = algo->coord_scale ?: 1;

	*c = clamp_t(int, (x * 6 / s) >> 8, 0, HX_COLS - 1);
	*r = clamp_t(int, (y * 32 / (5 * s)) >> 8, 0, HX_ROWS - 1);
}

static void hx_track_cell(const struct hx_algo *algo,
			  const struct hx_track *trk, int *r, int *c)
{
	hx_track_cell_xy(algo, trk->x, trk->y, r, c);
}

/*
 * A finger that has been down for longer than a landing lasts is left to
 * the "inside the hand now" test alone.  Without this, resting a palm
 * while holding a finger, or dragging a finger across the spot a palm
 * just left, would drop that finger's peaks, and its track would end in
 * a plain lift.
 */
static bool hx_established(const struct hx_algo *algo, const struct hx_track *trk)
{
	return trk->active && !trk->palm && !trk->debounce &&
	       trk->age > algo->hand_land_frames;
}

static bool hx_near_established(const struct hx_algo *algo, int r, int c)
{
	int i;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		const struct hx_track *trk = &algo->tracks[i];
		int tr, tc;

		if (!hx_established(algo, trk))
			continue;
		hx_track_cell(algo, trk, &tr, &tc);
		if (abs(tr - r) <= 2 && abs(tc - c) <= 2)
			return true;
	}
	return false;
}

void hx_hand_update(struct hx_algo *algo)
{
	bool palm_now = false;
	u8 i;
	int k;

	algo->frame_seq++;
	for (k = 0; k < HX_PIXELS; k++)
		if (algo->hand_age[k] < U8_MAX)
			algo->hand_age[k]++;

	if (!algo->hand_enabled)
		return;

	memset(algo->hand_mark, 0, sizeof(algo->hand_mark));
	for (i = 0; i < algo->zone_count; i++) {
		if (!algo->zones[i].is_palm)
			continue;
		palm_now = true;
		hx_want_zone(algo, algo->zones[i].id);
	}
	if (!palm_now)
		return;

	if (!algo->palm_seen ||
	    algo->frame_seq - algo->palm_seen_seq > algo->hand_hold_frames) {
		algo->palm_land_seq = algo->frame_seq;
		algo->stats.hand_lands++;
	}
	algo->palm_seen = true;
	algo->palm_seen_seq = algo->frame_seq;

	/*
	 * While a palm lands, every blob in its reach is the same hand -- the
	 * fingers of a flat hand come down with it, often before the heel is
	 * large enough to count as a palm, and later flicker around the peak
	 * threshold.  Marking them now, peak or not, lets the hand map follow
	 * them from then on.  A zone holding an established finger is left
	 * alone.
	 */
	if (algo->frame_seq - algo->palm_land_seq <= algo->hand_land_frames) {
		for (i = 0; i < algo->zone_count; i++) {
			const struct hx_macro_zone *z = &algo->zones[i];
			bool keep = false;
			int j;

			if (z->is_palm ||
			    !hx_near_palm(algo, (z->min_r + z->max_r) / 2,
					  (z->min_c + z->max_c) / 2))
				continue;
			for (j = 0; j < HIMAX_MAX_TOUCH && !keep; j++) {
				int tr, tc;

				if (!hx_established(algo, &algo->tracks[j]))
					continue;
				hx_track_cell(algo, &algo->tracks[j], &tr, &tc);
				keep = algo->zone_of[tr * HX_COLS + tc] == z->id;
			}
			if (!keep)
				hx_want_zone(algo, z->id);
		}
	}
	hx_mark_wanted(algo);
	hx_hand_commit(algo);
}

void hx_hand_filter(struct hx_algo *algo)
{
	bool landing;
	u8 dst = 0, i;

	if (!algo->hand_enabled)
		return;

	landing = algo->palm_seen &&
		  algo->frame_seq - algo->palm_land_seq <= algo->hand_land_frames &&
		  algo->frame_seq == algo->palm_seen_seq;

	/*
	 * Peaks: inside the hand now, or -- unless an established finger is
	 * right there -- inside the remembered hand or near a landing palm.
	 */
	memset(algo->hand_mark, 0, sizeof(algo->hand_mark));
	for (i = 0; i < algo->peak_count; i++) {
		struct hx_peak *p = &algo->peaks[i];
		int idx = p->r * HX_COLS + p->c;
		bool hand;

		if (algo->hand_age[idx] == 0)
			hand = true;
		else if (hx_near_established(algo, p->r, p->c))
			hand = false;
		else
			hand = algo->hand_age[idx] <= algo->hand_hold_frames ||
			       (landing && hx_near_palm(algo, p->r, p->c));
		if (!hand) {
			algo->peaks[dst++] = *p;
			continue;
		}
		algo->stats.hand_peaks++;
		hx_want_zone(algo, p->zone_id);
	}
	algo->peak_count = dst;
	hx_mark_wanted(algo);
	hx_hand_commit(algo);

	/*
	 * Tracks: one that now sits in the hand is the contact whose blob just
	 * grew into a palm or merged with one; a young one near a landing palm
	 * touched down with it.  Reported tracks are cancelled, the rest are
	 * dropped before anyone saw them.
	 */
	memset(algo->hand_mark, 0, sizeof(algo->hand_mark));
	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &algo->tracks[i];
		bool land;
		int r, c;

		if (!trk->active || trk->palm)
			continue;
		hx_track_cell(algo, trk, &r, &c);
		if (landing && trk->age <= algo->hand_land_frames &&
		    hx_near_palm(algo, r, c)) {
			land = true;
			/* keep its blob suppressed from the next frame on */
			hx_mark_around(algo, r, c);
		} else if (algo->hand_age[r * HX_COLS + c] == 0) {
			land = false;
		} else {
			continue;
		}

		if (trk->debounce) {
			hx_reset_track(trk);
			continue;
		}
		trk->palm = HX_TRK_PALM_NEW;
		if (land)
			algo->stats.hand_cancel_land++;
		else
			algo->stats.hand_cancel_map++;
	}
	hx_hand_commit(algo);
}

/* ======================================================================== */
/* Phase 2C — peak detection within surviving zones                         */
/* ======================================================================== */

/*
 * Asymmetric local-maximum test.
 *
 * "Before" neighbours (up + left in scan order) must be strictly less;
 * "after" neighbours (down + right) may be equal.  This breaks ties on
 * flat ridges so exactly one peak is produced per finger plateau.
 */
static bool hx_is_asymmetric_peak(const struct hx_algo *algo, int r, int c)
{
	s16 v = algo->frame[r][c];
	int dr, dc;

	for (dr = -1; dr <= 1; dr++) {
		for (dc = -1; dc <= 1; dc++) {
			int nr, nc;
			s16 nv;
			bool after;

			if (dr == 0 && dc == 0)
				continue;
			nr = r + dr;
			nc = c + dc;
			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			nv    = algo->frame[nr][nc];
			after = (dr > 0) || (dr == 0 && dc > 0);
			if (after) {
				if (nv > v) return false;
			} else {
				if (nv >= v) return false;
			}
		}
	}
	return true;
}

/*
 * Pressure-drift detector.
 *
 * A flat palm press produces a nearly-uniform row of elevated pixels with
 * low cross-row gradient.  Returns true when the peak signal falls in the
 * drift range [3/8, 3/4] of the limit and the row gradient is low while the
 * row signal sum is high relative to the peak.  The limit is
 * peak_drift_limit, or peak_threshold when that is 0 -- in which case the
 * range lies below the threshold and the test never fires.
 */
static bool hx_detect_pressure_drift(const struct hx_algo *algo, int r, int c)
{
	s16 limit     = algo->peak_drift_limit ?: algo->peak_threshold;
	s16 peak_sig  = algo->frame[r][c];
	s16 limit3_4  = (limit * 3) >> 2;
	s16 limit3_8  = (limit * 3) >> 3;
	int grad_sum  = 0;
	int row_sum   = 0;
	int col;

	if (peak_sig > limit3_4 || peak_sig < limit3_8)
		return false;

	for (col = 1; col < HX_COLS - 1; col++) {
		int grad = abs((int)hx_frame_at(algo, r, col + 1) -
			       (int)hx_frame_at(algo, r, col - 1));

		if (grad > limit / 3)
			return false;   /* sharp spike → not drift */
		grad_sum += grad;
		if (algo->frame[r][col] > 0)
			row_sum += algo->frame[r][col];
	}

	return (row_sum >= peak_sig * 9 / 2) &&
	       (peak_sig * 6 >= grad_sum);
}

/*
 * Insert a peak into the fixed-size peak array.  When the array is full,
 * replace the weakest existing entry if the new peak is stronger.
 */
static void hx_insert_peak(struct hx_algo *algo, const struct hx_peak *p)
{
	int k, weakest;

	if (algo->peak_count < HX_MAX_PEAKS) {
		algo->peaks[algo->peak_count++] = *p;
		return;
	}

	weakest = 0;
	for (k = 1; k < HX_MAX_PEAKS; k++) {
		if (algo->peaks[k].z < algo->peaks[weakest].z)
			weakest = k;
	}
	if (p->z > algo->peaks[weakest].z)
		algo->peaks[weakest] = *p;
}

/*
 * Highest cell strictly between two peaks along the line joining them.
 * Knight's-move pairs (2x1) share two 8-connected bridge cells; take the
 * stronger one so ridge height does not depend on scan order.
 */
static s16 hx_saddle(const struct hx_algo *algo, const struct hx_peak *a,
		     const struct hx_peak *b)
{
	int dr = b->r - a->r, dc = b->c - a->c;
	int steps = max(abs(dr), abs(dc));
	s16 saddle = 0;
	int k;

	if (abs(dr) == 2 && abs(dc) == 1) {
		int rm = (a->r + b->r) / 2;

		return max(hx_frame_at(algo, rm, a->c),
			   hx_frame_at(algo, rm, b->c));
	}
	if (abs(dr) == 1 && abs(dc) == 2) {
		int cm = (a->c + b->c) / 2;

		return max(hx_frame_at(algo, a->r, cm),
			   hx_frame_at(algo, b->r, cm));
	}

	for (k = 1; k < steps; k++) {
		int nr = a->r + DIV_ROUND_CLOSEST(dr * k, steps);
		int nc = a->c + DIV_ROUND_CLOSEST(dc * k, steps);

		if ((nr == a->r && nc == a->c) || (nr == b->r && nc == b->c))
			continue;
		saddle = max(saddle, hx_frame_at(algo, nr, nc));
	}
	return saddle;
}

/* Lowest cell strictly along the straight line between two peaks. */
static s16 hx_valley(const struct hx_algo *algo, const struct hx_peak *a,
		     const struct hx_peak *b)
{
	int dr = b->r - a->r, dc = b->c - a->c;
	int steps = max(abs(dr), abs(dc));
	s16 lo = S16_MAX;
	int k;

	for (k = 1; k < steps; k++) {
		int nr = a->r + DIV_ROUND_CLOSEST(dr * k, steps);
		int nc = a->c + DIV_ROUND_CLOSEST(dc * k, steps);

		if ((nr == a->r && nc == a->c) || (nr == b->r && nc == b->c))
			continue;
		lo = min(lo, hx_frame_at(algo, nr, nc));
	}
	return lo == S16_MAX ? 0 : lo;
}

/*
 * True when peaks @ia and @ib can be assigned to two distinct established
 * tracks (Hall's 2-matching condition, slot-order independent).  A track only
 * covers a peak when it lies within max_d cells (current or velocity-predicted)
 * and no other surviving peak is strictly closer to that track, preventing an
 * unrelated nearby finger from protecting a split thumb lobe.
 */
static bool hx_pair_on_two_tracks(const struct hx_algo *algo,
				  u8 ia, u8 ib, const bool *drop)
{
	const struct hx_peak *a = &algo->peaks[ia];
	const struct hx_peak *b = &algo->peaks[ib];
	int ca = 0, cb = 0, cab = 0;
	u8 i, k;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		const struct hx_track *trk = &algo->tracks[i];
		int tr, tc, pr, pc, da, db, d_other = 99;
		int max_d;
		bool cov_a, cov_b;

		if (!trk->active || trk->palm || trk->debounce ||
		    trk->age < 2)
			continue;
		hx_track_cell(algo, trk, &tr, &tc);
		hx_track_cell_xy(algo, trk->x + trk->vx, trk->y + trk->vy,
				 &pr, &pc);

		da = min(max(abs(tr - a->r), abs(tc - a->c)),
			 max(abs(pr - a->r), abs(pc - a->c)));
		db = min(max(abs(tr - b->r), abs(tc - b->c)),
			 max(abs(pr - b->r), abs(pc - b->c)));
		max_d = trk->missed ? 2 : 3;
		if (da > max_d && db > max_d)
			continue;

		for (k = 0; k < algo->peak_count; k++) {
			const struct hx_peak *pk;
			int dk;

			if (k == ia || k == ib || drop[k])
				continue;
			pk = &algo->peaks[k];
			dk = min(max(abs(tr - pk->r), abs(tc - pk->c)),
				 max(abs(pr - pk->r), abs(pc - pk->c)));
			if (dk < d_other)
				d_other = dk;
		}

		cov_a = da <= max_d && da <= d_other;
		cov_b = db <= max_d && db <= d_other;
		if (cov_a)
			ca++;
		if (cov_b)
			cb++;
		if (cov_a || cov_b)
			cab++;
	}
	return ca >= 1 && cb >= 1 && cab >= 2;
}

/* Scale a border or corner peak's neighbour sum to an 8-neighbour equivalent. */
static s32 hx_peak_eff_nbr(const struct hx_peak *pk)
{
	if (pk->nbr_cnt > 0 && pk->nbr_cnt < 8)
		return pk->nbr_sum * 8 / pk->nbr_cnt;
	return pk->nbr_sum;
}

static bool hx_merge_hold_near(const struct hx_algo *algo, int r, int c)
{
	int k;

	for (k = 0; k < HX_MERGE_HOLD_SLOTS; k++) {
		const struct hx_merge_hold *h = &algo->peak_merge_holds[k];

		if (h->ttl && max(abs(r - h->r), abs(c - h->c)) <= 5)
			return true;
	}
	return false;
}

static void hx_merge_hold_decay(struct hx_algo *algo)
{
	int k;

	for (k = 0; k < HX_MERGE_HOLD_SLOTS; k++)
		if (algo->peak_merge_holds[k].ttl)
			algo->peak_merge_holds[k].ttl--;
}

static void hx_merge_hold_set(struct hx_algo *algo, u8 r, u8 c)
{
	int k, slot = -1, best_d = 6, min_ttl_slot = 0;

	for (k = 0; k < HX_MERGE_HOLD_SLOTS; k++) {
		struct hx_merge_hold *h = &algo->peak_merge_holds[k];

		if (h->ttl) {
			int d = max(abs((int)r - h->r), abs((int)c - h->c));

			if (d < best_d) {
				best_d = d;
				slot = k;
			}
		}
		if (h->ttl < algo->peak_merge_holds[min_ttl_slot].ttl)
			min_ttl_slot = k;
	}
	if (slot < 0)
		slot = min_ttl_slot;
	algo->peak_merge_holds[slot].r = r;
	algo->peak_merge_holds[slot].c = c;
	algo->peak_merge_holds[slot].ttl = 6;
}

/*
 * Merge split lobes of one finger or flat thumb while keeping close distinct
 * fingers separate.  Pairs backed by two established tracks are left alone,
 * and distant pairs (3..5 cells) separated by a deep (>50%) valley are never
 * merged.  Within 2 cells, shallow dips (<20%) merge directly; within 4 cells,
 * broad flat-blob lobes merge using an empirically calibrated normalised
 * 8-neighbour ratio against ridge-max hx_saddle() and hold locally (within 5
 * cells of the merge midpoint) for up to 6 frames across brief transitions.
 */
static void hx_merge_close_peaks(struct hx_algo *algo)
{
	bool drop[HX_MAX_PEAKS] = { false };
	u8 hit_r[HX_MERGE_HOLD_SLOTS], hit_c[HX_MERGE_HOLD_SLOTS];
	int n_hits = 0, k;
	int r = algo->peak_merge_radius;
	u8 i, j, dst = 0;

	if (!r || algo->peak_count == 0) {
		memset(algo->peak_merge_holds, 0, sizeof(algo->peak_merge_holds));
		return;
	}
	if (algo->peak_count < 2) {
		hx_merge_hold_decay(algo);
		return;
	}

	for (i = 0; i < algo->peak_count; i++) {
		const struct hx_peak *a = &algo->peaks[i];

		if (drop[i])
			continue;
		for (j = i + 1; j < algo->peak_count; j++) {
			const struct hx_peak *b = &algo->peaks[j];
			u8 weak, dist, mr, mc;
			s16 weak_z, saddle, need;
			bool flat_blob = false, shallow = false, hold_active;

			if (drop[j] || a->zone_id != b->zone_id)
				continue;
			dist = max(abs(a->r - b->r), abs(a->c - b->c));
			if (dist > r)
				continue;
			weak = a->z <= b->z ? i : j;
			weak_z = max_t(s16, 1, algo->peaks[weak].z);

			if (hx_pair_on_two_tracks(algo, i, j, drop))
				continue;
			if (dist >= 3 && (s32)hx_valley(algo, a, b) * 2 < weak_z)
				continue;

			saddle = hx_saddle(algo, a, b);
			if (dist <= 2) {
				need = max_t(s16, 80, weak_z * 20 / 100);
				shallow = (weak_z - saddle < need);
			}
			if (dist <= 4) {
				s32 dy = max_t(s32, 0, weak_z - saddle);
				s32 lim = dist <= 2 ? 47 : 46;
				s32 na = hx_peak_eff_nbr(a);
				s32 nb = hx_peak_eff_nbr(b);

				flat_blob =
					(s64)na * weak_z * 10 >
						(s64)max_t(s16, 1, a->z) *
						(lim * weak_z + 20 * dy) ||
					(s64)nb * weak_z * 10 >
						(s64)max_t(s16, 1, b->z) *
						(lim * weak_z + 20 * dy);
			}
			mr = (a->r + b->r) / 2;
			mc = (a->c + b->c) / 2;
			hold_active = hx_merge_hold_near(algo, mr, mc);
			if (flat_blob && n_hits < HX_MERGE_HOLD_SLOTS) {
				hit_r[n_hits] = mr;
				hit_c[n_hits] = mc;
				n_hits++;
			}

			if (shallow || flat_blob || (hold_active && dist <= r)) {
				drop[weak] = true;
				if (weak == i)
					break;
			}
		}
	}

	hx_merge_hold_decay(algo);
	for (k = 0; k < n_hits; k++)
		hx_merge_hold_set(algo, hit_r[k], hit_c[k]);

	for (i = 0; i < algo->peak_count; i++) {
		if (drop[i])
			algo->stats.rej_merged++;
		else
			algo->peaks[dst++] = algo->peaks[i];
	}
	algo->peak_count = dst;
}

/* Peaks on the outer columns weaker than 5/8 of the strongest cell there. */
static void hx_drop_weak_column_peaks(struct hx_algo *algo, int c)
{
	s16 max_sig = 0, cutoff;
	u8 i, dst = 0;
	int r;

	for (r = 0; r < HX_ROWS; r++)
		max_sig = max(max_sig, algo->frame[r][c]);
	if (max_sig <= 0)
		return;

	cutoff = (max_sig >> 3) * 5;
	for (i = 0; i < algo->peak_count; i++) {
		if (algo->peaks[i].c == c && algo->peaks[i].z < cutoff)
			algo->stats.rej_edgeweak++;
		else
			algo->peaks[dst++] = algo->peaks[i];
	}
	algo->peak_count = dst;
}

void hx_detect_peaks(struct hx_algo *algo)
{
	u8 zi;

	algo->peak_count = 0;

	/* --- Asymmetric local-max scan within each surviving zone --- */
	for (zi = 0; zi < algo->zone_count; zi++) {
		struct hx_macro_zone *zone = &algo->zones[zi];
		u16 px_limit = min_t(u16, zone->area, HX_ZONE_PX_MAX);
		u16 pi;

		/*
		 * A zone the palm rules flagged yields no peaks, which is what
		 * deleting it used to achieve.  palm_zone_scan lifts that so a
		 * fingertip merged into a palm blob can still be found; the
		 * per-contact palm_contact_area test in hx_expand_and_resolve()
		 * is then what separates the two.  Both default to the old
		 * behaviour -- this wants a real hand on the panel to tune.
		 */
		if (zone->is_palm && !algo->palm_zone_scan)
			continue;

		for (pi = 0; pi < px_limit; pi++) {
			int idx = zone->pixels[pi];
			int r = idx / HX_COLS;
			int c = idx % HX_COLS;
			s16 v = algo->frame[r][c];
			s16 thold = algo->peak_threshold;
			struct hx_peak peak;
			int dr, dc;
			s32 nbr_sum = 0;
			u8 nbr_cnt = 0;

			/* As in the service, it can only raise the threshold. */
			if (c == 1 || c == HX_COLS - 2 || r == HX_ROWS - 1)
				thold = max(thold, algo->peak_edge_threshold);
			if (v < thold)
				continue;
			if (!hx_is_asymmetric_peak(algo, r, c))
				continue;
			if (hx_detect_pressure_drift(algo, r, c)) {
				algo->stats.rej_drift++;
				continue;
			}

			for (dr = -1; dr <= 1; dr++)
				for (dc = -1; dc <= 1; dc++) {
					int nr = r + dr, nc = c + dc;

					if (dr == 0 && dc == 0)
						continue;
					if (nr < 0 || nr >= HX_ROWS ||
					    nc < 0 || nc >= HX_COLS)
						continue;
					nbr_cnt++;
					nbr_sum += hx_frame_at(algo, nr, nc);
				}

			peak = (struct hx_peak){
				.r         = r,
				.c         = c,
				.z         = v,
				.nbr_sum   = nbr_sum,
				.nbr_cnt   = nbr_cnt,
				.zone_area = zone->area,
				.zone_id   = zone->id,
			};
			algo->stats.peaks_raw++;
			hx_insert_peak(algo, &peak);
		}
	}

	hx_merge_close_peaks(algo);

	/*
	 * Isolated-spike filter.
	 *
	 * A real fingertip lifts its eight neighbours with it, so nbr_sum runs
	 * a few times the peak value; impulse noise does not.  Express the
	 * gate as a fraction of the peak in Q8:
	 *
	 *	keep when  nbr_sum * 256 >= z * iso_nbr_ratio_q8
	 *
	 * The historical test was (z >> 5) <= nbr_sum, i.e. a ratio of 8/256.
	 * For a peak sitting at the 800 threshold that only rejects a spike
	 * whose eight neighbours sum to under 25, which ambient noise clears
	 * easily -- in practice it never fired.  The default below reproduces
	 * it exactly; raise it (128 = neighbours must carry half the peak) to
	 * actually reject single-cell contacts.
	 */
	{
		u8 dst = 0, i;

		for (i = 0; i < algo->peak_count; i++) {
			s64 have = (s64)algo->peaks[i].nbr_sum * 256;
			s64 need = (s64)algo->peaks[i].z * algo->iso_nbr_ratio_q8;

			if (have >= need)
				algo->peaks[dst++] = algo->peaks[i];
			else
				algo->stats.rej_isolated++;
		}
		algo->peak_count = dst;
	}

	/*
	 * Minimum-area filter.
	 *
	 * Away from the border a contact must occupy at least two cells.  On
	 * the border the historical code exempted the peak outright, because
	 * a finger there has half its footprint off-grid -- but that
	 * exemption is also the cheapest route from one noisy border cell to
	 * a reported touch, and hx_edge_boost() has just scaled border cells
	 * by 1 + edge_boost_pct/100 (corners twice, multiplicatively).
	 * edge_min_area makes the exemption tunable: 1 is the historical
	 * behaviour, 2 requires a border contact to have at least one
	 * above-threshold neighbour.  min_area is the same away from the
	 * border (2 historically).
	 */
	{
		u8 dst = 0, i;

		for (i = 0; i < algo->peak_count; i++) {
			bool on_edge = (algo->peaks[i].r == 0 ||
					algo->peaks[i].r == HX_ROWS - 1 ||
					algo->peaks[i].c == 0 ||
					algo->peaks[i].c == HX_COLS - 1);
			u16 min_area = on_edge ? algo->edge_min_area : algo->min_area;

			if (algo->peaks[i].zone_area >= min_area)
				algo->peaks[dst++] = algo->peaks[i];
			else
				algo->stats.rej_minarea++;
		}
		algo->peak_count = dst;
	}

	/*
	 * Edge peak filter: weak edge peaks < max_sig * 5/8.  edge_peak_mode
	 * 0 compares the peaks on each of the four borders with the strongest
	 * peak on it; 1 compares the peaks on the first and last column with
	 * the strongest cell of that column, as the EGoTouchRev service does.
	 */
	if (algo->edge_peak_mode == 1) {
		hx_drop_weak_column_peaks(algo, 0);
		hx_drop_weak_column_peaks(algo, HX_COLS - 1);
	} else {
		int edge;

		for (edge = 0; edge < 4; edge++) {
			s16 max_sig = 0, cutoff;
			u8 dst = 0, i;

			for (i = 0; i < algo->peak_count; i++) {
				bool on_edge;

				switch (edge) {
				case 0:  on_edge = algo->peaks[i].r == 0; break;
				case 1:  on_edge = algo->peaks[i].r == HX_ROWS - 1; break;
				case 2:  on_edge = algo->peaks[i].c == 0; break;
				default: on_edge = algo->peaks[i].c == HX_COLS - 1; break;
				}
				if (on_edge && algo->peaks[i].z > max_sig)
					max_sig = algo->peaks[i].z;
			}
			if (max_sig == 0)
				continue;

			cutoff = (max_sig >> 3) * 5;
			for (i = 0; i < algo->peak_count; i++) {
				bool on_edge;

				switch (edge) {
				case 0:  on_edge = algo->peaks[i].r == 0; break;
				case 1:  on_edge = algo->peaks[i].r == HX_ROWS - 1; break;
				case 2:  on_edge = algo->peaks[i].c == 0; break;
				default: on_edge = algo->peaks[i].c == HX_COLS - 1; break;
				}
				if (!(on_edge && algo->peaks[i].z < cutoff))
					algo->peaks[dst++] = algo->peaks[i];
				else
					algo->stats.rej_edgeweak++;
			}
			algo->peak_count = dst;
		}
	}

	/* --- Sort ascending by signal (selection sort, ≤20 elements) --- */
	{
		u8 i, j;

		for (i = 0; i + 1 < algo->peak_count; i++) {
			u8 min_idx = i;

			for (j = i + 1; j < algo->peak_count; j++) {
				if (algo->peaks[j].z < algo->peaks[min_idx].z)
					min_idx = j;
			}
			if (min_idx != i)
				swap(algo->peaks[i], algo->peaks[min_idx]);
		}
	}
}

/* ======================================================================== */
/* Phase 2D — zone expansion + weighted centroid                            */
/*                                                                           */
/* For each peak, BFS-expand outward while signal >= 50% of the peak       */
/* value.  Accumulate weighted centroid (Q8.8 fixed-point grid coords)     */
/* using s64 intermediate products.  When the BFS meets pixels already     */
/* owned by another peak, fall back to a 3x3 local centroid.               */
/*                                                                           */
/* Result: contacts[] filled, then converted to output coords [0, 65535].  */
/* ======================================================================== */

static inline s32 hx_centroid_weight(const struct hx_algo *algo, s16 sig)
{
	s32 gate = algo->baseline_mode ? max_t(s32, algo->baseline_gate, 0) : 0;

	if (sig <= 0)
		return 0;
	return sig > gate ? sig - gate : 1;
}

/*
 * Compute the zone expansion threshold: ~50% of min(peak_threshold, peak_z).
 * Uses integer multiply + shift: base * 0x40 >> 7 ≈ base * 0.5.
 */
static inline s16 hx_zone_thold(s16 sig_thold, s16 peak_z)
{
	int base = min((int)sig_thold, (int)peak_z);
	int result = (base * 0x40) >> 7;

	return (s16)max(result, 1);
}

/*
 * Single-peak zone: BFS flood-fill weighted centroid.
 * Returns true if the expansion was clean (no overlap with other zones).
 */
static bool hx_expand_single_peak(struct hx_algo *algo, int pi,
				    struct hx_contact *ct)
{
	struct hx_peak *pk = &algo->peaks[pi];
	s16 thold = hx_zone_thold(algo->peak_threshold, pk->z);
	u8 zone_id = (u8)(pi + 1);
	u16 head = 0, tail = 0;
	int seed = pk->r * HX_COLS + pk->c;
	bool clean = true;
	s64 w_col = 0, w_row = 0;
	s32 w_total = 0;
	u16 area = 0;
	s32 sig_sum = 0;

	static const int dr[] = {-1, -1, -1, 0, 0, 1, 1, 1};
	static const int dc[] = {-1,  0,  1, -1, 1, -1, 0, 1};

	algo->zone_map[seed] = zone_id;
	algo->bfs_queue[tail++] = seed;

	while (head != tail) {
		int idx = algo->bfs_queue[head++];
		int r = idx / HX_COLS;
		int c = idx % HX_COLS;
		s16 sig = hx_frame_at(algo, r, c);
		s32 w = hx_centroid_weight(algo, sig);
		int d;

		area++;
		sig_sum += sig;
		if (w > 0) {
			w_col += (s64)c * 128 * w;
			w_row += (s64)r * 128 * w;
			w_total += w;
		}

		for (d = 0; d < 8; d++) {
			int nr = r + dr[d];
			int nc = c + dc[d];
			int ni;

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			ni = nr * HX_COLS + nc;
			if (algo->zone_map[ni]) {
				if (algo->zone_map[ni] != zone_id)
					clean = false;
				continue;
			}
			if (hx_frame_at(algo, nr, nc) < thold)
				continue;
			algo->zone_map[ni] = zone_id;
			algo->bfs_queue[tail++] = ni;
		}
	}

	if (w_total > 0) {
		ct->x = (s32)(w_col * 2 / w_total) + 0x80;
		ct->y = (s32)(w_row * 2 / w_total) + 0x80;
	} else {
		ct->x = pk->c * 256 + 128;
		ct->y = pk->r * 256 + 128;
	}
	ct->area = area;
	ct->signal_sum = sig_sum;
	ct->is_edge = (pk->r == 0 || pk->r == HX_ROWS - 1 ||
		       pk->c == 0 || pk->c == HX_COLS - 1);

	return clean;
}

/*
 * Multi-peak fallback: 3x3 local weighted centroid around the peak.
 */
static void hx_local_centroid(struct hx_algo *algo, int pi,
			       struct hx_contact *ct)
{
	struct hx_peak *pk = &algo->peaks[pi];
	s64 w_col = 0, w_row = 0;
	s32 w_total = 0;
	u16 area = 0;
	s32 sig_sum = 0;
	int dr, dc;

	for (dr = -1; dr <= 1; dr++) {
		for (dc = -1; dc <= 1; dc++) {
			int nr = pk->r + dr;
			int nc = pk->c + dc;
			s16 sig;

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			sig = hx_frame_at(algo, nr, nc);
			if (sig <= 0)
				continue;
			{
				s32 w = hx_centroid_weight(algo, sig);

				w_col += (s64)nc * 128 * w;
				w_row += (s64)nr * 128 * w;
				w_total += w;
			}
			area++;
			sig_sum += sig;
		}
	}

	if (w_total > 0) {
		ct->x = (s32)(w_col * 2 / w_total) + 0x80;
		ct->y = (s32)(w_row * 2 / w_total) + 0x80;
	} else {
		ct->x = pk->c * 256 + 128;
		ct->y = pk->r * 256 + 128;
	}
	ct->area = area;
	ct->signal_sum = sig_sum;
	ct->is_edge = (pk->r == 0 || pk->r == HX_ROWS - 1 ||
		       pk->c == 0 || pk->c == HX_COLS - 1);
}

/*
 * Edge compensation: push centroid outward toward the physical sensor
 * boundary.  The sensor extends ~0.5 cells beyond the last grid node,
 * but the weighted centroid is biased inward because there's no data
 * outside the grid.  This function linearly pushes edge contacts
 * outward, with maximum push at the boundary itself, fading to zero
 * at edge_blend_q8 distance from the edge.
 */
static void hx_edge_compensate(struct hx_algo *algo, struct hx_contact *ct)
{
	s32 push_max = algo->edge_push_q8;
	s32 blend    = algo->edge_blend_q8;
	s32 dist, push;

	if (!algo->edge_comp_enabled || push_max <= 0 || blend <= 0)
		return;

	/* Left boundary: distance = ct->x (Q8.8, 0 = grid col 0 center) */
	dist = ct->x;
	if (dist < blend) {
		push = push_max * (blend - dist) / blend;
		ct->x = max_t(s32, ct->x - push, 0);
	}

	/*
	 * Right boundary: distance from last col center.  The push stops
	 * at the last Q8 position of the grid: one further would report one
	 * past the axis maximum, and Android ignores a touch while it is there.
	 */
	dist = (HX_COLS - 1) * 256 + 128 - ct->x;
	if (dist < blend) {
		push = push_max * (blend - dist) / blend;
		ct->x = min_t(s32, ct->x + push, HX_COLS * 256 - 1);
	}

	/* Top boundary */
	dist = ct->y;
	if (dist < blend) {
		push = push_max * (blend - dist) / blend;
		ct->y = max_t(s32, ct->y - push, 0);
	}

	/* Bottom boundary */
	dist = (HX_ROWS - 1) * 256 + 128 - ct->y;
	if (dist < blend) {
		push = push_max * (blend - dist) / blend;
		ct->y = min_t(s32, ct->y + push, HX_ROWS * 256 - 1);
	}
}

/*
 * edge_comp_mode 1: stretch the outer cell, as the EGoTouchRev service
 * does.  A centroid within half a cell of the panel edge goes onto the
 * edge, one between half a cell and 1.005 cells is spread linearly over
 * 0..1.005 cells, and anything further in is left alone.  (The service
 * takes the inner end of the first range from a log table indexed by the
 * position along the edge, which comes out as 1/256 of a cell for all but
 * the first eighth of each edge; this uses 1/256 throughout.)  @d is the
 * distance from the edge in Q8 cells.
 */
static s32 hx_edge_stretch(s32 d)
{
	const s32 full = 128, blend = 129;
	s32 t;

	if (d <= full)
		return 1;
	if (d >= full + blend)
		return d;
	t = ((d - full) << 8) / blend;
	return (d * t + (256 - t)) >> 8;
}

static void hx_edge_stretch_contact(struct hx_contact *ct)
{
	const s32 w = HX_COLS * 256, h = HX_ROWS * 256;

	if (ct->x < 256)
		ct->x = hx_edge_stretch(max_t(s32, ct->x, 0));
	else if (w - ct->x < 256)
		ct->x = w - hx_edge_stretch(max_t(s32, w - ct->x, 0));
	if (ct->y < 256)
		ct->y = hx_edge_stretch(max_t(s32, ct->y, 0));
	else if (h - ct->y < 256)
		ct->y = h - hx_edge_stretch(max_t(s32, h - ct->y, 0));
}

/*
 * The per-contact steps both expansion paths share: carry the macro-zone
 * area, the per-contact palm test and edge compensation.  Returns false
 * when the contact is dropped.
 */
static bool hx_finish_contact(struct hx_algo *algo, int pi,
			      struct hx_contact *ct)
{
	/*
	 * ct->area is measured at half the peak and so is roughly the same
	 * for a fingertip and for a fragment of a palm (measured on the
	 * panel: 8-20 vs 5-21 cells).  The macro-zone area at the absolute
	 * threshold is the quantity that can tell them apart; carry it along
	 * so the contact log can show it.
	 */
	ct->zone_area = algo->peaks[pi].zone_area;

	/*
	 * Per-contact palm test.  ct->area counts only cells at or above
	 * half the peak, so it measures this contact rather than whatever
	 * it happens to be connected to -- the right granularity for
	 * telling a fingertip from the heel of a hand beside it.
	 * 0 disables it, which is the shipped default.
	 */
	if (algo->palm_contact_area &&
	    ct->area >= algo->palm_contact_area) {
		algo->stats.rej_contact_area++;
		return false;
	}

	if (algo->edge_comp_mode == 1) {
		if (algo->edge_comp_enabled)
			hx_edge_stretch_contact(ct);
	} else if (ct->is_edge) {
		/* Push edge centroids outward toward physical sensor boundary */
		hx_edge_compensate(algo, ct);
	}
	return true;
}

/*
 * Zone split (zone_split), after the EGoTouchRev service's zone expander.
 *
 * Peaks are taken weakest first.  Each one that no earlier zone has
 * reached floods out over the cells at or above its expansion threshold
 * and also claims the still-positive cells around them, which take no part
 * in its centroid but stop other zones.  A stronger peak the flood reached
 * is not grown again; it joins that zone.  A zone with one peak reports its
 * centroid; a zone with several -- fingers close enough to merge -- is
 * divided between them by a priority flood (cells are handed out from the
 * highest signal down, each to the peak whose part reaches it first) and
 * each part reports its own centroid.  Without it the weaker peak kept the
 * centroid of the whole merged blob, pulled toward the other finger, and the
 * stronger one fell back to a 3x3 centroid.
 */
static const int hx_dr[] = {-1, -1, -1, 0, 0, 1, 1, 1};
static const int hx_dc[] = {-1,  0,  1, -1, 1, -1, 0, 1};

static void hx_split_claim(struct hx_algo *algo, int idx, u8 zid)
{
	algo->zone_map[idx] = zid;
	algo->zone_cells[algo->zone_cell_count++] = idx;
}

static void hx_split_add(const struct hx_algo *algo, struct hx_zone_unit *u,
			 int r, int c, s16 sig)
{
	s32 w = hx_centroid_weight(algo, sig);

	u->area++;
	u->sig_sum += sig;
	if (w > 0) {
		u->w_col += (s64)c * 128 * w;
		u->w_row += (s64)r * 128 * w;
		u->w_total += w;
	}
}

static void hx_split_flood(struct hx_algo *algo, int pi)
{
	const struct hx_peak *pk = &algo->peaks[pi];
	struct hx_zone_unit *u = &algo->units[pi];
	int seed = pk->r * HX_COLS + pk->c;
	u16 head = 0, tail = 0;
	u8 zid = pi + 1;

	u->thold = hx_zone_thold(algo->peak_threshold, pk->z);
	u->peaks[u->n_peaks++] = pi;
	hx_split_claim(algo, seed, zid);
	hx_split_add(algo, u, pk->r, pk->c, pk->z);
	algo->bfs_queue[tail++] = seed;

	while (head != tail) {
		int idx = algo->bfs_queue[head++];
		int r = idx / HX_COLS, c = idx % HX_COLS, d;

		for (d = 0; d < 8; d++) {
			int nr = r + hx_dr[d], nc = c + hx_dc[d], ni;
			s16 sig;

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			ni = nr * HX_COLS + nc;
			if (algo->zone_map[ni])
				continue;
			sig = algo->frame[nr][nc];
			if (sig >= u->thold) {
				hx_split_claim(algo, ni, zid);
				hx_split_add(algo, u, nr, nc, sig);
				algo->bfs_queue[tail++] = ni;
			} else if (sig > 0) {
				hx_split_claim(algo, ni, zid);
			}
		}
	}
}

/*
 * Close the zone map: an empty cell with at least three neighbours of one
 * zone joins it, unless it then still borders an empty cell.  This only
 * bridges gaps for the partition below.
 */
static void hx_split_close(struct hx_algo *algo)
{
	u16 n_cand = 0, n_new = 0, i;
	int d;

	memcpy(algo->split_prev, algo->zone_map, sizeof(algo->split_prev));
	for (i = 0; i < algo->zone_cell_count; i++) {
		int idx = algo->zone_cells[i];
		int r = idx / HX_COLS, c = idx % HX_COLS;

		for (d = 0; d < 8; d++) {
			int nr = r + hx_dr[d], nc = c + hx_dc[d], ni;

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			ni = nr * HX_COLS + nc;
			if (algo->split_prev[ni] || algo->split_mask[ni])
				continue;
			algo->split_mask[ni] = 1;
			algo->split_cand[n_cand++] = ni;
		}
	}

	for (i = 0; i < n_cand; i++) {
		int idx = algo->split_cand[i];
		int r = idx / HX_COLS, c = idx % HX_COLS;
		u8 votes[HX_MAX_PEAKS + 1] = { 0 };
		u8 best = 0, best_cnt = 0;

		for (d = 0; d < 8; d++) {
			int nr = r + hx_dr[d], nc = c + hx_dc[d];
			u8 z;

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			z = algo->split_prev[nr * HX_COLS + nc];
			if (!z || z > HX_MAX_PEAKS)
				continue;
			if (++votes[z] > best_cnt) {
				best_cnt = votes[z];
				best = z;
			}
		}
		if (best_cnt >= 3) {
			algo->zone_map[idx] = best;
			algo->split_new[n_new++] = idx;
		}
	}

	for (i = 0; i < n_new; i++) {
		int idx = algo->split_new[i];
		int r = idx / HX_COLS, c = idx % HX_COLS;

		for (d = 0; d < 8; d++) {
			int nr = r + hx_dr[d], nc = c + hx_dc[d];

			if (nr < 0 || nr >= HX_ROWS || nc < 0 || nc >= HX_COLS)
				continue;
			if (!algo->zone_map[nr * HX_COLS + nc]) {
				algo->zone_map[idx] = 0;
				break;
			}
		}
	}

	for (i = 0; i < n_cand; i++)
		algo->split_mask[algo->split_cand[i]] = 0;
}

/* Q10 exp(-d^2 / (2 * sigma^2)) with sigma = 0.85 cells, indexed by d^2 in Q3. */
static const u16 hx_gauss_lut[64] = {
	1024, 939, 861, 790, 724, 664, 609, 559,
	 513, 470, 431, 395, 363, 333, 305, 280,
	 257, 235, 216, 198, 182, 167, 153, 140,
	 129, 118, 108,  99,  91,  83,  76,  70,
	  64,  59,  54,  50,  46,  42,  38,  35,
	  32,  30,  27,  25,  23,  21,  19,  18,
	  16,  15,  14,  12,  11,  10,  10,   9,
	   8,   7,   7,   6,   6,   5,   5,   4,
};

static void hx_split_contact(struct hx_algo *algo, int pi, s64 w_col,
			     s64 w_row, s64 w_total, u16 area, s32 sig_sum)
{
	const struct hx_peak *pk = &algo->peaks[pi];
	struct hx_contact ct;
	u8 k, weakest = 0;

	if (w_total > 0) {
		ct.x = (s32)div64_u64((u64)w_col * 2, (u64)w_total) + 0x80;
		ct.y = (s32)div64_u64((u64)w_row * 2, (u64)w_total) + 0x80;
	} else {
		ct.x = pk->c * 256 + 128;
		ct.y = pk->r * 256 + 128;
	}
	ct.area = area;
	ct.signal_sum = sig_sum;
	ct.is_edge = (pk->r == 0 || pk->r == HX_ROWS - 1 ||
		      pk->c == 0 || pk->c == HX_COLS - 1);
	if (!hx_finish_contact(algo, pi, &ct))
		return;

	/* With every slot taken, the contact with the least signal goes. */
	if (algo->contact_count < HIMAX_MAX_TOUCH) {
		algo->contacts[algo->contact_count++] = ct;
		return;
	}
	for (k = 1; k < HIMAX_MAX_TOUCH; k++)
		if (algo->contacts[k].signal_sum < algo->contacts[weakest].signal_sum)
			weakest = k;
	if (ct.signal_sum > algo->contacts[weakest].signal_sum)
		algo->contacts[weakest] = ct;
}

/*
 * Soft Gaussian-mixture partition of a multi-peak zone.
 *
 * Winner-take-all priority-flood partitioning flips shared saddle cells 100%
 * between adjacent fingers whenever one peak briefly edges above the other or
 * hops to a neighbouring grid cell, kicking both centroids sideways at once.
 * Sharing each cell's soft-gate weight across the zone's peaks by Gaussian
 * responsibility and iterating continuous subpixel centres removes both jumps
 * with zero added temporal lag.  Component amplitudes stay anchored to each
 * peak's soft-gate height so a large thumb cannot collapse an adjacent light
 * fingertip through volume feedback.
 */
static void hx_split_partition(struct hx_algo *algo, int pi)
{
	const struct hx_zone_unit *u = &algo->units[pi];
	struct {
		s64 w_col, w_row, w_total;
		s32 sig_sum, area_q8;
		s32 mr, mc;      /* Q8 grid centre */
		s32 amp;         /* peak soft-gate weight */
		u8  peak;
	} part[HX_SPLIT_PEAKS] = { };
	u8 zid = pi + 1, n = 0, j;
	u16 npix = 0, p;
	int i, it;

	memset(algo->split_owner, 0, sizeof(algo->split_owner));
	for (j = 0; j < u->n_peaks; j++) {
		const struct hx_peak *pk = &algo->peaks[u->peaks[j]];
		int idx = pk->r * HX_COLS + pk->c;

		if (algo->zone_map[idx] != zid || algo->split_owner[idx])
			continue;
		algo->split_owner[idx] = 1;
		part[n].peak = u->peaks[j];
		part[n].mr = (s32)pk->r << 8;
		part[n].mc = (s32)pk->c << 8;
		part[n].amp = max_t(s32, hx_centroid_weight(algo, pk->z), 1);
		n++;
	}
	if (!n)
		return;
	if (n == 1) {
		hx_split_contact(algo, part[0].peak, u->w_col, u->w_row,
				 u->w_total, u->area, u->sig_sum);
		return;
	}

	/* Reuse bfs_queue[] (idle during partition) to list this zone's cells. */
	for (i = 0; i < HX_PIXELS; i++) {
		if (algo->zone_map[i] == zid &&
		    algo->frame[i / HX_COLS][i % HX_COLS] >= u->thold)
			algo->bfs_queue[npix++] = i;
	}
	if (!npix)
		return;

	for (it = 0; it < 3; it++) {
		bool last = (it == 2);

		for (j = 0; j < n; j++) {
			part[j].w_col = 0;
			part[j].w_row = 0;
			part[j].w_total = 0;
			if (last) {
				part[j].sig_sum = 0;
				part[j].area_q8 = 0;
			}
		}

		for (p = 0; p < npix; p++) {
			int idx = algo->bfs_queue[p];
			int r = idx / HX_COLS, c = idx % HX_COLS;
			s16 sig = algo->frame[r][c];
			s32 w = hx_centroid_weight(algo, sig);
			u64 resp[HX_SPLIT_PEAKS];
			u64 sum_resp = 0;
			u8 best_k = 0;
			s64 best_d2 = LLONG_MAX;

			for (j = 0; j < n; j++) {
				s64 dr = ((s64)r << 8) - part[j].mr;
				s64 dc = ((s64)c << 8) - part[j].mc;
				s64 d2 = dr * dr + dc * dc;
				u32 d2_q3 = (u32)(d2 >> 13);
				u32 g = d2_q3 < 64 ? hx_gauss_lut[d2_q3] : 0;

				if (d2 < best_d2) {
					best_d2 = d2;
					best_k = j;
				}
				resp[j] = (u64)g * (u32)part[j].amp;
				sum_resp += resp[j];
			}
			if (!sum_resp) {
				resp[best_k] = 1;
				sum_resp = 1;
			}

			for (j = 0; j < n; j++) {
				u32 share_q12;
				s64 wk_q4;

				if (!resp[j])
					continue;
				share_q12 = (u32)div64_u64(resp[j] << 12, sum_resp);
				wk_q4 = ((s64)w * share_q12 + 128) >> 8;
				if (wk_q4 > 0) {
					part[j].w_col += (s64)c * 128 * wk_q4;
					part[j].w_row += (s64)r * 128 * wk_q4;
					part[j].w_total += wk_q4;
				}
				if (last) {
					part[j].sig_sum +=
						(s32)(((s64)sig * share_q12 + 2048) >> 12);
					part[j].area_q8 += (s32)(share_q12 >> 4);
				}
			}
		}

		if (!last) {
			for (j = 0; j < n; j++) {
				const struct hx_peak *pk = &algo->peaks[part[j].peak];
				s32 pr = (s32)pk->r << 8;
				s32 pc = (s32)pk->c << 8;

				if (part[j].w_total <= 0)
					continue;
				part[j].mr = clamp_t(s32,
					(s32)div64_u64((u64)part[j].w_row * 2,
						       (u64)part[j].w_total),
					pr - 384, pr + 384);
				part[j].mc = clamp_t(s32,
					(s32)div64_u64((u64)part[j].w_col * 2,
						       (u64)part[j].w_total),
					pc - 384, pc + 384);
			}
		}
	}

	for (j = 0; j < n; j++) {
		u16 area = (u16)max_t(s32, (part[j].area_q8 + 128) >> 8, 1);

		if (part[j].w_total > 0)
			hx_split_contact(algo, part[j].peak, part[j].w_col,
					 part[j].w_row, part[j].w_total,
					 area, part[j].sig_sum);
	}
}

static void hx_split_resolve(struct hx_algo *algo)
{
	int pi, pj;

	memset(algo->units, 0, sizeof(algo->units));
	algo->zone_cell_count = 0;

	for (pi = 0; pi < algo->peak_count; pi++) {
		const struct hx_peak *pk = &algo->peaks[pi];

		if (!algo->zone_map[pk->r * HX_COLS + pk->c])
			hx_split_flood(algo, pi);
	}

	hx_split_close(algo);

	/* Peaks a weaker peak's flood reached join its zone. */
	for (pi = 0; pi < algo->peak_count; pi++) {
		const struct hx_peak *pk = &algo->peaks[pi];
		u8 zid = algo->zone_map[pk->r * HX_COLS + pk->c];
		struct hx_zone_unit *u;
		u8 k;

		if (!zid)
			continue;
		u = &algo->units[zid - 1];
		if (!u->area)
			continue;
		for (k = 0; k < u->n_peaks && u->peaks[k] != pi; k++)
			;
		if (k == u->n_peaks && u->n_peaks < HX_SPLIT_PEAKS)
			u->peaks[u->n_peaks++] = pi;
	}

	for (pj = 0; pj < algo->peak_count; pj++) {
		const struct hx_zone_unit *u = &algo->units[pj];

		if (!u->area || u->w_total == 0)
			continue;
		if (u->n_peaks >= 2)
			hx_split_partition(algo, pj);
		else
			hx_split_contact(algo, pj, u->w_col, u->w_row,
					 u->w_total, u->area, u->sig_sum);
	}
}

void hx_expand_and_resolve(struct hx_algo *algo,
			    struct input_mt_pos *pos, int *cnt)
{
	int i, n;

	memset(algo->zone_map, 0, sizeof(algo->zone_map));
	algo->contact_count = 0;

	if (algo->zone_split) {
		hx_split_resolve(algo);
		goto out;
	}

	/*
	 * peaks[] is sorted ascending, so with more peaks than slots the
	 * strongest are the last ones.  Taking the first HIMAX_MAX_TOUCH
	 * dropped exactly those; skip the weakest instead and keep the
	 * ascending expansion order among the rest.
	 */
	n = algo->peak_count;
	i = n > HIMAX_MAX_TOUCH ? n - HIMAX_MAX_TOUCH : 0;

	for (; i < n; i++) {
		struct hx_contact *ct = &algo->contacts[algo->contact_count];
		bool clean;

		clean = hx_expand_single_peak(algo, i, ct);
		if (!clean)
			hx_local_centroid(algo, i, ct);
		if (hx_finish_contact(algo, i, ct))
			algo->contact_count++;
	}

	/* If more peaks than slots, keep the strongest signal_sum contacts */
	if (algo->contact_count > HIMAX_MAX_TOUCH) {
		/* Selection-sort descending by signal_sum, keep first MAX */
		u8 ci, cj;

		for (ci = 0; ci + 1 < algo->contact_count; ci++) {
			u8 best = ci;

			for (cj = ci + 1; cj < algo->contact_count; cj++) {
				if (algo->contacts[cj].signal_sum >
				    algo->contacts[best].signal_sum)
					best = cj;
			}
			if (best != ci)
				swap(algo->contacts[ci], algo->contacts[best]);
		}
		algo->contact_count = HIMAX_MAX_TOUCH;
	}

out:
	/* Convert Q8.8 grid coordinates to output space (1 px or 0.1 px units):
	 *   x = ct->x * scale / 6
	 *   y = 5 * ct->y * scale / 32
	 * Matching touchscreen-size-x/y = <2560>/<1600> (scale 1) or
	 * <25600>/<16000> (scale 10).
	 */
	algo->stats.contacts += algo->contact_count;
	*cnt = algo->contact_count;
	{
		s32 s = algo->coord_scale ?: 1;

		for (i = 0; i < *cnt; i++) {
			struct hx_contact *ct = &algo->contacts[i];

			pos[i].x = clamp_val(ct->x * s / 6, 0, S16_MAX);
			pos[i].y = clamp_val(5 * ct->y * s / 32, 0, S16_MAX);
		}
	}
}

/* ======================================================================== */
/* Phase 3A — greedy distance-matching tracker                              */
/* ======================================================================== */

/*
 * Squared distance from a detection to a track's *predicted* position.
 * Prediction: next_pos = current_pos + velocity.
 */
static inline s64 hx_dist2_predicted(const struct input_mt_pos *a,
				       const struct hx_track *b)
{
	s32 pred_x = b->x + b->vx;
	s32 pred_y = b->y + b->vy;
	s32 dx = a->x - pred_x;
	s32 dy = a->y - pred_y;

	return (s64)dx * dx + (s64)dy * dy;
}

static inline s64 hx_dist2_pos(const struct input_mt_pos *a,
			       const struct hx_track *b)
{
	s32 dx = a->x - b->x;
	s32 dy = a->y - b->y;

	return (s64)dx * dx + (s64)dy * dy;
}

static void hx_reset_track(struct hx_track *trk)
{
	memset(trk, 0, sizeof(*trk));
}

/*
 * Position filter: a One Euro filter (Casiez et al., CHI 2012) per track.
 *
 * Without smoothing the centroid wobbles by a few units from frame to
 * frame, which shows as a shaking point during a slow slide, worse on
 * battery where the signal is weaker.  track_smoothing's fixed 1/4 step
 * steadies it but lags about three frames at every speed, which blunts
 * flicks.  This filter's cutoff rises with speed instead:
 *
 *	cutoff = mincutoff + beta * speed
 *
 * so a slow slide is smoothed hard and a flick passes almost as measured.
 * The velocity is how far the measurement is from the filtered position,
 * per second, low-passed per axis at dcutoff; the speed is its magnitude.
 * Matching and prediction keep using x/y;
 * only the reported position is filtered.  It starts on the down position,
 * so a touch-down is reported without lag.
 */
#define HX_FILTER_HZ		120	/* frames per second while touched */
#define HX_FILTER_MAX_MHZ	10000000

/* One frame of a first-order low-pass at @mhz: w / (1 + w), w = 2 pi f / rate, Q16. */
static u32 hx_filter_alpha(s64 mhz)
{
	u64 w = (u64)clamp_t(s64, mhz, 0, HX_FILTER_MAX_MHZ) * 6283;

	return div64_u64(w << 16, w + (u64)HX_FILTER_HZ * 1000000);
}

static void hx_filter_reset(struct hx_track *trk)
{
	trk->fx = trk->x << 8;
	trk->fy = trk->y << 8;
	trk->fvx = 0;
	trk->fvy = 0;
}

/* Start the filter from where the contact is now, moving as it is moving. */
static void hx_filter_snap(struct hx_track *trk)
{
	trk->fx = trk->x << 8;
	trk->fy = trk->y << 8;
	trk->fvx = trk->vx * HX_FILTER_HZ;
	trk->fvy = trk->vy * HX_FILTER_HZ;
}

static void hx_filter_update(const struct hx_algo *algo, struct hx_track *trk)
{
	s32 ex = (trk->x << 8) - trk->fx;
	s32 ey = (trk->y << 8) - trk->fy;
	u32 speed, a;

	if (algo->track_filter_mincutoff <= 0) {
		/* Off: follow the measurement, so turning it on does not jump. */
		hx_filter_reset(trk);
		return;
	}
	a = hx_filter_alpha(algo->track_filter_dcutoff);
	trk->fvx += ((s64)a * (((s64)ex * HX_FILTER_HZ >> 8) - trk->fvx)) >> 16;
	trk->fvy += ((s64)a * (((s64)ey * HX_FILTER_HZ >> 8) - trk->fvy)) >> 16;
	speed = int_sqrt64((s64)trk->fvx * trk->fvx + (s64)trk->fvy * trk->fvy);
	a = hx_filter_alpha(algo->track_filter_mincutoff +
			    (s64)max(algo->track_filter_beta, 0) * speed);
	trk->fx += ((s64)a * ex + (1 << 15)) >> 16;
	trk->fy += ((s64)a * ey + (1 << 15)) >> 16;
}

/*
 * Has an anchored track started to move?  A radius alone has to clear the jump
 * of a tap's centroid as the finger lifts, and so holds a flick back until it
 * has gone that far.  Two things tell the two apart.  The lifting centroid
 * jumps while the signal collapses: under track_tap_fall percent of the touch's
 * peak only track_tap_hard releases, and in the last frames of a lift, under
 * track_tap_floor percent, only twice that.  A flick still has most of its
 * signal when it starts to move; a finger that pressed hard and then slides off
 * lightly is released once it is twice track_tap_hard away, a frame later for a
 * flick.  And once the landing has settled a tap stays put, so a single step of
 * track_tap_speed units is the finger moving.
 */
static bool hx_track_left_anchor(const struct hx_algo *algo,
				 const struct hx_track *trk)
{
	s64 ax = trk->x - trk->ref_x;
	s64 ay = trk->y - trk->ref_y;
	s64 d2 = ax * ax + ay * ay;
	s64 r = algo->track_tap_radius;
	s64 max_r = 4096LL * (algo->coord_scale ?: 1);
	s64 hard = min_t(s64, max_t(s64, algo->track_tap_hard, r), max_r);
	s64 v = algo->track_tap_speed;

	if (r <= 0)
		return true;
	if (algo->track_tap_floor > 0 &&
	    (s64)trk->signal_sum * 100 < (s64)algo->track_tap_floor * trk->sig_peak)
		return d2 > 4 * hard * hard;
	if (d2 > hard * hard)
		return true;
	if (algo->track_tap_fall > 0 &&
	    (s64)trk->signal_sum * 100 < (s64)algo->track_tap_fall * trk->sig_peak)
		return false;
	return d2 > r * r ||
	       (v > 0 && (s64)trk->vx * trk->vx + (s64)trk->vy * trk->vy >= v * v);
}

/* The touch moves: from here on it reports the contact, not the down position. */
static void hx_track_unanchor(const struct hx_algo *algo, struct hx_track *trk)
{
	trk->anchored = false;
	if (algo->track_tap_snap && algo->track_filter_mincutoff > 0)
		hx_filter_snap(trk);
}

/*
 * Row ghost (ghost_row_filter), after the EGoTouchRev service's tracker.
 * On a poorly grounded or charger-coupled panel a finger can raise a weaker
 * false peak elsewhere on its own sensor row.  With two or three contacts
 * on the panel, a new one whose centroid lies on the same row as another
 * contact with at least twice its signal is not started; it is looked at
 * again next frame.
 */
static bool hx_row_ghost(struct hx_algo *algo, int det_cnt, int j)
{
	const struct hx_contact *a = &algo->contacts[j];
	int k;

	if (!algo->ghost_row_filter || det_cnt < 2 || det_cnt > 3 ||
	    j >= algo->contact_count)
		return false;

	for (k = 0; k < det_cnt && k < algo->contact_count; k++) {
		const struct hx_contact *b = &algo->contacts[k];

		if (k == j || (a->y + 128) >> 8 != (b->y + 128) >> 8)
			continue;
		if ((s64)a->signal_sum * 2 < b->signal_sum) {
			algo->stats.rej_row_ghost++;
			return true;
		}
	}
	return false;
}

static bool hx_pair_cost(const struct hx_track *trk,
			 const struct input_mt_pos *det,
			 s32 dist2_max, s64 *out_cost)
{
	s64 d2_pos = hx_dist2_pos(det, trk);
	s64 base = max_t(s64, dist2_max, 0);

	if (trk->debounce == 0 && trk->missed == 0) {
		s64 d2_pred = hx_dist2_predicted(det, trk);
		s64 d2 = min(d2_pos, d2_pred);
		s64 r_base = int_sqrt64(base);
		s64 spd = int_sqrt64((s64)trk->vx * trk->vx +
				     (s64)trk->vy * trk->vy);
		s64 r_gate = r_base + min(spd, r_base);

		if (d2 > r_gate * r_gate)
			return false;
		if (d2_pos > 9 * base)
			return false;
		*out_cost = d2;
		return true;
	}
	/* Missed or debouncing tracks stay strictly within base radius of actual pos. */
	if (d2_pos > base)
		return false;
	*out_cost = d2_pos;
	return true;
}

/*
 * Maximum-cardinality minimum-cost bipartite matching (Hungarian algorithm)
 * for n_trk <= HIMAX_MAX_TOUCH and n_det <= HIMAX_MAX_TOUCH.
 * Dummy columns [n_det .. n_det + n_trk - 1] let any track remain unmatched
 * at cost UNMATCH, strictly above any sum of valid edge costs.
 */
static void hx_hungarian_match(struct hx_algo *algo,
			       const u8 *trks, int n_trk,
			       const u8 *dets, int n_det,
			       s32 dist2_max,
			       int *assigned_det, s64 *assigned_cost)
{
	const s64 UNMATCH = 1LL << 40;
	const s64 INF_COST = 1LL << 50;
	int ncols = n_det + n_trk;
	int i, j;

	for (i = 0; i < n_trk; i++) {
		assigned_det[i] = -1;
		assigned_cost[i] = 0;
	}
	if (n_trk == 0 || n_det == 0)
		return;

	for (i = 0; i < n_trk; i++) {
		for (j = 0; j < n_det; j++) {
			s64 cost;

			if (hx_pair_cost(&algo->tracks[trks[i]],
					 &algo->contacts_pos_tmp[dets[j]],
					 dist2_max, &cost))
				algo->hung_cost[i][j] = cost;
			else
				algo->hung_cost[i][j] = INF_COST;
		}
		for (j = 0; j < n_trk; j++)
			algo->hung_cost[i][n_det + j] = (i == j) ? UNMATCH : INF_COST;
	}

	memset(algo->hung_u, 0, sizeof(algo->hung_u));
	memset(algo->hung_v, 0, sizeof(algo->hung_v));
	memset(algo->hung_p, 0, sizeof(algo->hung_p));
	memset(algo->hung_way, 0, sizeof(algo->hung_way));

	for (i = 1; i <= n_trk; i++) {
		int j0 = 0;

		algo->hung_p[0] = i;
		for (j = 0; j <= ncols; j++) {
			algo->hung_minv[j] = INF_COST * 2;
			algo->hung_used[j] = false;
		}
		do {
			int i0 = algo->hung_p[j0], j1 = 0;
			s64 delta = INF_COST * 2;

			algo->hung_used[j0] = true;
			for (j = 1; j <= ncols; j++) {
				s64 cur;

				if (algo->hung_used[j])
					continue;
				cur = algo->hung_cost[i0 - 1][j - 1] -
				      algo->hung_u[i0] - algo->hung_v[j];
				if (cur < algo->hung_minv[j]) {
					algo->hung_minv[j] = cur;
					algo->hung_way[j] = j0;
				}
				if (algo->hung_minv[j] < delta) {
					delta = algo->hung_minv[j];
					j1 = j;
				}
			}
			if (!j1)
				break;
			for (j = 0; j <= ncols; j++) {
				if (algo->hung_used[j]) {
					algo->hung_u[algo->hung_p[j]] += delta;
					algo->hung_v[j] -= delta;
				} else {
					algo->hung_minv[j] -= delta;
				}
			}
			j0 = j1;
		} while (algo->hung_p[j0] != 0);

		do {
			int j1 = algo->hung_way[j0];

			algo->hung_p[j0] = algo->hung_p[j1];
			j0 = j1;
		} while (j0);
	}

	for (j = 1; j <= n_det; j++) {
		int row = algo->hung_p[j];

		if (row >= 1 && row <= n_trk &&
		    algo->hung_cost[row - 1][j - 1] < UNMATCH) {
			assigned_det[row - 1] = dets[j - 1];
			assigned_cost[row - 1] = algo->hung_cost[row - 1][j - 1];
		}
	}
}

static void hx_apply_match(struct hx_algo *algo,
			   struct input_mt_pos *det,
			   int ti, int di, s64 d2,
			   bool *track_matched, bool *det_used,
			   u16 *jump_released)
{
	struct hx_track *trk = &algo->tracks[ti];

	/* Jump detection: a detection that lands far from where this
	 * track was heading is a finger swap, not a slide.  Release
	 * the old slot and let the detection spawn a new track at a
	 * *different* slot so that lift + press both appear in the
	 * same SYN_REPORT (zero added latency).
	 */
	if (algo->track_jump_dist2 > 0 && trk->age >= 2 &&
	    d2 > algo->track_jump_dist2) {
		algo->stats.tracks_jump++;
		hx_reset_track(trk);
		*jump_released |= (1u << ti);
		track_matched[ti] = true;
		return;
	}

	trk->vx = det[di].x - trk->x;
	trk->vy = det[di].y - trk->y;
	if (algo->track_smoothing) {
		trk->x = (trk->x * 3 + det[di].x) / 4;
		trk->y = (trk->y * 3 + det[di].y) / 4;
	} else {
		trk->x = det[di].x;
		trk->y = det[di].y;
	}
	trk->missed = 0;
	if (di < algo->contact_count)
		trk->signal_sum = algo->contacts[di].signal_sum;
	trk->sig_peak = max(trk->sig_peak, trk->signal_sum);
	if (trk->age < U8_MAX)
		trk->age++;
	if (trk->debounce > 0) {
		trk->debounce--;
		if (trk->debounce == 0) {
			trk->anchor_x = trk->ref_x = trk->x;
			trk->anchor_y = trk->ref_y = trk->y;
			hx_filter_reset(trk);
		}
	} else if (trk->age == 2 && trk->anchored &&
		   algo->track_tap_radius > 0) {
		s64 ax = trk->x - trk->ref_x;
		s64 ay = trk->y - trk->ref_y;
		s64 max_r = 4096LL * (algo->coord_scale ?: 1);
		s64 r2 = 2 * min_t(s64, algo->track_tap_radius, max_r);

		/*
		 * Reported in the frame it was born: the contact was
		 * still growing then and its centroid moves a few
		 * units more (median 9, 15% over 20 on the panel).
		 * Keep reporting that first position but measure the
		 * lock from here, where it has settled -- unless it
		 * moved more than twice the radius, which is the
		 * finger, not the contact.
		 */
		hx_filter_update(algo, trk);
		if (ax * ax + ay * ay > r2 * r2) {
			hx_track_unanchor(algo, trk);
		} else {
			trk->ref_x = trk->x;
			trk->ref_y = trk->y;
		}
	} else {
		hx_filter_update(algo, trk);
		/* Released for good once it moves; also when the lock is off. */
		if (trk->anchored && hx_track_left_anchor(algo, trk))
			hx_track_unanchor(algo, trk);
	}

	track_matched[ti] = true;
	det_used[di] = true;
}

void hx_track_contacts(struct hx_algo *algo,
		       struct input_mt_pos *det, int det_cnt)
{
	bool det_used[HIMAX_MAX_TOUCH]     = { false };
	bool track_matched[HIMAX_MAX_TOUCH] = { false };
	s32  dist2_max = READ_ONCE(algo->track_dist2_max);
	u16  jump_released = 0;  /* bitmask: slots freed by jump detection */
	u16  freed = 0;          /* bitmask: slots freed this frame         */
	u16  born = 0;           /* bitmask: slots started this frame       */
	int i, j, k, pass;
	u8 lost;

	if (det_cnt > HIMAX_MAX_TOUCH)
		det_cnt = HIMAX_MAX_TOUCH;

	/*
	 * A track reported as a palm last frame has served its purpose; one
	 * flagged this frame is held for exactly one report as a palm.
	 * Neither takes part in matching.
	 */
	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &algo->tracks[i];

		if (trk->palm == HX_TRK_PALM_SENT) {
			hx_reset_track(trk);
			freed |= 1u << i;
		} else if (trk->palm == HX_TRK_PALM_NEW)
			track_matched[i] = true;
	}

	for (j = 0; j < det_cnt; j++)
		algo->contacts_pos_tmp[j] = det[j];

	/*
	 * Match in three priority tiers so an unreported debouncing split-lobe
	 * slot or a lingering missed slot cannot steal a detection from a live
	 * reported finger.
	 */
	for (pass = 0; pass < 3; pass++) {
		u8 trks[HIMAX_MAX_TOUCH], dets[HIMAX_MAX_TOUCH];
		int assigned[HIMAX_MAX_TOUCH];
		s64 assigned_cost[HIMAX_MAX_TOUCH];
		int nt = 0, nd = 0;

		for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
			const struct hx_track *trk = &algo->tracks[i];

			if (!trk->active || trk->palm || track_matched[i])
				continue;
			if (pass == 0 && (trk->debounce != 0 || trk->missed != 0))
				continue;
			if (pass == 1 && (trk->debounce != 0 || trk->missed == 0))
				continue;
			if (pass == 2 && trk->debounce == 0)
				continue;
			trks[nt++] = i;
		}
		for (j = 0; j < det_cnt; j++)
			if (!det_used[j])
				dets[nd++] = j;
		if (!nt || !nd)
			continue;

		hx_hungarian_match(algo, trks, nt, dets, nd, dist2_max,
				   assigned, assigned_cost);
		for (k = 0; k < nt; k++) {
			if (assigned[k] < 0)
				continue;
			hx_apply_match(algo, det, trks[k], assigned[k],
				       assigned_cost[k], track_matched,
				       det_used, &jump_released);
		}
	}

	/*
	 * The wait bridges a contact that drops out under a finger.  A frame the
	 * firmware calls empty has no finger left to wait for, so the last lift
	 * of a touch goes out sooner.  The flag covers the whole panel: with
	 * another finger down a lift still waits.
	 */
	lost = algo->track_lost_frames;
	if (algo->base_mode && algo->baseline_fw_finger && !algo->fw_finger)
		lost = min(lost, algo->track_fw_lost_frames);

	/* Age or release unmatched tracks. */
	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &algo->tracks[i];

		if (!trk->active || track_matched[i])
			continue;

		/*
		 * Before the first stable touch is established, drop stray
		 * tracks immediately to prevent noise from being reported.
		 */
		if (algo->track_active_guard && !algo->touch_active) {
			algo->stats.tracks_guard_kill++;
			hx_reset_track(trk);
			freed |= 1u << i;
			continue;
		}

		trk->missed++;
		if (trk->missed > lost) {
			algo->stats.tracks_lost++;
			hx_reset_track(trk);
			freed |= 1u << i;
		}
	}

	freed |= jump_released;

	/* Create new slots for unmatched detections. */
	for (j = 0; j < det_cnt; j++) {
		struct hx_track *trk = NULL;
		s32 sig = j < algo->contact_count ?
			  algo->contacts[j].signal_sum : 0;
		u8 debounce = algo->debounce_base;
		u16 avoid;

		if (det_used[j] || hx_row_ghost(algo, det_cnt, j))
			continue;

		/*
		 * A one-frame noise blip only becomes a touch if it is reported
		 * in the frame it appears: track_min_signal keeps the weakest
		 * from starting at all, and debounce_strong reports at once only
		 * a contact strong enough to be a finger.
		 */
		if (algo->track_min_signal && sig < algo->track_min_signal) {
			algo->stats.rej_weak_start++;
			continue;
		}
		if (algo->debounce_strong && sig >= algo->debounce_strong) {
			debounce = 0;
			/*
			 * Right next to a finger already on the panel a strong
			 * new contact is more often a piece of that finger
			 * split off for a frame than a landing: debounce it as
			 * usual.  Fingers landing together are not held back.
			 */
			for (k = 0; k < HIMAX_MAX_TOUCH; k++) {
				if (algo->tracks[k].active && !(born & (1u << k)) &&
				    !algo->tracks[k].palm &&
				    hx_dist2_predicted(&det[j], &algo->tracks[k]) <
				    4 * (s64)algo->track_dist2_max) {
					debounce = algo->debounce_base;
					break;
				}
			}
		}

		/*
		 * A slot keeps its tracking id for as long as it is reported in
		 * consecutive frames, so a lift and a new touch in one slot
		 * within one frame would read as a jump.  A track reported in
		 * the frame it is born keeps off every slot freed this frame;
		 * otherwise its first frame is unreported and only the slots
		 * jump detection freed need avoiding.
		 */
		avoid = debounce ? jump_released : freed;
		for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
			if (!algo->tracks[i].active && !(avoid & (1u << i))) {
				trk = &algo->tracks[i];
				break;
			}
		}
		if (!trk)
			continue;

		born |= 1u << i;
		trk->active   = true;
		trk->age      = 1;
		trk->missed   = 0;
		trk->debounce = debounce;
		trk->x        = det[j].x;
		trk->y        = det[j].y;
		trk->vx       = 0;
		trk->vy       = 0;
		trk->anchored = algo->track_tap_radius > 0;
		trk->anchor_x = trk->ref_x = det[j].x;
		trk->anchor_y = trk->ref_y = det[j].y;
		hx_filter_reset(trk);
		if (j < algo->contact_count)
			trk->signal_sum = algo->contacts[j].signal_sum;
		trk->sig_peak = trk->signal_sum;

		/* Record what this contact looked like when it was born. */
		algo->stats.tracks_new++;
		{
			struct hx_newlog *lg = &algo->newlog[algo->newlog_head];

			lg->seq        = ++algo->newlog_seq;
			lg->x          = det[j].x;
			lg->y          = det[j].y;
			lg->area       = j < algo->contact_count ?
					     algo->contacts[j].area : 0;
			lg->signal_sum = trk->signal_sum;
			lg->zone_area  = j < algo->contact_count ?
					     algo->contacts[j].zone_area : 0;
			lg->is_edge    = j < algo->contact_count &&
					     algo->contacts[j].is_edge;
			if (lg->is_edge)
				algo->stats.tracks_new_edge++;
			algo->newlog_head = (algo->newlog_head + 1) % HX_NEWLOG;
		}
	}

	/* This frame's report carries the palm; the next call releases it. */
	for (i = 0; i < HIMAX_MAX_TOUCH; i++)
		if (algo->tracks[i].palm == HX_TRK_PALM_NEW)
			algo->tracks[i].palm = HX_TRK_PALM_SENT;
}

int hx_count_stable_tracks(struct hx_algo *algo)
{
	int i, cnt = 0;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		if (algo->tracks[i].active && algo->tracks[i].debounce == 0)
			cnt++;
	}
	return cnt;
}
