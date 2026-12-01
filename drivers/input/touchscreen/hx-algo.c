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
 * A contact within sqrt(HIMAX_TRACK_MATCH_DIST2) of a track's predicted
 * position (1 unit = 0.104 mm) is taken as the same finger.  A finger stays
 * within about 6 mm of the prediction from one frame to the next; a wider
 * radius lets a finger landing near one that has just lifted (whose track
 * lingers for HIMAX_TRACK_LOST_FRAMES) take over that track, and the tap is
 * lost.
 */
#define HIMAX_TRACK_MATCH_DIST2   (115 * 115)
#define HIMAX_TRACK_LOST_FRAMES   3
#define HIMAX_NEW_TOUCH_DEBOUNCE  2

/* ======================================================================== */
/* Initialisation                                                            */
/* ======================================================================== */

void hx_algo_init_defaults(struct hx_algo *algo)
{
	algo->cmf_enabled        = true;
	algo->cmf_exclusion      = 250;
	algo->cmf_max_correction = 500;
	algo->iir_enabled        = true;
	algo->iir_decay_weight   = 200;
	algo->iir_decay_step     = 80;
	algo->iir_noise_floor    = 5;
	algo->iir_gate_floor     = 200;
	algo->iir_gate_ratio_q8  = 26;
	algo->macro_threshold    = 800;
	algo->peak_threshold     = 800;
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
	algo->track_dist2_max   = HIMAX_TRACK_MATCH_DIST2;
	algo->track_lost_frames = HIMAX_TRACK_LOST_FRAMES;
	algo->debounce_base     = HIMAX_NEW_TOUCH_DEBOUNCE;
	algo->track_smoothing   = true;
	algo->track_active_guard   = true;
	algo->track_start_debounce = 2;
	algo->track_jump_dist2     = 0;  /* disabled by default */
	algo->track_tap_radius     = 0;  /* anchor lock off by default */
	algo->track_filter_mincutoff = 0;  /* position filter off by default */
	algo->track_filter_beta      = 15;
	algo->track_filter_dcutoff   = 30000;
}

/* ======================================================================== */
/* Phase 1A — baseline subtraction                                          */
/* ======================================================================== */

static void hx_prepare_frame_baseline(struct hx_algo *algo, const u16 *raw)
{
	int r, c;

	for (r = 0; r < HX_ROWS; r++) {
		for (c = 0; c < HX_COLS; c++) {
			int idx = r * HX_COLS + c;
			s32 sample = (s32)le16_to_cpup(raw + idx) - HX_BASELINE;

			algo->frame[r][c] = clamp_t(s32, sample, SHRT_MIN, SHRT_MAX);
		}
	}

	/* pixel [0][0] is always invalid on this panel layout */
	algo->frame[0][0] = 0;

	/* Keep the untouched frame for the diagnostic dump; everything after
	 * this point (CMF, edge boost, IIR) rewrites frame[] in place. */
	memcpy(algo->raw_frame, algo->frame, sizeof(algo->frame));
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
	for (r = 0; r < HX_ROWS; r++) {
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
	for (c = 0; c < HX_COLS; c++) {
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

	if (algo->cmf_enabled)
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
		 * signal_sum >= macro_threshold * area always holds; with the
		 * shipped defaults (400 vs 800) this test can never be true.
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
static void hx_track_cell(const struct hx_track *trk, int *r, int *c)
{
	*c = clamp_t(int, (trk->x * 6) >> 8, 0, HX_COLS - 1);
	*r = clamp_t(int, ((trk->y * 32) / 5) >> 8, 0, HX_ROWS - 1);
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
		hx_track_cell(trk, &tr, &tc);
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
				hx_track_cell(&algo->tracks[j], &tr, &tc);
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
		hx_track_cell(trk, &r, &c);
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
 * drift range [3/8, 3/4] of peak_threshold and the row gradient is low
 * while the row signal sum is high relative to the peak.
 */
static bool hx_detect_pressure_drift(const struct hx_algo *algo, int r, int c)
{
	s16 peak_sig  = algo->frame[r][c];
	s16 limit3_4  = (algo->peak_threshold * 3) >> 2;
	s16 limit3_8  = (algo->peak_threshold * 3) >> 3;
	int grad_sum  = 0;
	int row_sum   = 0;
	int col;

	if (peak_sig > limit3_4 || peak_sig < limit3_8)
		return false;

	for (col = 1; col < HX_COLS - 1; col++) {
		int grad = abs((int)hx_frame_at(algo, r, col + 1) -
			       (int)hx_frame_at(algo, r, col - 1));

		if (grad > algo->peak_threshold / 3)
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
			struct hx_peak peak;
			int dr, dc;
			s32 nbr_sum = 0;

			if (v < algo->peak_threshold)
				continue;
			if (!hx_is_asymmetric_peak(algo, r, c))
				continue;
			if (hx_detect_pressure_drift(algo, r, c)) {
				algo->stats.rej_drift++;
				continue;
			}

			for (dr = -1; dr <= 1; dr++)
				for (dc = -1; dc <= 1; dc++) {
					if (dr == 0 && dc == 0)
						continue;
					nbr_sum += hx_frame_at(algo, r + dr, c + dc);
				}

			peak = (struct hx_peak){
				.r         = r,
				.c         = c,
				.z         = v,
				.nbr_sum   = nbr_sum,
				.zone_area = zone->area,
				.zone_id   = zone->id,
			};
			algo->stats.peaks_raw++;
			hx_insert_peak(algo, &peak);
		}
	}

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
	 * above-threshold neighbour.
	 */
	{
		u8 dst = 0, i;

		for (i = 0; i < algo->peak_count; i++) {
			bool on_edge = (algo->peaks[i].r == 0 ||
					algo->peaks[i].r == HX_ROWS - 1 ||
					algo->peaks[i].c == 0 ||
					algo->peaks[i].c == HX_COLS - 1);
			u16 min_area = on_edge ? algo->edge_min_area : 2;

			if (algo->peaks[i].zone_area >= min_area)
				algo->peaks[dst++] = algo->peaks[i];
			else
				algo->stats.rej_minarea++;
		}
		algo->peak_count = dst;
	}

	/* --- Edge peak filter: weak edge peaks < max_sig * 5/8 --- */
	{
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
		int d;

		area++;
		sig_sum += sig;
		w_col += (s64)c * 128 * sig;
		w_row += (s64)r * 128 * sig;
		w_total += sig;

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
			w_col += (s64)nc * 128 * sig;
			w_row += (s64)nr * 128 * sig;
			w_total += sig;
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

void hx_expand_and_resolve(struct hx_algo *algo,
			    struct input_mt_pos *pos, int *cnt)
{
	int i, n;

	memset(algo->zone_map, 0, sizeof(algo->zone_map));
	algo->contact_count = 0;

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
		/*
		 * ct->area is measured at half the peak and so is roughly the same
		 * for a fingertip and for a fragment of a palm (measured on the
		 * panel: 8-20 vs 5-21 cells).  The macro-zone area at the absolute
		 * threshold is the quantity that can tell them apart; carry it along
		 * so the contact log can show it.
		 */
		ct->zone_area = algo->peaks[i].zone_area;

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
			continue;
		}

		/* Push edge centroids outward toward physical sensor boundary */
		if (ct->is_edge)
			hx_edge_compensate(algo, ct);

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

	/* Convert Q8.8 grid coordinates to output space matching rxtx2xy:
	 *   x = ct->x / 6       (maps to [~21, ~2539])
	 *   y = 5 * ct->y / 32  (maps to [~20, ~1580])
	 * This matches the coordinate range the DT/touchscreen_properties
	 * are calibrated for.
	 */
	algo->stats.contacts += algo->contact_count;
	*cnt = algo->contact_count;
	for (i = 0; i < *cnt; i++) {
		struct hx_contact *ct = &algo->contacts[i];

		pos[i].x = clamp_val((s32)(ct->x / 6), 0, SZ_64K - 1);
		pos[i].y = clamp_val((s32)(5 * ct->y / 32), 0, SZ_64K - 1);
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

struct hx_match_candidate {
	u8  track_idx;
	u8  det_idx;
	s64 dist2;
};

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

void hx_track_contacts(struct hx_algo *algo,
		       struct input_mt_pos *det, int det_cnt)
{
	bool det_used[HIMAX_MAX_TOUCH]     = { false };
	bool track_matched[HIMAX_MAX_TOUCH] = { false };
	u16  jump_released = 0;  /* bitmask: slots freed by jump detection */
	struct hx_match_candidate cand[HIMAX_MAX_TOUCH * HIMAX_MAX_TOUCH];
	int cand_cnt = 0;
	int i, j, k;

	/*
	 * A track reported as a palm last frame has served its purpose; one
	 * flagged this frame is held for exactly one report as a palm.
	 * Neither takes part in matching.
	 */
	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &algo->tracks[i];

		if (trk->palm == HX_TRK_PALM_SENT)
			hx_reset_track(trk);
		else if (trk->palm == HX_TRK_PALM_NEW)
			track_matched[i] = true;
	}

	/*
	 * Build a candidate list of (track, detection) pairs within the
	 * maximum allowed squared distance.
	 */
	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		struct hx_track *trk = &algo->tracks[i];

		if (!trk->active || trk->palm)
			continue;

		for (j = 0; j < det_cnt; j++) {
			s64 d2 = hx_dist2_predicted(&det[j], trk);

			if (d2 > algo->track_dist2_max)
				continue;

			cand[cand_cnt].track_idx = i;
			cand[cand_cnt].det_idx   = j;
			cand[cand_cnt].dist2     = d2;
			cand_cnt++;
		}
	}

	/* Selection-sort candidates by distance (max 100 entries). */
	for (i = 0; i < cand_cnt; i++) {
		int best = i;

		for (j = i + 1; j < cand_cnt; j++) {
			if (cand[j].dist2 < cand[best].dist2 ||
			    (cand[j].dist2 == cand[best].dist2 &&
			     cand[j].track_idx < cand[best].track_idx) ||
			    (cand[j].dist2 == cand[best].dist2 &&
			     cand[j].track_idx == cand[best].track_idx &&
			     cand[j].det_idx < cand[best].det_idx))
				best = j;
		}
		if (best != i)
			swap(cand[i], cand[best]);
	}

	/* Greedy assignment: take the shortest-distance uncontested pair. */
	for (k = 0; k < cand_cnt; k++) {
		struct hx_match_candidate *m = &cand[k];
		struct hx_track *trk;

		if (track_matched[m->track_idx] || det_used[m->det_idx])
			continue;

		trk = &algo->tracks[m->track_idx];
		if (!trk->active || trk->palm)
			continue;

		/* Jump detection: a detection that lands far from where this
		 * track was heading is a finger swap, not a slide.  Release
		 * the old slot and let the detection spawn a new track at a
		 * *different* slot so that lift + press both appear in the
		 * same SYN_REPORT (zero added latency).
		 *
		 * The test is the deviation from the *predicted* position,
		 * which is what m->dist2 already holds.  Comparing the raw
		 * displacement instead makes the threshold a disguised speed
		 * limit: a smooth slide faster than sqrt(track_jump_dist2)
		 * units per frame trips it every frame, and because the
		 * replacement track starts at debounce_base and is only
		 * eligible again at age >= 2, it can never reach debounce 0.
		 * The contact then stops being reported for as long as the
		 * finger keeps moving that fast.  With the shipped 6400 that
		 * limit was 80 units/frame -- about 1 m/s on this panel, well
		 * inside normal flick-scrolling, and measured on the device as
		 * one swipe arriving as ~15 separate contacts.
		 */
		if (algo->track_jump_dist2 > 0 && trk->age >= 2 &&
		    m->dist2 > algo->track_jump_dist2) {
			algo->stats.tracks_jump++;
			hx_reset_track(trk);
			jump_released |= (1u << m->track_idx);
			track_matched[m->track_idx] = true;
			/* det stays unused → picked up by new-slot logic */
			continue;
		}

		/* Update position: smooth or direct. */
		trk->vx = det[m->det_idx].x - trk->x;
		trk->vy = det[m->det_idx].y - trk->y;
		if (algo->track_smoothing) {
			trk->x = (trk->x * 3 + det[m->det_idx].x) / 4;
			trk->y = (trk->y * 3 + det[m->det_idx].y) / 4;
		} else {
			trk->x = det[m->det_idx].x;
			trk->y = det[m->det_idx].y;
		}
		trk->missed = 0;
		if (m->det_idx < algo->contact_count)
			trk->signal_sum = algo->contacts[m->det_idx].signal_sum;
		if (trk->age < U8_MAX)
			trk->age++;
		if (trk->debounce > 0) {
			trk->debounce--;
			/* Reported from now on: this is the down position. */
			if (trk->debounce == 0) {
				trk->anchor_x = trk->x;
				trk->anchor_y = trk->y;
				hx_filter_reset(trk);
			}
		} else {
			if (trk->anchored) {
				s32 ax = trk->x - trk->anchor_x;
				s32 ay = trk->y - trk->anchor_y;
				s32 r  = algo->track_tap_radius;

				/* Released for good once it moves; also when the lock is off. */
				if (r <= 0 || ax * ax + ay * ay > r * r)
					trk->anchored = false;
			}
			hx_filter_update(algo, trk);
		}

		track_matched[m->track_idx] = true;
		det_used[m->det_idx]        = true;
	}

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
			continue;
		}

		trk->missed++;
		if (trk->missed > algo->track_lost_frames) {
			algo->stats.tracks_lost++;
			hx_reset_track(trk);
		}
	}

	/* Create new slots for unmatched detections. */
	for (j = 0; j < det_cnt; j++) {
		struct hx_track *trk = NULL;

		if (det_used[j])
			continue;

		for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
			if (!algo->tracks[i].active &&
			    !(jump_released & (1u << i))) {
				trk = &algo->tracks[i];
				break;
			}
		}
		if (!trk)
			continue;

		trk->active   = true;
		trk->age      = 1;
		trk->missed   = 0;
		trk->debounce = algo->debounce_base;
		trk->x        = det[j].x;
		trk->y        = det[j].y;
		trk->vx       = 0;
		trk->vy       = 0;
		trk->anchored = algo->track_tap_radius > 0;
		trk->anchor_x = det[j].x;
		trk->anchor_y = det[j].y;
		hx_filter_reset(trk);
		if (j < algo->contact_count)
			trk->signal_sum = algo->contacts[j].signal_sum;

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
