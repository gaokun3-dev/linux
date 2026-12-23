/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Himax HX83121A touch algorithm — data structures and interface.
 *
 * All algorithm state lives in struct hx_algo, which is allocated once in
 * probe via kvzalloc and referenced from struct himax_ts_data.
 */
#ifndef HX_ALGO_H
#define HX_ALGO_H

#include <linux/input/mt.h>
#include <linux/types.h>

/* Grid dimensions — must match the firmware raw frame layout. */
#define HX_ROWS        40
#define HX_COLS        60
#define HX_PIXELS      (HX_ROWS * HX_COLS)  /* 2400 */

/* Detection limits */
#define HX_MAX_ZONES   20
#define HX_MAX_PEAKS   20
#define HX_ZONE_PX_MAX 300  /* pixels stored per macro-zone; palm zones exceed
			     * this but are caught before the limit matters */

/* Maximum simultaneous reported contacts. */
#define HIMAX_MAX_TOUCH 10

/* Histogram bins for the adaptive baseline's median, centred on zero. */
#define HX_BASE_HIST   2048

/* Peaks one zone can hold when zone_split partitions it. */
#define HX_SPLIT_PEAKS 16

/* Localized flat-blob merge hold slots. */
#define HX_MERGE_HOLD_SLOTS 4

/*
 * Upper limits of the hand_* tunables; sysfs rejects larger values.
 * hand_age saturates at U8_MAX, which reads as "not hand", so the hold has
 * to stay well below it; the same goes for the landing window, which is
 * compared with the saturating track age.  Every dilation pass scans up to
 * 2 * margin + 1 cells per cell.
 */
#define HX_HAND_MARGIN_MAX      8       /* cells, ~3.5 cm */
#define HX_HAND_HOLD_MAX        120     /* frames, ~1 s at 120 Hz */
#define HX_HAND_LAND_FRAMES_MAX 60      /* frames, ~0.5 s */
#define HX_HAND_LAND_DIST_MAX   HX_COLS /* cells: the whole panel */

/**
 * struct hx_peak - single detected local-maximum candidate.
 * @r:          row in the grid (0-based)
 * @c:          column in the grid
 * @z:          signal value at the peak
 * @nbr_sum:    sum of all 8-neighbour signals (used for Z8 filter)
 * @nbr_cnt:    count of in-bounds 8-neighbours (8 interior, 5 edge, 3 corner)
 * @zone_area:  area of the macro-zone this peak belongs to
 * @zone_id:    hx_macro_zone::id of that zone
 */
struct hx_peak {
	u8  r;
	u8  c;
	s16 z;
	s32 nbr_sum;
	u8  nbr_cnt;
	u16 zone_area;
	u8  zone_id;
};

struct hx_merge_hold {
	u8 r;
	u8 c;
	u8 ttl;
};

/**
 * struct hx_contact - sub-pixel coordinate after centroid expansion.
 * @x, @y:      Q8.8 fixed-point grid coordinates
 * @area:       number of pixels contributing to this contact
 * @signal_sum: integrated signal over the contact area
 * @is_edge:    true when the centroid is within one cell of the grid boundary
 */
struct hx_contact {
	s32  x;
	s32  y;
	u16  area;
	s32  signal_sum;
	bool is_edge;
	u16  zone_area;   /* area of the macro-zone this contact came from */
};

/**
 * struct hx_track - persistent touch slot state.
 * @active:     slot is in use
 * @x, @y:      current output coordinates [0, 65535]
 * @vx, @vy:    velocity in output units per frame (for prediction)
 * @signal_sum: integrated signal (forwarded to pressure reporting)
 * @age:        frames the slot has been active
 * @missed:     consecutive frames the slot had no matching detection
 * @debounce:   remaining debounce frames before the slot is reported
 * @palm:       HX_TRK_PALM_* once the track turned out to be part of a hand
 */
struct hx_track {
	bool active;
	s32  x;
	s32  y;
	s32  vx;
	s32  vy;
	s32  signal_sum;
	u8   age;
	u8   missed;
	u8   debounce;
	u8   palm;
	/*
	 * Anchor lock (track_tap_radius): until the track has moved away from
	 * where it was first reported (debounce reaching 0; see
	 * hx_track_left_anchor()), that down position is reported instead of
	 * x/y.  Matching and prediction still use x/y.  The distance is taken
	 * from ref_x/ref_y: the down position, or for a track reported in the
	 * frame it was born the position one frame later, once the contact has
	 * settled.
	 */
	bool anchored;
	s32  anchor_x;
	s32  anchor_y;
	s32  ref_x;
	s32  ref_y;
	/* Strongest signal_sum so far, which a lifting finger falls away from. */
	s32  sig_peak;
	/*
	 * Position filter (track_filter_mincutoff): the filtered position in
	 * 1/256 units and the low-passed velocity in units per second.
	 */
	s32  fx;
	s32  fy;
	s32  fvx;
	s32  fvy;
};

/*
 * A reported track that turns out to be part of a hand is not lifted: a
 * lift after a press is a tap.  It is reported once more with
 * MT_TOOL_PALM, which userspace takes as "cancel this contact", and
 * released on the following frame.
 */
#define HX_TRK_PALM_NEW   1  /* flagged this frame, report as palm      */
#define HX_TRK_PALM_SENT  2  /* reported as palm, release on next frame */

/**
 * struct hx_macro_zone - contiguous above-threshold region.
 * @pixels:     1-D indices (r*HX_COLS+c) of up to HX_ZONE_PX_MAX pixels
 * @area:       total pixel count (may exceed HX_ZONE_PX_MAX for palm zones)
 * @signal_sum: sum of positive pixel values within the zone
 * @min_r … max_c: bounding box
 */
struct hx_macro_zone {
	u16 pixels[HX_ZONE_PX_MAX];
	u16 area;
	s32 signal_sum;
	u8  min_r;
	u8  max_r;
	u8  min_c;
	u8  max_c;
	bool is_palm;   /* set by hx_reject_palms(); the zone is kept */
	u8 palm_rule;   /* which rule fired, 1-4; 0 = not a palm      */
	u8 id;          /* per-frame id, as stored in hx_algo::zone_of */
};

/* Number of recent contact births kept for inspection. */
#define HX_NEWLOG      16

/**
 * struct hx_stats - per-stage counters for the frame pipeline.
 *
 * Every stage between "a pixel crossed the threshold" and "a contact was
 * reported" can silently drop or pass a candidate, and until these existed
 * nothing in the driver could say which one did.  That is the question any
 * touch complaint turns into, so the counters are cheap and always on.
 * Free-running; reset by writing anything to the sysfs stats attribute.
 */
struct hx_stats {
	u32 frames_read_err;    /* event stack reads that failed           */
	u32 frames_bad;         /* frames dropped: bad checksum or empty   */
	u32 fw_resets;          /* frames flagging a firmware reset        */
	u32 recoveries;         /* re-inits after bad frames or reads      */
	u32 idle_cmds;          /* enter-IDLE commands sent                */
	u32 idle_frames;        /* frames that came while the IC was idle  */
	u32 frames;             /* frames processed                        */
	u32 frames_reported;    /* frames with at least one stable contact */
	u32 zones;              /* macro-zones found                       */
	u32 zones_evicted;      /* table full, a weaker zone was displaced */
	u32 zones_overflow;     /* table full, the new zone lost           */
	u32 palm_rule[5];       /* [1..4] = how often each palm rule fired */
	u32 peaks_raw;          /* peak candidates before the filters      */
	u32 rej_drift;          /* dropped as pressure drift               */
	u32 rej_isolated;       /* dropped by the isolated-spike gate      */
	u32 rej_minarea;        /* dropped by the minimum-area filter      */
	u32 rej_edgeweak;       /* dropped as a weak edge peak             */
	u32 rej_merged;         /* merged into a close, stronger peak      */
	u32 rej_row_ghost;      /* new contact taken for a row ghost       */
	u32 rej_weak_start;     /* new contact below track_min_signal      */
	u32 fw_finger_frames;   /* frames the firmware reported a finger   */
	u32 contacts;           /* contacts handed to the tracker          */
	u32 rej_contact_area;   /* dropped by the per-contact palm test    */
	u32 tracks_new;         /* slots created                           */
	u32 tracks_new_edge;    /* ... of those, born on a grid border     */
	u32 tracks_jump;        /* released by jump detection              */
	u32 tracks_guard_kill;  /* killed by track_active_guard            */
	u32 tracks_lost;        /* released after track_lost_frames        */
	u32 hand_lands;         /* a palm appeared after a quiet spell     */
	u32 hand_peaks;         /* peaks dropped as part of a hand         */
	u32 hand_cancel_map;    /* tracks cancelled inside the hand map    */
	u32 hand_cancel_land;   /* tracks cancelled landing with a palm    */
	u8  max_contacts;       /* most simultaneous stable contacts seen  */
};

/**
 * struct hx_newlog - what a contact looked like at the moment it was born.
 *
 * A ghost and a fingertip both arrive as "a new touch"; they differ in area,
 * integrated signal and whether they sat on the grid border.  Keeping the
 * last few makes that difference readable after the fact.
 */
/**
 * struct hx_zone_unit - a zone grown from one peak when zone_split is on.
 * @w_col, @w_row, @w_total: weighted centroid sums over the cells at or
 *              above @thold
 * @sig_sum:    signal over those cells
 * @area:       number of those cells
 * @thold:      expansion threshold of the peak that grew the zone
 * @n_peaks:    peaks inside the zone: the one that grew it, then any it
 *              swallowed
 * @peaks:      their indices into hx_algo::peaks
 */
struct hx_zone_unit {
	s64 w_col;
	s64 w_row;
	s32 w_total;
	s32 sig_sum;
	u16 area;
	s16 thold;
	u8  n_peaks;
	u8  peaks[HX_SPLIT_PEAKS];
};

struct hx_newlog {
	u32  seq;
	s32  x;
	s32  y;
	u16  area;
	s32  signal_sum;
	bool is_edge;
	u16  zone_area;
};

/**
 * struct hx_algo - all algorithm state, allocated once in probe.
 *
 * Memory budget: ~95 KB, from kvzalloc.  Never allocate on the stack.
 */
struct hx_algo {
	/* ---- Frame buffers ---- */
	s16 frame[HX_ROWS][HX_COLS];        /* baseline-subtracted signal  */
	/* Copy of frame[] straight after baseline subtraction, before CMF,
	 * edge boost and IIR touch it.  This is the one the panel actually
	 * produced, so it is the only place a per-pixel baseline problem
	 * (thermal drift, a charger, water) is still visible. */
	s16 raw_frame[HX_ROWS][HX_COLS];
	s16 iir_history[HX_ROWS][HX_COLS];  /* IIR temporal-filter history */
	bool iir_initialized;

	/* ---- Scratch buffers (shared between pipeline stages) ---- */
	u8  visited[HX_PIXELS];              /* BFS visited flags           */
	u8  zone_of[HX_PIXELS];              /* hx_macro_zone::id per pixel */
	u8  zone_map[HX_PIXELS];             /* per-pixel zone-ID map       */
	u16 bfs_queue[HX_PIXELS];            /* ring-buffer BFS queue       */

	/* ---- Adaptive baseline (baseline_mode 1) ---- */
	s32  base_q8[HX_PIXELS];       /* per-cell baseline, 1/256 ADC units */
	u8   base_hold[HX_PIXELS];     /* frames a released cell stays held  */
	u16  base_hist[HX_BASE_HIST];  /* scratch: histogram for the median  */
	bool base_init;
	u8   base_mode;                /* baseline_mode the state belongs to */
	bool base_prev_finger;
	bool base_had_freeze;          /* a cell passed the gate last frame  */
	u8   base_recovery;            /* frames spent in recovery           */
	bool fw_finger;                /* the firmware reports a finger; set
					* by the bus code before each frame */

	/* ---- Zone split (zone_split) ---- */
	struct hx_zone_unit units[HX_MAX_PEAKS];
	u16 zone_cells[HX_PIXELS];     /* cells claimed, in claiming order   */
	u16 zone_cell_count;
	u8  split_prev[HX_PIXELS];     /* zone_map before dilation           */
	u8  split_mask[HX_PIXELS];     /* dilation candidate already listed  */
	u16 split_cand[HX_PIXELS];     /* dilation candidates                */
	u16 split_new[HX_PIXELS];      /* cells the dilation added           */
	u8  split_owner[HX_PIXELS];    /* partition seed dedup flags         */

	/* ---- Hungarian matcher scratch ---- */
	struct input_mt_pos contacts_pos_tmp[HIMAX_MAX_TOUCH];
	s64 hung_cost[HIMAX_MAX_TOUCH][HIMAX_MAX_TOUCH * 2];
	s64 hung_u[HIMAX_MAX_TOUCH + 1];
	s64 hung_v[HIMAX_MAX_TOUCH * 2 + 1];
	s64 hung_minv[HIMAX_MAX_TOUCH * 2 + 1];
	u8  hung_p[HIMAX_MAX_TOUCH * 2 + 1];
	u8  hung_way[HIMAX_MAX_TOUCH * 2 + 1];
	bool hung_used[HIMAX_MAX_TOUCH * 2 + 1];

	/* ---- Detection results ---- */
	struct hx_macro_zone zones[HX_MAX_ZONES];
	u8   zone_count;
	/* Scratch slot used to build a zone once zones[] is full, so a
	 * late-scanned contact can still displace a weaker one. */
	struct hx_macro_zone spare;

	struct hx_peak peaks[HX_MAX_PEAKS];
	u8   peak_count;

	struct hx_contact contacts[HIMAX_MAX_TOUCH];
	u8   contact_count;

	/* ---- Tracking state ---- */
	struct hx_track tracks[HIMAX_MAX_TOUCH];
	bool touch_active;
	u8   touch_start_frames;
	u8   coord_scale;          /* output scale: 1 (1 px) or 10 (0.1 px) */

	/* ---- Hand map (hx_hand_update / hx_hand_filter) ---- */
	u8   hand_age[HX_PIXELS];  /* frames since the cell was hand; 255 = not */
	u8   hand_mark[HX_PIXELS]; /* scratch: cells to mark this pass        */
	u8   mark_id[256];         /* scratch: zone ids to mark this pass     */
	u8   hand_tmp[HX_PIXELS];  /* scratch for the dilation                */
	u32  frame_seq;
	u32  palm_seen_seq;        /* last frame with a palm zone             */
	u32  palm_land_seq;        /* first frame of the current palm         */
	bool palm_seen;

	/* ---- Tunable parameters (sysfs-writable, atomically updated) ---- */
	/* Preprocessing */
	u8   baseline_mode;        /* 0 fixed, 1 adaptive with a gate,
				    * 2 the same with the CMF before it   */
	bool baseline_fw_finger;   /* adaptive: trust the firmware's finger
				    * flag (off: assume a finger always)  */
	s16  baseline_gate;        /* adaptive: cells above this pass      */
	bool cmf_enabled;          /* CMF on/off (default: true)           */
	u8   cmf_mode;             /* bit 0 rows, bit 1 columns            */
	s16  cmf_exclusion;        /* exclude pixels > this from CMF mean  */
	s16  cmf_max_correction;   /* clamp per-row/col offset             */
	bool iir_enabled;          /* IIR temporal filter on/off           */
	u16  iir_decay_weight;     /* blend weight 0-256 (256 = no blend)  */
	u16  iir_decay_step;       /* per-frame decay in signal units      */
	s16  iir_noise_floor;      /* clamp-to-zero below this             */
	s16  iir_gate_floor;       /* min dynamic threshold                */
	u8   iir_gate_ratio_q8;    /* dyn threshold = max * ratio/256      */
	/* Detection */
	s16  macro_threshold;      /* minimum pixel value to seed BFS      */
	s16  peak_edge_threshold;  /* peak threshold on column 1, the next
				    * to last column and the last row
				    * (0 = peak_threshold)                */
	s16  peak_drift_limit;     /* scale of the pressure-drift test
				    * (0 = peak_threshold)                */
	u8   peak_merge_radius;    /* drop the weaker of two peaks this
				    * close with a shallow dip between
				    * them (0 = off)                      */
	struct hx_merge_hold peak_merge_holds[HX_MERGE_HOLD_SLOTS];
	u8   min_area;             /* minimum zone area for a peak         */
	s16  peak_threshold;       /* minimum peak signal                  */
	u16  iso_nbr_ratio_q8;     /* isolated-spike gate: keep a peak only
	                            * when nbr_sum * 256 >= z * this        */
	u8   edge_min_area;        /* minimum zone area for an on-edge peak
	                            * (1 = a lone border cell still counts) */
	bool palm_enabled;         /* palm-rejection on/off                */
	bool palm_zone_scan;       /* also look for peaks inside palm zones */
	u16  palm_contact_area;    /* per-contact palm test; 0 = disabled   */
	u8   palm_area_threshold;  /* area >= this → palm                  */
	s32  palm_signal_threshold;/* signal_sum >= this → palm            */
	s16  palm_density_low;     /* signal/area < this → palm            */
	bool hand_enabled;         /* hand map + palm cancel on/off        */
	u8   hand_margin;          /* cells added around palm/hand zones   */
	u8   hand_hold_frames;     /* how long a cell stays hand           */
	u8   hand_land_frames;     /* window around a palm landing         */
	u8   hand_land_dist;       /* reach from a landing palm, in cells  */
	/* Pressure / touch-major reporting */
	bool pressure_enabled;     /* report PRESSURE + TOUCH_MAJOR        */
	/* Edge compensation */
	bool edge_comp_enabled;    /* edge compensation on/off             */
	s16  edge_boost_pct;       /* signal boost for border pixels (%)   */
	s16  edge_push_q8;         /* max outward push in Q8.8 (128=0.5)  */
	s16  edge_blend_q8;        /* blend range in Q8.8 (512=2 cells)   */
	u8   edge_comp_mode;       /* 0 push, 1 stretch the outer cell     */
	u8   edge_peak_mode;       /* 0 all edges vs the strongest edge
				    * peak, 1 outer columns vs their
				    * strongest cell                      */
	bool zone_split;           /* split zones holding several peaks    */
	/* Tracking */
	s32  track_dist2_max;      /* max squared distance for match       */
	u8   track_lost_frames;    /* missed frames before slot release    */
	u8   track_fw_lost_frames; /* the same while the firmware sees no  */
				   /* finger; never more than the above    */
	u8   debounce_base;        /* new-slot debounce count              */
	s32  debounce_strong;      /* a new contact with at least this
				    * signal is reported at once, unless
				    * track_start_debounce holds the first
				    * touch back (0 = off)                */
	s32  track_min_signal;     /* a new contact needs this much signal
				    * to start a track (0 = off)          */
	bool ghost_row_filter;     /* drop a new contact on the row of one
				    * with twice its signal (2-3 contacts) */
	bool track_smoothing;      /* position smoothing on/off            */
	bool track_active_guard;   /* kill stray tracks before 1st stable  */
	u8   track_start_debounce; /* frames to confirm touch_active       */
	s32  track_jump_dist2;     /* position jump → force lift+repress   */
	s32  track_tap_radius;     /* hold the down position until the     */
				   /* track moves this far (0 = off)       */
	s32  track_tap_speed;      /* or takes one step this long (0 = off) */
	s32  track_tap_hard;       /* radius while the signal is falling   */
				   /* (at least track_tap_radius)          */
	s32  track_tap_fall;       /* falling: under this % of the touch's */
				   /* peak signal (0 = off; the floor      */
				   /* below still applies)                 */
	s32  track_tap_floor;      /* lifting: under this % of the peak    */
				   /* only twice track_tap_hard releases   */
				   /* (0 = off)                            */
	bool track_tap_snap;       /* on release, report the contact       */
				   /* itself, not the filter behind it     */
	s32  track_filter_mincutoff; /* One Euro cutoff at rest, mHz (0 = off) */
	s32  track_filter_beta;    /* cutoff added per unit/s of speed, mHz */
	s32  track_filter_dcutoff; /* cutoff of the speed estimate, mHz    */

	/* ---- IC (himax-spi, not the algorithm) ---- */
	s32  idle_ms;              /* untouched this long: IC to IDLE      */
				   /* (<= 0 = never)                       */

	/* ---- Diagnostics ---- */
	struct hx_stats  stats;
	struct hx_newlog newlog[HX_NEWLOG];
	u8   newlog_head;
	u32  newlog_seq;
};

/* ---- Public API ---- */

void hx_algo_init_defaults(struct hx_algo *algo);
void hx_algo_set_coord_scale(struct hx_algo *algo, u8 scale);

/* Phase 1: preprocessing (baseline subtraction, CMF, IIR) */
void hx_preprocess_frame(struct hx_algo *algo, const u16 *raw);

/* Phase 2A: macro-zone detection */
void hx_detect_macro_zones(struct hx_algo *algo);

/* Phase 2B: palm rejection */
void hx_reject_palms(struct hx_algo *algo);

/* Forget the hand map; with the tracks, on panel reset and power down */
void hx_hand_reset(struct hx_algo *algo);

/* Phase 2B½: record palm zones in the hand map */
void hx_hand_update(struct hx_algo *algo);

/* Phase 2C: peak detection within surviving zones */
void hx_detect_peaks(struct hx_algo *algo);

/* Phase 2C½: drop hand peaks, flag hand tracks for cancellation */
void hx_hand_filter(struct hx_algo *algo);

/* Phase 2D: zone expansion + weighted centroid → contacts → output positions */
void hx_expand_and_resolve(struct hx_algo *algo,
			    struct input_mt_pos *pos, int *cnt);

/* Phase 3A: greedy tracker update (with velocity prediction) */
/*
 * The position to report for a track: its down position while the anchor
 * lock holds, otherwise its filtered position when the filter is on, its
 * measured position when not.
 *
 * A finger that taps without moving still drifts as it lifts: the contact
 * shrinks and weakens over the last one or two frames and its centroid
 * moves 5-10 units on its own.  Unity starts a drag at 10 px, so a tap on a
 * scrolling list arrives as a scroll.  Holding the down position until the
 * touch has really moved keeps such taps still; a flick moves tens of units
 * in its first frame and is released at once, while a slow slide is held
 * until it is the radius away from where it landed.
 */
static inline void hx_track_report_pos(const struct hx_algo *algo,
				       const struct hx_track *trk,
				       s32 *x, s32 *y)
{
	if (algo->track_tap_radius > 0 && trk->anchored) {
		*x = trk->anchor_x;
		*y = trk->anchor_y;
	} else if (algo->track_filter_mincutoff > 0) {
		*x = (trk->fx + 128) >> 8;
		*y = (trk->fy + 128) >> 8;
	} else {
		*x = trk->x;
		*y = trk->y;
	}
}

void hx_track_contacts(struct hx_algo *algo,
		       struct input_mt_pos *det, int det_cnt);

/* Count slots that have passed debounce */
int hx_count_stable_tracks(struct hx_algo *algo);

#endif /* HX_ALGO_H */
