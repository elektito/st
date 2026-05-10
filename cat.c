/*
 * cat.c — desktop cat that follows the caret in st.
 *
 * Sprite data (cat_sprites.h) is derived from rhuizer/alleycat
 * (https://github.com/rhuizer/alleycat) and is © 2009 Ronald Huizer,
 * licensed under GPL-3.0-or-later. The animation/rendering code in this
 * file is therefore also distributed under GPL-3.0-or-later. The rest of
 * st remains under its original MIT/X license.
 *
 * Sprite encoding (unchanged from the upstream source):
 *   - 2 bits per pixel, packed MSB-first, 4 pixels per byte.
 *   - CGA mode-4 palette 1, high intensity.
 *   - Palette index 3 (white) is treated as transparent.
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <X11/Xlib.h>
#include <X11/Xutil.h>

#include "cat.h"
#include "cat_sprites.h"

/* Internal animation pacing. Position updates faster than frame changes so
 * the body keeps gliding smoothly across the visible "snap" when the
 * 6-frame walk cycle wraps. These are mechanics, not user knobs. */
#define TICK_PERIOD_MS    33    /* ~30 fps position updates */
#define FRAME_PERIOD_MS  100    /* walk-frame change rate */

/* Internal mechanics. */
#define ARRIVE_TOL_PX     2     /* stop walking when this close to target */
#define JUMP_MIN_DURATION_MS  400
#define JUMP_MAX_DURATION_MS 1500
#define JUMP_HOP_PX            25  /* small hop above start for downward jumps */
#define SWIM_FRAME_PERIOD_MS 120  /* alternate swim_up frames during up-jumps */
#define CATCHUP_MS           400  /* aim to close the gap to caret in this time */
#define CATCHUP_MAX_MULT     6    /* cap effective walk speed at N× base */
#define CATCHUP_RECENT_MS    300  /* only catch up if the target moved this recently */
#define CATCHUP_MAX_DIST_PX  250  /* and only when the gap is small enough to
                                   * plausibly be from typing trailing (not a
                                   * line clear or other big jump) */

/* Sprite source-pixel dimensions; multiplied by cat.cfg.scale at runtime. */
#define WALK_W_SRC  24
#define WALK_H_SRC  11
#define SIT_W_SRC   16
#define SIT_HALF_H_SRC  6
#define SIT_H_SRC  (SIT_HALF_H_SRC * 2)

/* Walk-cycle phase → seq index. The Alley Cat sprites sit in memory in the
 * order 1,2,4,3,5,6 (consecutive 66-byte chunks at seg001:0BD2..0D1C); the
 * original game animates by walking a pointer through that block, so the
 * gait cycle is also 1,2,4,3,5,6. Cycling by numeric label produces a
 * limp — frames 3↔4 swap leg positions out of order. */
static const int WALK_PHASE_TO_SEQ[6] = { 0, 1, 3, 2, 4, 5 };

typedef enum {
	CAT_STATE_SITTING = 0,
	CAT_STATE_WAITING,    /* caret moved; counting down to chase */
	CAT_STATE_WALKING,
	CAT_STATE_JUMPING,
} CatState;

#define CAT_MAX_FRAMES (sizeof(CAT_FRAMES) / sizeof(CAT_FRAMES[0]))

static struct {
	Display       *dpy;
	int            screen;
	Visual        *vis;
	GC             invert_gc;       /* GC with function=GXinvert for cat draw */
	CatConfig      cfg;

	Pixmap         masks[CAT_MAX_FRAMES];
	int            built;

	/* world */
	int            win_w, win_h;

	/* animation state */
	double         fx;               /* sub-pixel x position */
	int            y;
	int            walk_phase;       /* 0..5, index into WALK_PHASE_TO_SEQ */
	int            facing_right;     /* 1 = walk_right, 0 = walk_left */
	struct timespec last_tick;
	struct timespec last_frame;
	int            ticking_started;

	/* chase target (caret) and behaviour state */
	CatState       state;
	int            target_px_x;
	int            target_px_y;
	struct timespec target_changed_at;
	int            target_seen;      /* 0 until the cat has been placed once */
	struct timespec init_time;

	/* in-flight jump trajectory: y(t) = y0 + v_y0 * t + 0.5 * g * t^2 */
	double         jump_start_x, jump_start_y;
	double         jump_end_x,   jump_end_y;
	double         jump_v_y0;       /* initial vertical velocity, px/sec */
	double         jump_g;          /* effective gravity, px/sec^2 */
	int            jump_duration_ms;
	struct timespec jump_started_at;

	/* sitting pose (head + body), shuffled occasionally for liveliness */
	int            sit_head_kind;       /* CatKind, but stored as int */
	int            sit_head_seq;
	int            sit_body_seq;
	struct timespec last_sit_change;
	long           next_sit_change_ms;

	/* bbox of the most recent draw, for incremental dirty marking */
	int            last_top_y, last_bot_y;
	int            last_drawn;
} cat;

static void pick_sit_pose(void);
static void compute_bbox_y(int *top_y, int *bot_y);
static void draw_frame(Drawable target, int x, int y, int frame_idx);

/* Scaled sprite dimensions in screen pixels. */
static int walk_w_px(void) { return WALK_W_SRC * cat.cfg.scale; }
static int walk_h_px(void) { return WALK_H_SRC * cat.cfg.scale; }
static int sit_w_px(void)  { return SIT_W_SRC  * cat.cfg.scale; }
static int sit_half_h_px(void) { return SIT_HALF_H_SRC * cat.cfg.scale; }
static int sit_h_px(void)  { return SIT_H_SRC  * cat.cfg.scale; }

static long
ms_diff(const struct timespec *a, const struct timespec *b)
{
	return (a->tv_sec - b->tv_sec) * 1000L
	     + (a->tv_nsec - b->tv_nsec) / 1000000L;
}

static int
find_frame(CatKind kind, int seq)
{
	for (int i = 0; i < CAT_FRAMES_COUNT; i++)
		if (CAT_FRAMES[i].kind == (uint8_t)kind && CAT_FRAMES[i].seq == seq)
			return i;
	return -1;
}

static int
current_frame_idx(void)
{
	int seq = WALK_PHASE_TO_SEQ[cat.walk_phase];
	return find_frame(cat.facing_right ? CAT_KIND_WALK_RIGHT : CAT_KIND_WALK_LEFT,
	                  seq);
}

static void
build_frame(int i)
{
	const CatFrame *f = &CAT_FRAMES[i];
	int sw = f->w, sh = f->h;        /* source dimensions */
	int dw = sw * cat.cfg.scale;
	int dh = sh * cat.cfg.scale;
	int bpr_src = sw / 4;
	int mask_bpr = (dw + 7) / 8;

	/* We only need the silhouette mask; rendering uses GXinvert which
	 * ignores source pixel values, so no XImage is required. */
	char *mask = calloc(dh, mask_bpr);

	for (int y = 0; y < sh; y++) {
		for (int bx = 0; bx < bpr_src; bx++) {
			uint8_t byte = f->data[y * bpr_src + bx];
			for (int p = 0; p < 4; p++) {
				int sx = bx * 4 + p;
				int v = (byte >> (6 - p * 2)) & 3;
				if (v == 3)
					continue;
				/* Set a scale × scale block of mask bits. */
				int dx0 = sx * cat.cfg.scale;
				int dy0 = y * cat.cfg.scale;
				for (int dy = 0; dy < cat.cfg.scale; dy++) {
					for (int dx = 0; dx < cat.cfg.scale; dx++) {
						int px = dx0 + dx;
						int py = dy0 + dy;
						mask[py * mask_bpr + (px >> 3)] |= 1u << (px & 7);
					}
				}
			}
		}
	}

	cat.masks[i] = XCreateBitmapFromData(cat.dpy,
	                  RootWindow(cat.dpy, cat.screen), mask, dw, dh);
	free(mask);
}

void
cat_init(Display *dpy, int screen, Visual *vis, Colormap cmap,
         int depth, unsigned long ink_pixel, unsigned long bg_pixel,
         const CatConfig *config)
{
	(void)cmap;
	(void)depth;
	(void)ink_pixel;
	(void)bg_pixel;
	if (cat.built)
		return;
	cat.dpy = dpy;
	cat.screen = screen;
	cat.vis = vis;
	cat.cfg = *config;
	if (cat.cfg.scale < 1) cat.cfg.scale = 1;
	if (cat.cfg.sit_change_max_ms <= cat.cfg.sit_change_min_ms)
		cat.cfg.sit_change_max_ms = cat.cfg.sit_change_min_ms + 1;

	for (int i = 0; i < CAT_FRAMES_COUNT; i++)
		build_frame(i);

	/* Inverting GC: when paired with the cat's silhouette mask as a clip,
	 * each XFillRectangle inverts only the cat-shaped pixels under it. */
	{
		XGCValues v;
		v.function = GXinvert;
		v.graphics_exposures = False;
		cat.invert_gc = XCreateGC(dpy, RootWindow(dpy, screen),
		                          GCFunction | GCGraphicsExposures, &v);
	}

	cat.built = 1;

	cat.fx = 0;
	cat.y = 0;
	cat.walk_phase = 0;
	cat.facing_right = 0;     /* sitting cat looks left, toward the caret */
	cat.ticking_started = 0;
	cat.state = CAT_STATE_SITTING;
	cat.target_seen = 0;
	cat.last_drawn = 0;
	clock_gettime(CLOCK_MONOTONIC, &cat.init_time);
	srand((unsigned)cat.init_time.tv_nsec);
	pick_sit_pose();
	cat.last_sit_change = cat.init_time;
}

/* Where the cat's left edge wants to sit, given a caret pixel position. */
static double
desired_cat_x(int caret_px_x)
{
	return (double)(caret_px_x + cat.cfg.gap_px);
}

/* Pick a fresh (head, body) combo, weighted toward "looking forward" so the
 * cat mostly faces the caret with the occasional "look away" frame. */
static void
pick_sit_pose(void)
{
	int r = rand() % 8;
	if (r < 4) {                    /* 4/8 — head_front1 (most common) */
		cat.sit_head_kind = CAT_KIND_HEAD_FRONT;
		cat.sit_head_seq = 0;
	} else if (r < 7) {             /* 3/8 — head_front2 */
		cat.sit_head_kind = CAT_KIND_HEAD_FRONT;
		cat.sit_head_seq = 1;
	} else {                        /* 1/8 — head_back, "looking away" */
		cat.sit_head_kind = CAT_KIND_HEAD_BACK;
		cat.sit_head_seq = 0;
	}
	cat.sit_body_seq = rand() % 3;
	cat.next_sit_change_ms =
	    cat.cfg.sit_change_min_ms + rand() % (cat.cfg.sit_change_max_ms - cat.cfg.sit_change_min_ms);
}

/* Pick the cat's y for a given caret baseline pixel: feet on the caret's
 * baseline. Clamp to the window — at the very top of the screen the cat's
 * head is clipped a few pixels, which is preferable to hopping the whole
 * cat down by a row. */
static int
y_for_caret_baseline(int caret_baseline_px)
{
	int y = caret_baseline_px - walk_h_px();
	if (y < 0)
		y = 0;
	if (cat.win_h > 0 && y + walk_h_px() > cat.win_h)
		y = cat.win_h - walk_h_px();
	return y;
}

void
cat_set_target(int caret_px_x, int caret_px_y)
{
	if (!cat.built)
		return;

	/* Stay hidden for a short window after launch so the shell prompt has
	 * a chance to render — otherwise the cat would briefly appear next to
	 * the (0,0) caret before snapping over once the prompt arrives. */
	if (!cat.target_seen) {
		struct timespec now;
		clock_gettime(CLOCK_MONOTONIC, &now);
		if (ms_diff(&now, &cat.init_time) < cat.cfg.start_delay_ms)
			return;
	}

	if (!cat.target_seen) {
		/* First sighting: place the cat directly, no chase animation. */
		cat.fx = desired_cat_x(caret_px_x);
		cat.y  = y_for_caret_baseline(caret_px_y);
		cat.target_px_x = caret_px_x;
		cat.target_px_y = caret_px_y;
		cat.target_seen = 1;
		cat.state = CAT_STATE_SITTING;
		cat.walk_phase = 0;
		cat.facing_right = 0;
		return;
	}

	if (caret_px_x == cat.target_px_x && caret_px_y == cat.target_px_y)
		return;

	/* If we're already walking toward something in the same direction and
	 * the new target doesn't need a jump, just update the goal — don't
	 * restart WAITING. This keeps the cat smoothly tracking the caret as
	 * the user types continuously, instead of stuttering walk/sit/walk. */
	if (cat.state == CAT_STATE_WALKING) {
		/* Only stay in WALKING if the new target is on the *same* line —
		 * otherwise we'd update the target y but never advance cat.y, and
		 * the cat would arrive at the wrong row. Any vertical caret move
		 * falls through to a state reset so the WAITING→WALKING transition
		 * can snap cat.y to the new line. */
		double new_goal_x = (double)(caret_px_x + cat.cfg.gap_px);
		int    new_goal_y = y_for_caret_baseline(caret_px_y);
		int    going_right_old = cat.facing_right;
		int    going_right_new = (new_goal_x > cat.fx);
		if (going_right_old == going_right_new && new_goal_y == cat.y) {
			cat.target_px_x = caret_px_x;
			cat.target_px_y = caret_px_y;
			/* Refresh the activity timer so the walking-speed catchup
			 * logic stays engaged across continuous typing. */
			clock_gettime(CLOCK_MONOTONIC, &cat.target_changed_at);
			return;
		}
	}

	cat.target_px_x = caret_px_x;
	cat.target_px_y = caret_px_y;
	clock_gettime(CLOCK_MONOTONIC, &cat.target_changed_at);

	/* Don't interrupt a jump mid-air — it'll finish, then re-evaluate. */
	if (cat.state == CAT_STATE_JUMPING)
		return;

	if (cat.state == CAT_STATE_SITTING || cat.state == CAT_STATE_WALKING)
		cat.state = CAT_STATE_WAITING;
}

void
cat_resize(int win_w, int win_h)
{
	cat.win_w = win_w;
	cat.win_h = win_h;
	/* Clamp the cat into the new bounds rather than teleporting it to 0,0. */
	int max_x = win_w - walk_w_px();
	if (max_x < 0) max_x = 0;
	if (cat.fx > max_x) cat.fx = max_x;
	if (cat.fx < 0)     cat.fx = 0;
	int max_y = win_h - walk_h_px();
	if (max_y < 0) max_y = 0;
	if (cat.y > max_y) cat.y = max_y;
	if (cat.y < 0)     cat.y = 0;
}

double
cat_timeout_ms(const struct timespec *now)
{
	if (!cat.built)
		return -1;
	if (cat.state == CAT_STATE_SITTING) {
		if (!cat.target_seen)
			return -1;
		long elapsed = ms_diff(now, &cat.last_sit_change);
		long remaining = cat.next_sit_change_ms - elapsed;
		return remaining < 0 ? 0 : (double)remaining;
	}
	if (!cat.ticking_started)
		return 0;
	long elapsed = ms_diff(now, &cat.last_tick);
	double remaining = (double)TICK_PERIOD_MS - (double)elapsed;
	return remaining < 0 ? 0 : remaining;
}

/* Tiny absolute helper so cat.c needn't pull in <math.h>. */
static double fabs_int(double v) { return v < 0 ? -v : v; }

int
cat_tick_if_due(const struct timespec *now)
{
	if (!cat.built)
		return 0;
	if (!cat.ticking_started) {
		cat.last_tick = *now;
		cat.last_frame = *now;
		cat.ticking_started = 1;
		return 0;
	}
	long dt = ms_diff(now, &cat.last_tick);
	if (dt < TICK_PERIOD_MS)
		return 0;
	cat.last_tick = *now;

	if (cat.state == CAT_STATE_SITTING) {
		if (!cat.target_seen)
			return 0;
		long elapsed_sit = ms_diff(now, &cat.last_sit_change);
		if (elapsed_sit < cat.next_sit_change_ms)
			return 0;
		pick_sit_pose();
		cat.last_sit_change = *now;
		return 1;
	}

	if (cat.state == CAT_STATE_WAITING) {
		/* If the caret has crossed into the cat's horizontal space, dodge
		 * immediately — skip the normal idle delay. */
		int delay = cat.cfg.idle_delay_ms;
		if (cat.target_px_x >= (int)cat.fx)
			delay = 0;
		if (ms_diff(now, &cat.target_changed_at) < delay)
			return 0;

		/* Idle long enough — pick walk or jump based on vertical delta. */
		double goal_x = desired_cat_x(cat.target_px_x);
		int    goal_y = y_for_caret_baseline(cat.target_px_y);
		int    dy_abs = (goal_y > cat.y) ? (goal_y - cat.y) : (cat.y - goal_y);

		if (dy_abs >= walk_h_px()) {
			cat.state = CAT_STATE_JUMPING;
			cat.jump_start_x = cat.fx;
			cat.jump_start_y = cat.y;
			/* Land on the target line; cap horizontal jump distance
			 * proportional to dy so the trajectory looks natural and
			 * the cat walks the remainder rather than gliding for ages. */
			cat.jump_end_y = (double)goal_y;
			double dx_total = goal_x - cat.fx;
			double max_jump_dx = (double)dy_abs * 1.5;
			if (max_jump_dx < 100) max_jump_dx = 100;
			if (max_jump_dx > 400) max_jump_dx = 400;
			if (fabs_int(dx_total) > max_jump_dx) {
				cat.jump_end_x = cat.fx + ((dx_total > 0) ? max_jump_dx
				                                          : -max_jump_dx);
			} else {
				cat.jump_end_x = goal_x;
			}

			/* Pick a target duration scaled by drop distance, then derive
			 * gravity so the parabola lands exactly at jump_end_y.
			 *  - DOWN: small hop above start, fall to target. Apex at y0 - hop.
			 *  - UP:   apex at the target. Cat lands with zero vertical
			 *          velocity, no overshoot above the target row. */
			double dy = (double)dy_abs;
			double T_sec = (sqrt(dy) * 50.0 + 200.0) / 1000.0;
			if (T_sec < JUMP_MIN_DURATION_MS / 1000.0)
				T_sec = JUMP_MIN_DURATION_MS / 1000.0;
			if (T_sec > JUMP_MAX_DURATION_MS / 1000.0)
				T_sec = JUMP_MAX_DURATION_MS / 1000.0;

			if (goal_y < cat.y) {
				/* UP — apex at landing, vy0 = -g*T. From y(T)=y1:
				 *   -g*T*T + 0.5*g*T^2 = -dy   →   g = 2*dy/T^2 */
				cat.jump_g   = 2.0 * dy / (T_sec * T_sec);
				cat.jump_v_y0 = -cat.jump_g * T_sec;
			} else {
				/* DOWN — small hop above start, then fall.
				 *   T = sqrt(2/g) * (sqrt(hop) + sqrt(dy + hop))
				 * Solve for g; vy0 = -sqrt(2*g*hop). */
				double hop = (double)JUMP_HOP_PX;
				double sum = sqrt(hop) + sqrt(dy + hop);
				cat.jump_g   = 2.0 * sum * sum / (T_sec * T_sec);
				cat.jump_v_y0 = -sqrt(2.0 * cat.jump_g * hop);
			}
			cat.jump_duration_ms = (int)(T_sec * 1000.0);
			cat.jump_started_at = *now;
			cat.facing_right = (cat.jump_end_x > cat.jump_start_x);
		} else {
			cat.state = CAT_STATE_WALKING;
			cat.y = goal_y;
			cat.last_frame = *now;
			cat.walk_phase = 0;
		}
	}

	if (cat.state == CAT_STATE_JUMPING) {
		long elapsed = ms_diff(now, &cat.jump_started_at);
		double t = (double)elapsed / (double)cat.jump_duration_ms;
		if (t >= 1.0) {
			cat.fx = cat.jump_end_x;
			cat.y  = (int)cat.jump_end_y;
			double new_goal_x = desired_cat_x(cat.target_px_x);
			int    new_goal_y = y_for_caret_baseline(cat.target_px_y);
			int    new_dy_abs = (new_goal_y > cat.y) ? (new_goal_y - cat.y)
			                                         : (cat.y - new_goal_y);
			if (new_dy_abs >= walk_h_px()) {
				/* Caret moved to a different row mid-jump — re-decide. */
				cat.state = CAT_STATE_WAITING;
			} else if (fabs_int(new_goal_x - cat.fx) > ARRIVE_TOL_PX) {
				/* On the right line but horizontal distance remains —
				 * walk the rest of the way without an idle pause. */
				cat.state = CAT_STATE_WALKING;
				cat.last_frame = *now;
				cat.walk_phase = 0;
			} else {
				cat.state = CAT_STATE_SITTING;
				cat.facing_right = 0;
			}
			return 1;
		}
		/* x is linear; y follows a true parabola with the trajectory
		 * parameters chosen at jump-start so the apex is pinned (at the
		 * target line for UP, just above start for DOWN). */
		double t_sec = (double)elapsed / 1000.0;
		cat.fx = cat.jump_start_x + (cat.jump_end_x - cat.jump_start_x) * t;
		cat.y  = (int)(cat.jump_start_y
		               + cat.jump_v_y0 * t_sec
		               + 0.5 * cat.jump_g * t_sec * t_sec);
		return 1;
	}

	/* Walking: head toward (caret + cat.cfg.gap_px), sit when close enough.
	 * Clamp the goal to the window so an off-screen target (e.g. after a
	 * resize that cut the caret out of view) doesn't leave the cat stuck
	 * walking against an edge with no progress. */
	double goal_x = desired_cat_x(cat.target_px_x);
	double max_goal_x = (double)(cat.win_w - walk_w_px());
	if (max_goal_x < 0) max_goal_x = 0;
	if (goal_x > max_goal_x) goal_x = max_goal_x;
	if (goal_x < 0) goal_x = 0;
	double dx = goal_x - cat.fx;
	if (fabs_int(dx) <= ARRIVE_TOL_PX) {
		cat.state = CAT_STATE_SITTING;
		cat.walk_phase = 0;
		cat.facing_right = 0;     /* sit facing the caret on our left */
		cat.fx = goal_x;          /* snap to exact target */
		return 1;
	}
	cat.facing_right = (dx > 0);

	/* Adaptive speed: speed up so the cat keeps pace with active typing,
	 * but only when the gap is small enough to be plausibly typing-driven.
	 * Big gaps (after a line clear or jump) walk at base speed. */
	double base = (double)cat.cfg.speed_pxs;
	double speed = base;
	double dx_abs = fabs_int(dx);
	if (dx_abs < CATCHUP_MAX_DIST_PX
	    && ms_diff(now, &cat.target_changed_at) < CATCHUP_RECENT_MS) {
		double catchup = dx_abs * 1000.0 / (double)CATCHUP_MS;
		if (catchup > speed) speed = catchup;
		if (speed > base * (double)CATCHUP_MAX_MULT)
			speed = base * (double)CATCHUP_MAX_MULT;
	}

	double dir = cat.facing_right ? 1.0 : -1.0;
	cat.fx += dir * speed * (double)dt / 1000.0;

	if (ms_diff(now, &cat.last_frame) >= FRAME_PERIOD_MS) {
		cat.last_frame = *now;
		cat.walk_phase = (cat.walk_phase + 1) % 6;
	}

	/* Clamp to window. */
	if (cat.fx < 0)
		cat.fx = 0;
	else if (cat.fx + walk_w_px() > cat.win_w)
		cat.fx = cat.win_w - walk_w_px();
	return 1;
}

void
cat_draw_current(Drawable target, GC gc)
{
	(void)gc;
	if (!cat.target_seen)
		return;
	/* Record the bbox we're about to paint into so the next dirty-rect
	 * computation knows where the previous draw landed. */
	compute_bbox_y(&cat.last_top_y, &cat.last_bot_y);
	cat.last_drawn = 1;
	if (cat.state == CAT_STATE_JUMPING) {
		int idx;
		struct timespec now;
		clock_gettime(CLOCK_MONOTONIC, &now);
		long elapsed = ms_diff(&now, &cat.jump_started_at);
		if (cat.jump_end_y < cat.jump_start_y) {
			/* Going up: top-down "swimming through air" pose, animated. */
			int seq = (int)((elapsed / SWIM_FRAME_PERIOD_MS) & 1);
			idx = find_frame(CAT_KIND_SWIM_UP, seq);
			if (idx < 0)
				idx = find_frame(CAT_KIND_SWIM_UP, 0);
		} else {
			/* Going down: hold a single walk pose for the whole arc —
			 * legs don't churn while the cat is airborne. */
			(void)elapsed;
			CatKind kind = cat.facing_right ? CAT_KIND_WALK_RIGHT
			                                : CAT_KIND_WALK_LEFT;
			idx = find_frame(kind, WALK_PHASE_TO_SEQ[0]);
			if (idx < 0)
				idx = find_frame(kind, 0);
		}
		if (idx >= 0)
			draw_frame(target, (int)cat.fx, cat.y, idx);
		return;
	}
	if (cat.state == CAT_STATE_SITTING || cat.state == CAT_STATE_WAITING) {
		/* Composite sitting cat: head_front1 stacked atop body1.
		 * The sit sprite is narrower than the walk sprite (16 vs 24 src px),
		 * so center it horizontally where the walking cat was. */
		int head_idx = find_frame(cat.sit_head_kind, cat.sit_head_seq);
		int body_idx = find_frame(CAT_KIND_BODY, cat.sit_body_seq);
		if (head_idx < 0 || body_idx < 0)
			return;
		int sit_x = (int)cat.fx + (walk_w_px() - sit_w_px()) / 2;
		int sit_y = cat.y + walk_h_px() - sit_h_px();   /* align feet with walk */
		draw_frame(target, sit_x, sit_y, head_idx);
		draw_frame(target, sit_x, sit_y + sit_half_h_px(), body_idx);
		return;
	}
	int idx = current_frame_idx();
	if (idx >= 0)
		draw_frame(target, (int)cat.fx, cat.y, idx);
}

static void
draw_frame(Drawable target, int x, int y, int frame_idx)
{
	if (!cat.built || frame_idx < 0 || frame_idx >= CAT_FRAMES_COUNT)
		return;
	const CatFrame *f = &CAT_FRAMES[frame_idx];
	int dw = f->w * cat.cfg.scale, dh = f->h * cat.cfg.scale;
	XSetClipMask(cat.dpy, cat.invert_gc, cat.masks[frame_idx]);
	XSetClipOrigin(cat.dpy, cat.invert_gc, x, y);
	XFillRectangle(cat.dpy, target, cat.invert_gc, x, y, dw, dh);
	XSetClipMask(cat.dpy, cat.invert_gc, None);
	XSetClipOrigin(cat.dpy, cat.invert_gc, 0, 0);
}

/* Pixel y range covered by the cat in its current state. */
static void
compute_bbox_y(int *top_y, int *bot_y)
{
	switch (cat.state) {
	case CAT_STATE_JUMPING:
		/* Both jump_up and swim_up sprites are 14 source rows tall. */
		*top_y = cat.y;
		*bot_y = cat.y + 14 * cat.cfg.scale;
		return;
	case CAT_STATE_SITTING:
	case CAT_STATE_WAITING: {
		int sit_y = cat.y + walk_h_px() - sit_h_px();
		*top_y = sit_y;
		*bot_y = sit_y + sit_h_px();
		return;
	}
	case CAT_STATE_WALKING:
	default:
		*top_y = cat.y;
		*bot_y = cat.y + walk_h_px();
		return;
	}
}

int
cat_visible(void)
{
	return cat.built && cat.target_seen;
}

void
cat_dirty_yrange(int *top_y, int *bot_y)
{
	int curr_top, curr_bot;
	compute_bbox_y(&curr_top, &curr_bot);
	if (cat.last_drawn) {
		*top_y = (curr_top < cat.last_top_y) ? curr_top : cat.last_top_y;
		*bot_y = (curr_bot > cat.last_bot_y) ? curr_bot : cat.last_bot_y;
	} else {
		*top_y = curr_top;
		*bot_y = curr_bot;
	}
}
