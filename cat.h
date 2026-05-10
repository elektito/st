/*
 * cat.h — desktop cat that follows the caret.
 *
 * Sprite data (cat_sprites.h) is derived from rhuizer/alleycat
 * (https://github.com/rhuizer/alleycat), which is licensed GPL-3.0.
 * The cat module here is therefore GPL-3.0 — see cat.c for the full notice.
 * The rest of st remains MIT.
 */
#ifndef CAT_H
#define CAT_H

#include <time.h>
#include <X11/Xlib.h>

typedef struct {
	int scale;              /* visual zoom factor (>= 1) */
	int speed_pxs;          /* walking speed in pixels per second */
	int gap_px;             /* breathing room between caret and cat */
	int idle_delay_ms;      /* caret stillness before the cat starts chasing */
	int start_delay_ms;     /* hide the cat for this long after launch */
	int sit_change_min_ms;  /* min ms between idle-pose changes */
	int sit_change_max_ms;  /* max ms between idle-pose changes */
} CatConfig;

void cat_init(Display *dpy, int screen, Visual *vis, Colormap cmap,
              int depth, unsigned long ink_pixel, unsigned long bg_pixel,
              const CatConfig *config);

void cat_resize(int win_w, int win_h);

/* Where the caret currently lives, in window pixel coordinates.
 * x: right edge of the caret cell.
 * y: caret cell baseline (bottom-of-cell pixel) — the cat lines its feet up
 *    here when it starts walking. */
void cat_set_target(int caret_px_x, int caret_px_y);

/* Advances animation state if its frame deadline has passed. Returns 1 if
 * anything changed (caller should schedule a redraw). */
int  cat_tick_if_due(const struct timespec *now);

/* Milliseconds until the cat's next scheduled tick. Negative if the cat is
 * quiescent and doesn't need to be woken. */
double cat_timeout_ms(const struct timespec *now);

/* Draws the current frame at the cat's current position onto target. */
void cat_draw_current(Drawable target, GC gc);

/* Pixel y range that needs repainting on the next draw — the union of the
 * previous frame's bounding box and the upcoming frame's. */
void cat_dirty_yrange(int *top_y, int *bot_y);

/* Returns 1 if the cat is currently visible on screen. */
int cat_visible(void);

#endif
