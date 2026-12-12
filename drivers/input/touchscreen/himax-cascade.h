/* SPDX-License-Identifier: GPL-2.0 */
/*
 * What the two HX83121A drivers on the HUAWEI MateBook E Go share.  The
 * master (himax-spi, finger touch) and the cascade slave (himax_hx83121a_pen,
 * active pen) are one controller, so the master's IDLE request also slows
 * the slave's frames, and the master must not ask for IDLE while the pen is
 * in use.
 */
#ifndef _HIMAX_CASCADE_H
#define _HIMAX_CASCADE_H

#include <linux/ktime.h>
#include <linux/types.h>

/*
 * True while the master's frames say IDLE, and from its first enter-IDLE
 * request until the panel is touched, the IC scans normally again or the
 * master starts its wait over; false after every init.
 */
bool himax_hx83121a_ic_idle(void);

/* The pen is in use: the master does not ask for IDLE for a while. */
void himax_hx83121a_pen_active(void);

/*
 * What the master's newest frame says about one spot of the panel, for the
 * slave to tell a pen from a finger the slave mistakes for one.  Master and
 * slave index the panel's 40 x 60 cells alike, so the slave's TX1 anchor is
 * a master cell.
 */
struct himax_hx83121a_frame_info {
	u32 seq;	/* master frames taken since probe; 0: none yet */
	ktime_t t;	/* when the newest one was taken */
	bool touch;	/* one of its cells near the spot is touched */
	u16 pen_noise;	/* its status word 24, the firmware's pen noise level */
};

/*
 * Fill @info for the cells within @radius of (@row, @col).  Process context
 * only (the master's frame thread holds the same spinlock); never waits for
 * a master frame.
 */
void himax_hx83121a_frame_info(int row, int col, int radius,
			       struct himax_hx83121a_frame_info *info);

#endif
