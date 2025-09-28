/*
 * Copyright © 2006-2009 Simon Thum
 * Copyright © 2012 Jonas Ådahl
 * Copyright © 2014-2015 Red Hat, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "config.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "filter-private.h"
#include "filter.h"
#include "libinput-util.h"

/* Once normalized, touchpads see the same acceleration as mice. that is
 * technically correct but subjectively wrong, we expect a touchpad to be a
 * lot slower than a mouse. Apply a magic factor to slow down all movements
 */
#define TP_MAGIC_SLOWDOWN 0.2968 /* unitless factor */

/* force apple acceleration curve */
#define ACCEL_APPLE_CURVE 1

struct touchpad_accelerator {
	struct motion_filter base;

	accel_profile_func_t profile;

	double velocity;      /* units/us */
	double last_velocity; /* units/us */

	struct pointer_trackers trackers;

	double threshold; /* mm/s */
	double accel;     /* unitless factor */

	int dpi;

	double speed_factor; /* factor based on speed setting */
};

/**
 * Calculate the acceleration factor for the given delta with the timestamp.
 *
 * @param accel The acceleration filter
 * @param unaccelerated The raw delta in the device's dpi
 * @param data Caller-specific data
 * @param time Current time in µs
 *
 * @return A unitless acceleration factor, to be applied to the delta
 */
static inline double
calculate_acceleration_factor(struct touchpad_accelerator *accel,
			      const struct device_float_coords *unaccelerated,
			      void *data,
			      uint64_t time)
{
	double velocity; /* units/us in device-native dpi*/
	double accel_factor;

	trackers_feed(&accel->trackers, unaccelerated, time);
	velocity = trackers_velocity(&accel->trackers, time);
	accel_factor = calculate_acceleration_simpsons(&accel->base,
						       accel->profile,
						       data,
						       velocity,
						       accel->last_velocity,
						       time);
	accel->last_velocity = velocity;

	return accel_factor;
}

static struct normalized_coords
accelerator_filter_touchpad(struct motion_filter *filter,
			    const struct device_float_coords *unaccelerated,
			    void *data,
			    uint64_t time)
{
	struct touchpad_accelerator *accel = (struct touchpad_accelerator *)filter;

	/* Accelerate for device units, normalize afterwards */
	double accel_factor =
		calculate_acceleration_factor(accel, unaccelerated, data, time);
	const struct device_float_coords accelerated = {
		.x = unaccelerated->x * accel_factor,
		.y = unaccelerated->y * accel_factor,
	};

	return normalize_for_dpi(&accelerated, accel->dpi);
}

/* Maps the [-1, 1] speed setting into a constant acceleration
 * range. This isn't a linear scale, we keep 0 as the 'optimized'
 * mid-point and scale down to 0.05 for setting -1 and up to 5 for
 * setting 1. On the premise that if you want a faster cursor, it
 * doesn't matter as much whether you have 0.56789 or 0.56790,
 * but for lower settings it does because you may lose movements.
 * *shrug*.
 */
static inline double
speed_factor(double s)
{
	return pow(s + 1, 2.38) * 0.95 + 0.05;
}

static bool
touchpad_accelerator_set_speed(struct motion_filter *filter, double speed_adjustment)
{
	struct touchpad_accelerator *accel_filter =
		(struct touchpad_accelerator *)filter;

	assert(speed_adjustment >= -1.0 && speed_adjustment <= 1.0);

	filter->speed_adjustment = speed_adjustment;
	accel_filter->speed_factor = speed_factor(speed_adjustment);

	return true;
}

static struct normalized_coords
touchpad_constant_filter(struct motion_filter *filter,
			 const struct device_float_coords *unaccelerated,
			 void *data,
			 uint64_t time)
{
	struct touchpad_accelerator *accel = (struct touchpad_accelerator *)filter;
	struct normalized_coords normalized;
	/* We need to use the same baseline here as the accelerated code,
	 * otherwise our unaccelerated speed is different to the accelerated
	 * speed on the plateau.
	 *
	 * This is a hack, the baseline should be incorporated into the
	 * TP_MAGIC_SLOWDOWN so we only have one number here but meanwhile
	 * this will do.
	 */
	const double baseline = 0.9;

	normalized = normalize_for_dpi(unaccelerated, accel->dpi);
	normalized.x = baseline * TP_MAGIC_SLOWDOWN * normalized.x;
	normalized.y = baseline * TP_MAGIC_SLOWDOWN * normalized.y;

	return normalized;
}

static void
touchpad_accelerator_restart(struct motion_filter *filter, void *data, uint64_t time)
{
	struct touchpad_accelerator *accel = (struct touchpad_accelerator *)filter;

	trackers_reset(&accel->trackers, time);
}

static void
touchpad_accelerator_destroy(struct motion_filter *filter)
{
	struct touchpad_accelerator *accel = (struct touchpad_accelerator *)filter;

	trackers_free(&accel->trackers);
	free(accel);
}

#if ACCEL_APPLE_CURVE == 0

double
touchpad_accel_profile_linear(struct motion_filter *filter,
			      void *data,
			      double speed_in, /* in device units/µs */
			      uint64_t time)
{
	struct touchpad_accelerator *accel_filter =
		(struct touchpad_accelerator *)filter;
	const double threshold = accel_filter->threshold; /* mm/s */
	const double baseline = 0.9;
	double factor; /* unitless */

	/* Convert to mm/s because that's something one can understand */
	speed_in = v_us2s(speed_in) * 25.4 / accel_filter->dpi;

	/*
	   Our acceleration function calculates a factor to accelerate input
	   deltas with. The function is a double incline with a plateau,
	   with a rough shape like this:

	  accel
	 factor
	   ^         ______
	   |        )
	   |  _____)
	   | /
	   |/
	   +-------------> speed in

	   Except the second incline is a curve, but well, asciiart.

	   The first incline is a linear function in the form
		   y = ax + b
		   where y is speed_out
			 x is speed_in
			 a is the incline of acceleration
			 b is minimum acceleration factor
	   for speeds up to the lower threshold, we decelerate, down to 30%
	   of input speed.
		   hence 1 = a * 7 + 0.3
		       0.7 = a * 7  => a := 0.1
		   deceleration function is thus:
			y = 0.1x + 0.3

	   The first plateau is the baseline.

	   The second incline is a curve up, based on magic numbers
	   obtained by trial-and-error.

	   Above the second incline we have another plateau because
	   by then you're moving so fast that extra acceleration doesn't
	   help.

	  Note:
	  * The minimum threshold is a result of trial-and-error and
	    has no other special meaning.
	  * 0.3 is chosen simply because it is above the Nyquist frequency
	    for subpixel motion within a pixel.
	*/

	if (speed_in < 7.0) {
		factor = min(baseline, 0.1 * speed_in + 0.3);
		/* up to the threshold, we keep factor 1, i.e. 1:1 movement */
	} else if (speed_in < threshold) {
		factor = baseline;
	} else {

		/* Acceleration function above the threshold is a curve up
		   to four times the threshold, because why not.

		   Don't assume anything about the specific numbers though, this was
		   all just trial and error by tweaking numbers here and there, then
		   the formula was optimized doing basic maths.

		   You could replace this with some other random formula that gives
		   the same numbers and it would be just as correct.

		 */
		const double upper_threshold = threshold * 4.0;
		speed_in = min(speed_in, upper_threshold);

		factor = 0.0025 * (speed_in / threshold) * (speed_in - threshold) +
			 baseline;
	}

	factor *= accel_filter->speed_factor;
	return factor * TP_MAGIC_SLOWDOWN;
}
#else

#define FACTOR_POINTS 19

#define ACCEL_MULT 1.0f
/** factor at speed (gain) */
static const double apple_factor[FACTOR_POINTS] =
{
	1.48837209302326 * ACCEL_MULT,
	1.53488372093023 * ACCEL_MULT,
	2.04651162790698 * ACCEL_MULT,
	2.6046511627907  * ACCEL_MULT,
	3.34883720930233 * ACCEL_MULT,
	4.7906976744186  * ACCEL_MULT,
	6.37209302325581 * ACCEL_MULT,
	7.34883720930233 * ACCEL_MULT,
	8.37209302325582 * ACCEL_MULT,
	9.11627906976744 * ACCEL_MULT,
	9.72093023255814 * ACCEL_MULT,
	10.093023255814  * ACCEL_MULT,
	10.2790697674419 * ACCEL_MULT,
	10.093023255814  * ACCEL_MULT,
	9.72093023255814 * ACCEL_MULT,
	9.30232558139535 * ACCEL_MULT,
	8.7906976744186  * ACCEL_MULT,
	7.95348837209302 * ACCEL_MULT,
	7.3953488372093  * ACCEL_MULT,
};

//speed mult goodval 0.7
//accel mult goodval 1.0

#define SPEED_MULT 0.7f
/** sppeds in mm/s */
static const double apple_speeds[FACTOR_POINTS] =
{
	0.0 * SPEED_MULT,
	23.0547550432277 * SPEED_MULT,
	47.5504322766571 * SPEED_MULT,
	70.6051873198847 * SPEED_MULT,
	92.2190201729107 * SPEED_MULT,
	141.210374639769 * SPEED_MULT,
	195.965417867435 * SPEED_MULT,
	236.311239193084 * SPEED_MULT,
	280.979827089337 * SPEED_MULT,
	328.530259365994 * SPEED_MULT,
	383.28530259366 * SPEED_MULT,
	456.772334293948 * SPEED_MULT,
	508.64553314121 * SPEED_MULT,
	618.155619596542 * SPEED_MULT,
	697.406340057637 * SPEED_MULT,
	775.21613832853 * SPEED_MULT,
	842.939481268012 * SPEED_MULT,
	938.040345821326 * SPEED_MULT,
	1000.0 * SPEED_MULT,
};

static double find_factor(double speed_in)
{
    int skipped = 0;
    int index = 0;
    int max = FACTOR_POINTS-1;
    int min = 0;

    index = FACTOR_POINTS/2;

    /* find intersection */
    while(1) {
        if (speed_in > apple_speeds[index]) {
            min = index;
        } else {
            max = index;
        }

        index = (max + min)/2;

        if((max - min) > 1) {
            skipped++;
        } else {
            break;
        }
    }

#if 0
#define COLOR_RED   "\x1b[31m"
#define COLOR_GREEN "\x1b[32m"
#define COLOR_RESET "\x1b[0m"
	if ((index + 1) >= 12 ) {
		printf(COLOR_RED "decelerate idx[%d]\n" COLOR_RESET, index);
    }
#endif
    double y2 = apple_factor[index+1];
    double y1 = apple_factor[index];
    double x2 = apple_speeds[index+1];
    double x1 = apple_speeds[index];
    double k,b;

    k = (y2-y1)/(x2-x1);
    b = (y2 - k*x2);

    return k*speed_in+b;
}

double
touchpad_accel_profile_linear(struct motion_filter *filter,
			      void *data,
			      double speed_in, /* in device units/µs */
			      uint64_t time)
{
	struct touchpad_accelerator *accel_filter =
		(struct touchpad_accelerator *)filter;
	const double threshold = accel_filter->threshold; /* mm/s */

	const double baseline = apple_factor[0];

	double factor; /* unitless */

	/* Convert to mm/s because that's something one can understand */
	speed_in = v_us2s(speed_in) * 25.4/accel_filter->dpi;

	if (speed_in < 20.0) {
		factor = min(baseline, 0.1 * speed_in);
		// factor = speed_in;
	/* up to the threshold, we keep factor 1, i.e. 1:1 movement */

	} else {
		factor = find_factor(speed_in);
	}

	/* adjust speed regulator to positive values from -1<spd<1 to 0<spd<2 */
	factor *= (accel_filter->speed_factor);

	/* custom magic slowdown (aka TP_MAGIC_SLOWDOWN) */
	return factor * 0.10;
}
#endif


static const struct motion_filter_interface accelerator_interface_touchpad = {
	.type = LIBINPUT_CONFIG_ACCEL_PROFILE_ADAPTIVE,
	.filter = accelerator_filter_touchpad,
	.filter_constant = touchpad_constant_filter,
	.filter_scroll = touchpad_constant_filter,
	.restart = touchpad_accelerator_restart,
	.destroy = touchpad_accelerator_destroy,
	.set_speed = touchpad_accelerator_set_speed,
};

struct motion_filter *
create_pointer_accelerator_filter_touchpad(int dpi,
					   uint64_t event_delta_smooth_threshold,
					   uint64_t event_delta_smooth_value,
					   bool use_velocity_averaging)
{
	struct touchpad_accelerator *filter;

	filter = zalloc(sizeof *filter);
	filter->last_velocity = 0.0;

	trackers_init(&filter->trackers, use_velocity_averaging ? 16 : 2);

	filter->threshold = 130;
	filter->dpi = dpi;

	filter->base.interface = &accelerator_interface_touchpad;
	filter->profile = touchpad_accel_profile_linear;
	filter->trackers.smoothener =
		pointer_delta_smoothener_create(event_delta_smooth_threshold,
						event_delta_smooth_value);

	return &filter->base;
}
