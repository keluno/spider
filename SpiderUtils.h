/**
 * @file   SpiderUtils.h
 * @brief  Small math helpers shared across Spider robot modules
 *
 * Header-only (inline), so there is no SpiderUtils.cpp to add to the Makefile.
 */

#ifndef SPIDERUTILS_H_
#define SPIDERUTILS_H_

#include <math.h>

// Limit v to the range [lo, hi]
inline float clampf(float v, float lo, float hi) {
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

// Treat |v| < deadzone as 0 (e.g. joystick drift around centre)
inline float applyDeadzone(float v, float deadzone) {
	return (fabsf(v) < deadzone) ? 0.0f : v;
}

#endif /* SPIDERUTILS_H_ */
