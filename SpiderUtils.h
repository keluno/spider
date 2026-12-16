/**
 * @file   SpiderUtils.h
 * @brief  Small helpers shared across Spider robot modules
 *
 * Header-only (inline), so there is no SpiderUtils.cpp to add to the Makefile.
 * Sections: general math, angles, timing.
 * (Sonar ranging is done by the FPGA: see Sonar.h.)
 */

#ifndef SPIDERUTILS_H_
#define SPIDERUTILS_H_

#include <math.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>

/* ======================= General math ======================= */

// Limit v to the range [lo, hi]
inline float clampf(float v, float lo, float hi) {
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

inline int clampi(int v, int lo, int hi) {
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

// -1, 0 or +1
inline float signf(float v) {
	return (v > 0.0f) ? 1.0f : (v < 0.0f) ? -1.0f : 0.0f;
}

// Linear interpolation: t = 0 -> a, t = 1 -> b
inline float lerpf(float a, float b, float t) {
	return a + (b - a) * t;
}

// Re-scale v from [inLo, inHi] to [outLo, outHi].
// Not clamped; wrap in clampf if the input can overshoot.
inline float mapRange(float v, float inLo, float inHi, float outLo, float outHi) {
	if (inHi == inLo) return outLo;		// avoid divide by zero
	return outLo + (v - inLo) * (outHi - outLo) / (inHi - inLo);
}

// Move `current` toward `target` by at most `maxStep` (smooth speed/angle ramps)
inline float approachf(float current, float target, float maxStep) {
	float d = target - current;
	if (fabsf(d) <= maxStep) return target;
	return current + signf(d) * maxStep;
}

/* ======================= Angles ======================= */

const float PI_F = 3.14159265358979f;

inline float degToRad(float deg) { return deg * (PI_F / 180.0f); }
inline float radToDeg(float rad) { return rad * (180.0f / PI_F); }

// Wrap any angle into [0, 360)
inline float wrap360(float deg) {
	float a = fmodf(deg, 360.0f);
	return (a < 0.0f) ? a + 360.0f : a;
}

// Wrap any angle into (-180, 180]
inline float wrap180(float deg) {
	float a = wrap360(deg);
	return (a > 180.0f) ? a - 360.0f : a;
}

/* ======================= Timing ======================= */

// Monotonic time since an arbitrary start; immune to wall-clock changes
inline uint64_t nowMicros(void) {
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

inline uint64_t nowMillis(void) {
	return nowMicros() / 1000ULL;
}

inline void sleepMs(unsigned int ms) {
	usleep((useconds_t)ms * 1000);
}

// True once `timeoutUs` has passed since `startUs` (from nowMicros)
inline bool timedOut(uint64_t startUs, uint64_t timeoutUs) {
	return (nowMicros() - startUs) >= timeoutUs;
}

#endif /* SPIDERUTILS_H_ */
