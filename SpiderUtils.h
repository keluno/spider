/**
 * @file   SpiderUtils.h
 * @brief  Small helpers shared across Spider robot modules
 *
 * Header-only (inline), so there is no SpiderUtils.cpp to add to the Makefile.
 * Sections: general math, angles, timing, HC-SR04 ranging, scan analysis.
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

/* ======================= HC-SR04 ranging ======================= */

const float SPEED_OF_SOUND_CM_PER_US = 0.0343f;	// 343 m/s at ~20 C
const float HCSR04_MIN_CM            = 2.0f;	// datasheet range
const float HCSR04_MAX_CM            = 400.0f;
const unsigned int HCSR04_TRIG_US    = 10;		// trigger pulse width
const uint64_t HCSR04_ECHO_TIMEOUT_US = 25000;	// > round trip at max range (~23.3 ms)
const float HCSR04_NO_ECHO           = -1.0f;	// returned when out of range / timed out

// Echo high time (us) -> distance (cm). Sound goes out and back, so halve it.
inline float echoToCm(uint64_t echoUs) {
	float cm = (float)echoUs * SPEED_OF_SOUND_CM_PER_US / 2.0f;
	if (cm < HCSR04_MIN_CM || cm > HCSR04_MAX_CM) return HCSR04_NO_ECHO;
	return cm;
}

// Exponential moving average for noisy readings; alpha in (0, 1], higher = less smoothing.
// Skips invalid samples so one dropped echo doesn't drag the average to -1.
inline float smoothReading(float previous, float sample, float alpha) {
	if (sample < 0.0f) return previous;
	if (previous < 0.0f) return sample;
	return lerpf(previous, sample, alpha);
}

/* ======================= Scan analysis ======================= */

// For the 360-degree scan: find the `window` adjacent readings with the highest average
// and return the index of the window's centre. Wraps around (index n-1 is next to 0).
// Ties keep the lowest centre index. Invalid readings (< 0) count as 0 cm.
// window should be odd (3 in the control loop) so there is a single centre.
inline int bestWindowCenter(const float *vals, int n, int window) {
	if (n <= 0 || window <= 0 || window > n) return -1;
	int half = window / 2;
	int bestCenter = -1;
	float bestSum = 0.0f;
	for (int c = 0; c < n; c++) {
		float sum = 0.0f;
		for (int k = -half; k <= half; k++) {
			float v = vals[((c + k) % n + n) % n];
			sum += (v > 0.0f) ? v : 0.0f;
		}
		if (bestCenter < 0 || sum > bestSum) {		// strict > keeps the lowest index on ties
			bestSum = sum;
			bestCenter = c;
		}
	}
	return bestCenter;
}

// Closed-loop turn check without a gyro: how many slots did the body turn between
// two scans taken from the same spot? A clockwise body turn of k slots shows up as
// after[i] == before[i + k]. Returns k in (-n/2, n/2], positive = clockwise.
// Compares only slots valid in both scans (mean absolute difference, cm); ties keep
// the smallest |k|. *meanErrCm (optional) gets the best match's error, or -1 if no
// shift had at least n/2 valid pairs (scan too empty to trust: fall back to open-loop).
inline int scanShift(const float *before, const float *after, int n, float *meanErrCm) {
	int bestK = 0;
	float bestErr = -1.0f;
	for (int step = 0; step < n; step++) {
		// try 0, +1, -1, +2, -2, ... so ties keep the smallest turn
		int k = (step % 2) ? (step + 1) / 2 : -(step / 2);
		if (k <= -(n + 1) / 2 || k > n / 2) continue;
		float sum = 0.0f;
		int pairs = 0;
		for (int i = 0; i < n; i++) {
			float a = after[i];
			float b = before[((i + k) % n + n) % n];
			if (a < 0.0f || b < 0.0f) continue;
			sum += fabsf(a - b);
			pairs++;
		}
		if (pairs < n / 2) continue;
		float err = sum / (float)pairs;
		if (bestErr < 0.0f || err < bestErr) {
			bestErr = err;
			bestK = k;
		}
	}
	if (meanErrCm) *meanErrCm = bestErr;
	return bestK;
}

// Scan slot index -> heading offset in degrees, wrapped to (-180, 180]
inline float scanIndexToDegrees(int index, float degreesPerSlot) {
	return wrap180((float)index * degreesPerSlot);
}

#endif /* SPIDERUTILS_H_ */
