/**
 * @file   Sonar.h
 * @brief  One HC-SR04 sonar, measured by the FPGA sonar circuit (Spider Sonar lab v1.1)
 *
 * The FPGA circuit triggers the sonar every 100 ms by itself (trig_counter modulus
 * 5,000,000 at 50 MHz) and writes the range in cm (echo cycles / 2915) to a
 * 32-bit output PIO. C++ only reads that register; there is no trigger to send.
 *
 * The Lab 3 circuit has no output latch: the trigger clears echo_counter, and the
 * divider output follows the counter while echo is high. So the register reads 0
 * during the 1 ms trigger and a too-short range while an echo is still returning.
 * ReadCm() therefore samples across one full 100 ms period and keeps the largest
 * valid value, which is the finished measurement. ReadRaw() is the bare register.
 */

#ifndef SONAR_H_
#define SONAR_H_

#include "MMap.h"

/* ---------- FPGA PIO addresses (Platform Designer, offsets from the LW bridge) ---------- */

const unsigned int SONAR_FRONT_PIO_BASE = 0x180;	// pio_range (lab handout)
const unsigned int SONAR_BACK_PIO_BASE  = 0x1A0;	// pio_range_back (Platform Designer, owner-confirmed)

/* ---------- Range limits ---------- */

const float SONAR_MIN_CM     = 2.0f;	// HC-SR04 datasheet; below this (incl. 0 before the first echo) is invalid
const float SONAR_MAX_CM     = 400.0f;	// datasheet max. No echo reads ~650 cm, so anything above clamps here
const float SONAR_NO_READING = -1.0f;

// One FPGA measurement every 100 ms. A reading can be up to one period old, and the
// measurement in flight may have started before the sensor moved: wait 2 periods + margin.
const unsigned int SONAR_PERIOD_MS = 100;
const unsigned int SONAR_SETTLE_MS = 2 * SONAR_PERIOD_MS + 50;

// ReadCm(): SONAR_SAMPLES reads, SONAR_SAMPLE_GAP_MS apart, span one full period
const int          SONAR_SAMPLES       = 5;
const unsigned int SONAR_SAMPLE_GAP_MS = SONAR_PERIOD_MS / (SONAR_SAMPLES - 1);

/*
*	Class Sonar
*/
class Sonar {
private:
	MMap *m_mmio;
	unsigned int m_base;

public:
	Sonar(MMap *mmio, unsigned int pioBase);

	int   ReadRaw(void);	// register value right now (cm, unclamped, may be mid-echo)
	float ReadCm(void);		// finished measurement, ~100 ms; SONAR_NO_READING if none, clamped to SONAR_MAX_CM
};

#endif /* SONAR_H_ */
