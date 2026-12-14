/**
 * @file   Sonar.cpp
 * @brief  One HC-SR04 sonar read from its FPGA range PIO
 */

#include "Sonar.h"
#include "SpiderUtils.h"

Sonar::Sonar(MMap *mmio, unsigned int pioBase) {
	m_mmio = mmio;
	m_base = pioBase;
}

int Sonar::ReadRaw(void) {
	return m_mmio->RegisterRead(m_base);
}

// The register only ever under-reads (0 during trigger, partial count mid-echo),
// so the largest value seen over one full period is the finished measurement.
float Sonar::ReadCm(void) {
	unsigned int best = 0;
	for (int i = 0; i < SONAR_SAMPLES; i++) {
		if (i > 0) sleepMs(SONAR_SAMPLE_GAP_MS);
		unsigned int raw = (unsigned int)ReadRaw();
		if (raw > best) best = raw;
	}
	float cm = (float)best;
	if (cm < SONAR_MIN_CM) return SONAR_NO_READING;
	if (cm > SONAR_MAX_CM) return SONAR_MAX_CM;	// no echo = nothing in range = open space
	return cm;
}
