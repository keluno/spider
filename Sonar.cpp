/**
 * @file   Sonar.cpp
 * @brief  One HC-SR04 sonar read from its FPGA range PIO
 */

#include "Sonar.h"

Sonar::Sonar(MMap *mmio, unsigned int pioBase) {
	m_mmio = mmio;
	m_base = pioBase;
}

int Sonar::ReadRaw(void) {
	return m_mmio->RegisterRead(m_base);
}

float Sonar::ReadCm(void) {
	float cm = (float)(unsigned int)ReadRaw();
	if (cm < SONAR_MIN_CM) return SONAR_NO_READING;
	if (cm > SONAR_MAX_CM) return SONAR_MAX_CM;	// no echo = nothing in range = open space
	return cm;
}
