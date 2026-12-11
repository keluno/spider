/**
 * @file   SonarHead.cpp
 * @brief  Two back-to-back sonars on a stepper: range reads and the 360 deg scan
 */

#include "SonarHead.h"
#include "SpiderUtils.h"

SonarHead::SonarHead(MMap *mmio) {
	m_front   = new Sonar(mmio, SONAR_FRONT_PIO_BASE);
	m_back    = new Sonar(mmio, SONAR_BACK_PIO_BASE);
	m_stepper = new Stepper(mmio, STEPPER_PIO_BASE);
}

SonarHead::~SonarHead() {
	delete m_stepper;	// goes home and releases the coils
	delete m_back;
	delete m_front;
}

float SonarHead::ReadFront(void) { return m_front->ReadCm(); }
float SonarHead::ReadBack(void)  { return m_back->ReadCm(); }

Stepper *SonarHead::GetStepper(void) { return m_stepper; }

void SonarHead::Scan(float ranges[SCAN_SLOTS]) {
	const int half = SCAN_SLOTS / 2;	// each sonar covers half the circle
	for (int i = 0; i < half; i++) {
		m_stepper->MoveToDegrees(i * SCAN_SLOT_DEG);
		sleepMs(SONAR_SETTLE_MS);		// let the FPGA finish a measurement at this angle
		ranges[i]        = m_front->ReadCm();
		ranges[half + i] = m_back->ReadCm();
	}
	m_stepper->GoHome();	// sweep back, never past 165 deg, so the wires never wrap
	m_stepper->Release();
}
