/**
 * @file   Stepper.cpp
 * @brief  28BYJ-48 + ULN2003 half-step driver over a 4-bit FPGA PIO
 */

#include <math.h>
#include "Stepper.h"

// Half-step coil pattern, bit 0 = IN1 ... bit 3 = IN4
static const int HALF_STEP_SEQ[8] = {
	0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9
};

Stepper::Stepper(MMap *mmio, unsigned int pioBase) {
	m_mmio = mmio;
	m_base = pioBase;
	m_position = 0;
	m_phase = 0;
	Release();
}

Stepper::~Stepper() {
	GoHome();
	Release();
}

void Stepper::halfStep(int dir) {
	m_phase = (m_phase + dir * STEPPER_DIRECTION + 8) % 8;
	m_mmio->RegisterWrite(m_base, HALF_STEP_SEQ[m_phase]);
	m_position += dir;
	usleep(STEPPER_STEP_US);
}

void Stepper::MoveSteps(int halfSteps) {
	int dir = (halfSteps >= 0) ? 1 : -1;
	for (int i = 0; i < halfSteps * dir; i++) {
		halfStep(dir);
	}
}

// Absolute target, rounded once, so 15-degree slots never pile up rounding error
void Stepper::MoveToDegrees(float degrees) {
	int target = (int)lroundf(degrees * STEPPER_HALF_STEPS_PER_REV / 360.0f);
	MoveSteps(target - m_position);
}

void Stepper::GoHome(void) {
	MoveSteps(-m_position);
}

float Stepper::GetDegrees(void) {
	return (float)m_position * 360.0f / STEPPER_HALF_STEPS_PER_REV;
}

void Stepper::Release(void) {
	m_mmio->RegisterWrite(m_base, 0);
}
