/**
 * @file   Movement.cpp
 * @brief  Whole-body movement for the Terasic Spider robot
 *
 * Implements a tripod gait over all six legs. One "step" is a full cycle:
 *   1. lift tripod A, swing A forward while B pushes back, lower A
 *   2. lift tripod B, swing B forward while A pushes back, lower B
 * Per-leg stride sizes let the same cycle walk straight, turn, or both.
 */

#include <math.h>
#include "Movement.h"
#include "SpiderUtils.h"

/* ---------- construction ---------- */

Movement::Movement(MMap *mmio) {
	for (int i = 0; i < LEG_NUM; i++) {
		int hipID = i * JOINTS_PER_LEG;
		m_legs[i] = new SpiderLeg(mmio, hipID, hipID + 1, hipID + 2);
	}
	m_speed = MOVE_SPEED_DEFAULT;
	SetSpeed(m_speed);
}

Movement::~Movement() {
	for (int i = 0; i < LEG_NUM; i++) {
		delete m_legs[i];
	}
}

/* ---------- setup / pose ---------- */

void Movement::SetSpeed(int speed) {
	m_speed = speed;
	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			m_legs[i]->SetSpeed((SpiderLeg::JOINT_ID)j, speed);
		}
	}
}

int Movement::GetSpeed(void) {
	return m_speed;
}

bool Movement::IsReady(void) {
	for (int i = 0; i < LEG_NUM; i++) {
		if (!m_legs[i]->IsReady()) return false;
	}
	return true;
}

void Movement::WaitUntilReady(void) {
	while (!IsReady()) {
		usleep(MOVE_POLL_US);
	}
}

void Movement::Stand(void) {
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i]->MoveJoint(SpiderLeg::Hip,   stanceHip(i));
		m_legs[i]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
	}
	WaitUntilReady();
}

SpiderLeg *Movement::GetLeg(LEG_ID leg) {
	return (leg >= 0 && leg < LEG_NUM) ? m_legs[leg] : 0;
}

/* ---------- tripod building blocks ---------- */

void Movement::liftTripod(const LEG_ID group[TRIPOD_SIZE]) {
	for (int i = 0; i < TRIPOD_SIZE; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE  + LIFT_KNEE);
		m_legs[group[i]]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE + LIFT_ANKLE);
	}
	WaitUntilReady();
}

void Movement::lowerTripod(const LEG_ID group[TRIPOD_SIZE]) {
	for (int i = 0; i < TRIPOD_SIZE; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE);
		m_legs[group[i]]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
	}
	WaitUntilReady();
}

// Set the hip of every leg in `group` to the absolute angle hip[leg]
void Movement::moveTripodHips(const LEG_ID group[TRIPOD_SIZE], const float hip[LEG_NUM]) {
	for (int i = 0; i < TRIPOD_SIZE; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Hip, hip[group[i]]);
	}
}

// One full gait cycle. stride[leg] > 0 pushes that side of the body forward.
void Movement::tripodCycle(const float stride[LEG_NUM]) {
	float fwd[LEG_NUM], back[LEG_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		fwd[i]  = stanceHip(i) + stride[i];
		back[i] = stanceHip(i) - stride[i];
	}

	// Phase 1: A swings, B is planted and pushes
	liftTripod(TRIPOD_A);
	moveTripodHips(TRIPOD_A, fwd);
	moveTripodHips(TRIPOD_B, back);
	WaitUntilReady();
	lowerTripod(TRIPOD_A);

	// Phase 2: B swings, A is planted and pushes
	liftTripod(TRIPOD_B);
	moveTripodHips(TRIPOD_B, fwd);
	moveTripodHips(TRIPOD_A, back);
	WaitUntilReady();
	lowerTripod(TRIPOD_B);
}

/* ---------- motion primitives ---------- */

void Movement::Step(float x, float y) {
	x = applyDeadzone(clampf(x, JOYSTICK_MIN, JOYSTICK_MAX), JOYSTICK_DEADZONE);
	y = applyDeadzone(clampf(y, JOYSTICK_MIN, JOYSTICK_MAX), JOYSTICK_DEADZONE);

	if (x == 0.0f && y == 0.0f) {
		Stand();
		return;
	}

	// Differential drive: turning right (x > 0) lengthens left strides, shortens right ones
	float stride[LEG_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		float turn = isLeftLeg(i) ? x : -x;
		stride[i] = strideScale(i) * clampf(y * HIP_STRIDE_MAX + turn * TURN_STRIDE_MAX,
		                                    -HIP_STRIDE_MAX, HIP_STRIDE_MAX);
	}
	tripodCycle(stride);
}

void Movement::StepForward(void)  { Step( 0.0f,  1.0f); }
void Movement::StepBackward(void) { Step( 0.0f, -1.0f); }
void Movement::TurnRight(void)    { Step( 1.0f,  0.0f); }
void Movement::TurnLeft(void)     { Step(-1.0f,  0.0f); }

float Movement::Rotate(float degrees) {
	float remaining = fabsf(degrees);
	float dir = (degrees >= 0.0f) ? 1.0f : -1.0f;
	float done = 0.0f;

	// Full turn cycles first
	while (remaining >= DEG_PER_TURN_STEP) {
		Step(dir, 0.0f);
		remaining -= DEG_PER_TURN_STEP;
		done += DEG_PER_TURN_STEP;
	}

	// One scaled partial cycle for the leftover, if it is outside the tolerance
	if (remaining > ROTATE_TOLERANCE) {
		// scale > ROTATE_TOLERANCE / DEG_PER_TURN_STEP, which must stay above JOYSTICK_DEADZONE
		float scale = remaining / DEG_PER_TURN_STEP;
		Step(dir * scale, 0.0f);
		done += remaining;
	}

	Stand();
	return dir * done;
}
