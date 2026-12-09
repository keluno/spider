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
#include <iostream>
#include "Movement.h"
#include "SpiderUtils.h"

using namespace std;

/* ---------- construction ---------- */

Movement::Movement(MMap *mmio) {
	for (int i = 0; i < LEG_NUM; i++) {
		int hipID = i * JOINTS_PER_LEG;
		m_legs[i] = new SpiderLeg(mmio, hipID, hipID + 1, hipID + 2);
	}
	m_initialized = false;
	m_speed = MOVE_SPEED_DEFAULT;
	SetSpeed(m_speed);	// only writes the delay register: servos stay disabled until Init()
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

bool Movement::WaitUntilReady(void) {
	uint64_t start = nowMicros();
	while (!IsReady()) {
		if (timedOut(start, MOVE_READY_TIMEOUT_US)) {
			cout << "Movement: joints not ready after timeout" << endl;
			return false;
		}
		usleep(MOVE_POLL_US);
	}
	return true;
}

void Movement::Stand(void) {
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i]->MoveJoint(SpiderLeg::Hip,   stanceHip(i));
		m_legs[i]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
	}
	WaitUntilReady();
}

/* ---------- initialization / stand-up ---------- */

/**
 * Enable all 18 servos while the operator holds the robot. The servos' real
 * positions are unknown until they receive a pulse, so each joint is enabled on
 * its own, with a pause, to keep any jump to one joint at a time. Per leg the knee
 * goes first (folding the leg up, away from its neighbours), then the ankle, then
 * the hip swivels the already-folded leg.
 */
bool Movement::Init(void) {
	const SpiderLeg::JOINT_ID order[SpiderLeg::JOINT_NUM] =
		{ SpiderLeg::Knee, SpiderLeg::Ankle, SpiderLeg::Hip };

	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			float angle = (order[j] == SpiderLeg::Hip)  ? stanceHip(i)
			            : (order[j] == SpiderLeg::Knee) ? INIT_KNEE
			            :                                 INIT_ANKLE;
			m_legs[i]->EnableJoint(order[j], angle);
			sleepMs(INIT_ENABLE_GAP_MS);
		}
	}
	m_initialized = WaitUntilReady();
	return m_initialized;
}

/**
 * Move every joint from its current angle to target[][] in increments of at most
 * STANDUP_STEP_DEG, all joints arriving together. Stops early on a timeout.
 */
bool Movement::rampTo(const float target[LEG_NUM][SpiderLeg::JOINT_NUM]) {
	float start[LEG_NUM][SpiderLeg::JOINT_NUM];
	float largest = 0.0f;
	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			start[i][j] = m_legs[i]->GetfAngle((SpiderLeg::JOINT_ID)j);
			largest = fmaxf(largest, fabsf(target[i][j] - start[i][j]));
		}
	}

	int increments = (int)ceilf(largest / STANDUP_STEP_DEG);
	for (int n = 1; n <= increments; n++) {
		float t = (float)n / (float)increments;
		for (int i = 0; i < LEG_NUM; i++) {
			for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
				m_legs[i]->MoveJoint((SpiderLeg::JOINT_ID)j, lerpf(start[i][j], target[i][j], t));
			}
		}
		if (!WaitUntilReady()) return false;
	}
	return true;
}

/**
 * Stand up from the init pose, with the robot set down on the floor.
 *  1. hips to the stance angle (already there after Init, so normally no motion)
 *  2. knees and ankles together down to the stance, pressing the feet into the
 *     floor and lifting the body in STANDUP_STEP_DEG increments
 * Runs at STANDUP_SPEED, then restores the walking speed.
 */
bool Movement::Standup(void) {
	if (!m_initialized) {
		cout << "Standup: call Init() first" << endl;
		return false;
	}

	int walkSpeed = m_speed;
	SetSpeed(STANDUP_SPEED);

	float target[LEG_NUM][SpiderLeg::JOINT_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		target[i][SpiderLeg::Hip]   = stanceHip(i);
		target[i][SpiderLeg::Knee]  = m_legs[i]->GetfAngle(SpiderLeg::Knee);
		target[i][SpiderLeg::Ankle] = m_legs[i]->GetfAngle(SpiderLeg::Ankle);
	}
	bool ok = rampTo(target);		// 1. hips only

	for (int i = 0; ok && i < LEG_NUM; i++) {
		target[i][SpiderLeg::Knee]  = STANCE_KNEE;
		target[i][SpiderLeg::Ankle] = STANCE_ANKLE;
	}
	if (ok) ok = rampTo(target);	// 2. knees and ankles

	SetSpeed(walkSpeed);
	return ok;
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
