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

// Touches no hardware: creating a Motor enables its PWM, so the legs are created in Init()
Movement::Movement(MMap *mmio) {
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i] = 0;
	}
	m_mmio = mmio;
	m_initialized = false;
	m_speed = MOVE_SPEED_DEFAULT;
}

Movement::~Movement() {
	for (int i = 0; i < LEG_NUM; i++) {
		delete m_legs[i];	// Motor destructor disables the PWM
	}
}

/* ---------- setup / pose ---------- */

void Movement::SetSpeed(int speed) {
	m_speed = speed;
	for (int i = 0; i < LEG_NUM; i++) {
		if (!m_legs[i]) continue;		// applied in Init() instead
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
		if (m_legs[i] && !m_legs[i]->IsReady()) return false;
	}
	return true;
}

// Each motor waits with its own timeout (Motor::WaitReady); one that never reports
// ready prints a warning naming it and is no longer waited on
void Movement::WaitUntilReady(void) {
	for (int i = 0; i < LEG_NUM; i++) {
		if (m_legs[i]) m_legs[i]->WaitReady();
	}
}

void Movement::Stand(void) {
	if (!m_initialized) return;
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i]->MoveJoint(SpiderLeg::Hip,   stanceHip(i));
		m_legs[i]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
	}
	WaitUntilReady();
}

/* ---------- initialization / stand-up ---------- */

/**
 * Bring every joint to the extended INIT_* pose (project 4.1: extend the legs
 * horizontally, then bend them to stand). The servos cannot report where they are, so
 * each one jumps to its INIT_* angle at its own top speed when its PWM turns on.
 * Gentle enable, as in the 2024 reference code: the legs are created with every output
 * OFF, then switched on one joint at a time (hip, knee, ankle, leg by leg); each one
 * reports ready and gets JOINT_ENABLE_SETTLE_US more before the next starts. Only one servo jumps at once, which
 * keeps the current draw low. Hips start at their stance angle so the legs never swivel
 * while carrying weight. Every later move starts from this known pose.
 */
void Movement::Init(void) {
	if (m_initialized) return;
	for (int i = 0; i < LEG_NUM; i++) {
		int hipID = i * JOINTS_PER_LEG;
		m_legs[i] = new SpiderLeg(m_mmio, hipID, hipID + 1, hipID + 2,
		                          stanceHip(i), INIT_KNEE, INIT_ANKLE);
	}
	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			m_legs[i]->EnableJoint((SpiderLeg::JOINT_ID)j);
			usleep(JOINT_ENABLE_SETTLE_US);
		}
	}
	SetSpeed(m_speed);
	WaitUntilReady();
	m_initialized = true;
}

/**
 * Move every joint from where it is now to target[][], all arriving at the same
 * time, in increments of at most STANDUP_STEP_DEG degrees.
 */
void Movement::rampTo(const float target[LEG_NUM][SpiderLeg::JOINT_NUM]) {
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
		WaitUntilReady();
	}
}

// Ramp every leg's knee and ankle to the same angles, hips at stance
void Movement::rampAllLegs(float knee, float ankle) {
	float target[LEG_NUM][SpiderLeg::JOINT_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		target[i][SpiderLeg::Hip]   = stanceHip(i);
		target[i][SpiderLeg::Knee]  = knee;
		target[i][SpiderLeg::Ankle] = ankle;
	}
	rampTo(target);
}

/**
 * Stand up from the flat init pose, with the robot resting on its belly. Two ramps,
 * every leg together, in STANDUP_STEP_DEG increments (hips stay at stance throughout):
 *  1. knees up to STANCE_KNEE. The lower legs still point outward, so the feet stay
 *     off the floor and nothing carries weight.
 *  2. ankles fold down to STANCE_ANKLE. The feet swing down onto the floor and push
 *     the body up into the stance.
 */
void Movement::Standup(void) {
	if (!m_initialized) {
		cout << "Standup: call Init() first" << endl;
		return;
	}

	cout << "  Raising knees..." << endl;
	rampAllLegs(STANCE_KNEE, m_legs[0]->GetfAngle(SpiderLeg::Ankle));

	cout << "  Folding ankles down..." << endl;
	rampAllLegs(STANCE_KNEE, STANCE_ANKLE);
}

/**
 * Project 4.1: after standing, lift each leg and set it back down, one at a time.
 * Uses the gait's swing pose, so the other five legs hold the body the whole time.
 */
void Movement::TestLegs(void) {
	if (!m_initialized) return;
	static const char *LEG_NAME[LEG_NUM] = {
		"right front", "right middle", "right back", "left front", "left middle", "left back"
	};
	for (int i = 0; i < LEG_NUM; i++) {
		cout << "  testing " << LEG_NAME[i] << endl;
		m_legs[i]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE  + LIFT_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE + LIFT_ANKLE);
		WaitUntilReady();
		m_legs[i]->MoveJoint(SpiderLeg::Knee,  STANCE_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
		WaitUntilReady();
	}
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

	if (!m_initialized) return;		// no legs until Init()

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
