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

/* ---------- stand-up geometry (from the walk branch) ---------- */

static const float DEG = PI_F / 180.0f;

// Foot position relative to the knee shaft, in cm: x outward, z up.
// Knee up is +; ankle 0 points the lower leg 90 degrees down from the upper leg and
// + folds it further under, so the lower leg's angle is knee - 90 - ankle.
static void footPosition(float knee, float ankle, float &x, float &z) {
	float tibia = knee - 90.0f - ankle;
	x = FEMUR_CM * cosf(knee * DEG) + TIBIA_CM * cosf(tibia * DEG);
	z = FEMUR_CM * sinf(knee * DEG) + TIBIA_CM * sinf(tibia * DEG);
}

// Inverse of footPosition(): knee and ankle angles that put the foot at (x, z),
// choosing the knee-up solution (the spider posture)
static void legAngles(float x, float z, float &knee, float &ankle) {
	float d = sqrtf(x * x + z * z);
	float c = clampf((FEMUR_CM * FEMUR_CM + d * d - TIBIA_CM * TIBIA_CM) / (2.0f * FEMUR_CM * d),
	                 -1.0f, 1.0f);		// out of reach: get as close as possible
	float k = atan2f(z, x) + acosf(c);
	float tibia = atan2f(z - FEMUR_CM * sinf(k), x - FEMUR_CM * cosf(k));
	knee  = k / DEG;
	ankle = knee - 90.0f - tibia / DEG;
}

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

/* ---------- initialization / stand-up (from the walk branch) ---------- */

/**
 * Enable all six legs at once with every joint at the extended INIT_* pose (project 4.1:
 * extend the legs horizontally, then bend them to stand). Works from any leg position:
 * the servos cannot report where they are, so each one jumps to its INIT_* angle at its
 * own speed. The operator holds the robot, so the jump carries no load. Every later move
 * starts from this known pose. Hips start at their stance angle so the legs never
 * swivel while carrying weight.
 */
void Movement::Init(void) {
	if (m_initialized) return;
	for (int i = 0; i < LEG_NUM; i++) {
		int hipID = i * JOINTS_PER_LEG;
		m_legs[i] = new SpiderLeg(m_mmio, hipID, hipID + 1, hipID + 2,
		                          stanceHip(i), INIT_KNEE, INIT_ANKLE);
	}
	SetSpeed(m_speed);
	usleep(INIT_SETTLE_US);		// servos are open loop: give them time to physically arrive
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
 * Bend from the extended pose and stand up. The body cannot rise straight into the
 * stance, because a foot cannot touch the floor under its knee while the body is
 * still lying down. So:
 *  Phase 1: in the air, raise the knees (lower legs keep their angle), then fold the
 *           lower legs down over the top until the feet are placed out to the side.
 *  Phase 2: push the body STRAIGHT UP: each increment lowers every foot by
 *           LIFT_STEP_CM at the same distance out, so the feet press down without
 *           sliding on the floor. This ends in a wide stance at the final height.
 *  Phase 3: one tripod at a time, lift the legs, fold them into the stance and set
 *           them down. The other tripod holds the body the whole time.
 */
void Movement::Standup(void) {
	if (!m_initialized) {
		cout << "Standup: call Init() first" << endl;
		return;
	}

	cout << "  Placing feet..." << endl;
	// Phase 1a: raise the knees, keeping the lower legs pointing the same way
	float knee0  = m_legs[0]->GetfAngle(SpiderLeg::Knee);
	float ankle0 = m_legs[0]->GetfAngle(SpiderLeg::Ankle);
	rampAllLegs(PLACE_KNEE, ankle0 + (PLACE_KNEE - knee0));

	// Phase 1b: fold the lower legs down to place the feet
	rampAllLegs(PLACE_KNEE, PLACE_ANKLE);

	cout << "  Pushing body up..." << endl;
	// Phase 2: lower the feet straight down to the stance height, keeping them in place
	float placeX, placeZ, stanceX, stanceZ;
	footPosition(PLACE_KNEE, PLACE_ANKLE, placeX, placeZ);
	footPosition(STANCE_KNEE, STANCE_ANKLE, stanceX, stanceZ);
	int increments = (int)ceilf(fabsf(placeZ - stanceZ) / LIFT_STEP_CM);
	for (int n = 1; n <= increments; n++) {
		float z = lerpf(placeZ, stanceZ, (float)n / (float)increments);
		float knee, ankle;
		legAngles(placeX, z, knee, ankle);
		for (int i = 0; i < LEG_NUM; i++) {
			m_legs[i]->MoveJoint(SpiderLeg::Knee,  knee);
			m_legs[i]->MoveJoint(SpiderLeg::Ankle, ankle);
		}
		WaitUntilReady();
	}

	cout << "  Stepping legs in..." << endl;
	// Phase 3: step each tripod in from the wide stance to the normal stance
	const LEG_ID *tripods[2] = { TRIPOD_A, TRIPOD_B };
	for (int t = 0; t < 2; t++) {
		for (int k = 0; k < TRIPOD_SIZE; k++) m_legs[tripods[t][k]]->MoveJoint(SpiderLeg::Knee, TUCK_KNEE);
		WaitUntilReady();
		for (int k = 0; k < TRIPOD_SIZE; k++) m_legs[tripods[t][k]]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
		WaitUntilReady();
		for (int k = 0; k < TRIPOD_SIZE; k++) m_legs[tripods[t][k]]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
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
