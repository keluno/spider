/**
 * @file   Movement.h
 * @brief  Whole-body movement for the Terasic Spider robot
 *
 * Owns all six SpiderLeg objects and drives them with a tripod gait.
 * Provides the motion primitives the control loop needs:
 *   - Step(turn, forward): one gait cycle steered by turn/forward in [-1, 1]
 *   - StepForward / StepBackward / TurnLeft / TurnRight
 *   - Rotate(degrees): open-loop turn in place
 *
 * Angle convention (same as Main.cpp): positive = forward (hip) / up (knee,
 * ankle) on BOTH sides. Motor::Move negates for the mirrored right legs.
 */

#ifndef MOVEMENT_H_
#define MOVEMENT_H_

#include <unistd.h>
#include "MMap.h"
#include "SpiderLeg.h"

/* ---------- Leg layout ---------- */

// Leg index; hip motor ID = leg * 3 (Table 1: hip, knee, ankle are consecutive)
typedef enum {
	LEG_RF = 0,		// right front
	LEG_RM,			// right middle
	LEG_RB,			// right back
	LEG_LF,			// left front
	LEG_LM,			// left middle
	LEG_LB,			// left back
	LEG_NUM
} LEG_ID;

const int JOINTS_PER_LEG = 3;
const int FIRST_LEFT_LEG = LEG_LF;	// legs 0-2 are right, 3-5 are left

inline bool isLeftLeg(int leg) {
	return leg >= FIRST_LEFT_LEG;
}

// Tripod gait: each group is three legs forming a stable triangle
const int TRIPOD_SIZE = 3;
const LEG_ID TRIPOD_A[TRIPOD_SIZE] = { LEG_RF, LEG_LM, LEG_RB };
const LEG_ID TRIPOD_B[TRIPOD_SIZE] = { LEG_LF, LEG_RM, LEG_LB };

/* ---------- Gait tuning (degrees unless noted) ---------- */

const int   MOVE_SPEED_DEFAULT = 60;	// abstract speed 0-100 passed to SetSpeed

// Standing pose: angles each joint holds while the foot is on the ground
// Hip stance depends on leg position: front -SPLAY, middle 0, back +SPLAY
const float STANCE_HIP_OFFSET = 30.0f;
inline float stanceHip(int leg) {
	return STANCE_HIP_OFFSET * (float)(leg % 3 - 1);	// leg % 3: 0 front, 1 middle, 2 back
}
const float STANCE_KNEE  = 30.0f;
const float STANCE_ANKLE = 0.0f;

// Swing pose: added to the stance knee/ankle to lift the foot
const float LIFT_KNEE  = 25.0f;
const float LIFT_ANKLE = 20.0f;

// Maximum hip offset either side of stanceHip(leg). A leg swings from -stride to
// +stride, so the hip sweeps 2x this value every phase after the first.
const float HIP_STRIDE_MAX = 12.5f;	// straight-line stride (forward = +/-1): 25 deg sweep
const float TURN_STRIDE_MAX = 20.0f;	// differential stride for turning (turn = +/-1)

// Per-position stride multiplier. Middle legs sit perpendicular to the body, where a
// degree of hip turn moves the foot furthest fore/aft, so they get a shorter stride.
const float STRIDE_SCALE_FRONT  = 1.0f;
const float STRIDE_SCALE_MIDDLE = 0.7f;
const float STRIDE_SCALE_BACK   = 1.0f;
inline float strideScale(int leg) {
	const float scale[3] = { STRIDE_SCALE_FRONT, STRIDE_SCALE_MIDDLE, STRIDE_SCALE_BACK };
	return scale[leg % 3];	// leg % 3: 0 front, 1 middle, 2 back
}

/* ---------- Steering input ---------- */

const float STEER_MIN = -1.0f;	// Step() clamps turn and forward to [-1, 1]
const float STEER_MAX =  1.0f;

/* ---------- Rotation ---------- */

// Body heading change from one full TurnLeft/TurnRight cycle at TURN_STRIDE_MAX.
// There is no gyro, so turning is open-loop: Rotate() counts cycles of this size.
// PLACEHOLDER: measure on the robot (turn N cycles, measure the angle, divide).
const float DEG_PER_TURN_STEP = 15.0f;
const float ROTATE_TOLERANCE  = 5.0f;	// leftover below this is not worth a partial cycle

/* ---------- Timing ---------- */

const useconds_t MOVE_POLL_US = 1000;	// 1 ms between IsReady checks

/*
*	Class Movement
*/
class Movement {
private:
	SpiderLeg *m_legs[LEG_NUM];
	int m_speed;

	void moveTripodHips(const LEG_ID group[TRIPOD_SIZE], const float hip[LEG_NUM]);
	void liftTripod(const LEG_ID group[TRIPOD_SIZE]);
	void lowerTripod(const LEG_ID group[TRIPOD_SIZE]);
	void tripodCycle(const float stride[LEG_NUM]);

public:
	Movement(MMap *mmio);
	~Movement();

	// Setup / pose
	void Stand(void);					// all legs to the stance pose
	void SetSpeed(int speed);			// 0-100, applied to all 18 joints
	int  GetSpeed(void);
	void WaitUntilReady(void);			// block until every joint is idle
	bool IsReady(void);

	// Motion primitives (each is one full tripod cycle, blocking)
	void Step(float turn, float forward);	// forward > 0 = ahead, turn > 0 = right
	void StepForward(void);
	void StepBackward(void);
	void TurnLeft(void);
	void TurnRight(void);

	// Open-loop turn in place; positive = clockwise (right). Returns degrees actually commanded.
	float Rotate(float degrees);

	// Direct access for single-leg tests
	SpiderLeg *GetLeg(LEG_ID leg);
};

#endif /* MOVEMENT_H_ */
