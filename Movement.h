/**
 * @file   Movement.h
 * @brief  Whole-body movement for the Terasic Spider robot
 *
 * Owns all six SpiderLeg objects and drives them with a tripod gait.
 * Provides the motion primitives the control loop needs:
 *   - Step(x, y): one gait cycle steered by joystick x/y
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
const float HIP_STRIDE_MAX = 12.5f;	// straight-line stride (joystick y = +/-1): 25 deg sweep
const float TURN_STRIDE_MAX = 20.0f;	// differential stride for turning (joystick x = +/-1)

// Per-position stride multiplier. Middle legs sit perpendicular to the body, where a
// degree of hip turn moves the foot furthest fore/aft, so they get a shorter stride.
const float STRIDE_SCALE_FRONT  = 1.0f;
const float STRIDE_SCALE_MIDDLE = 0.7f;
const float STRIDE_SCALE_BACK   = 1.0f;
inline float strideScale(int leg) {
	const float scale[3] = { STRIDE_SCALE_FRONT, STRIDE_SCALE_MIDDLE, STRIDE_SCALE_BACK };
	return scale[leg % 3];	// leg % 3: 0 front, 1 middle, 2 back
}

/* ---------- Joystick input ---------- */

const float JOYSTICK_MIN      = -1.0f;	// Step() expects x, y normalised to [-1, 1]
const float JOYSTICK_MAX      =  1.0f;
const float JOYSTICK_DEADZONE =  0.15f;	// |value| below this is treated as 0

/* ---------- Rotation ---------- */

// Body heading change from one full TurnLeft/TurnRight cycle at TURN_STRIDE_MAX.
// PLACEHOLDER: measure on the robot (turn N cycles, measure heading, divide).
const float DEG_PER_TURN_STEP = 15.0f;
const float ROTATE_TOLERANCE  = 5.0f;	// matches rotate_to's 5-degree window

/* ---------- Initialization / stand-up ---------- */

// Init pose: hips already at stance, knee and ankle in the gait's swing (foot lifted)
// pose, so every angle used here has already been run on the robot by the walk.
const float INIT_KNEE  = STANCE_KNEE  + LIFT_KNEE;
const float INIT_ANKLE = STANCE_ANKLE + LIFT_ANKLE;

const unsigned int INIT_ENABLE_GAP_MS = 200;	// pause after enabling each joint
const int   STANDUP_SPEED    = 30;		// 0-100, slower than MOVE_SPEED_DEFAULT
const float STANDUP_STEP_DEG = 5.0f;	// largest per-joint change per stand-up increment

/* ---------- Timing ---------- */

const useconds_t MOVE_POLL_US = 1000;	// 1 ms between IsReady checks
const uint64_t   MOVE_READY_TIMEOUT_US = 5000000;	// 5 s: give up waiting for all joints

/*
*	Class Movement
*/
class Movement {
private:
	SpiderLeg *m_legs[LEG_NUM];
	int m_speed;
	bool m_initialized;		// true once Init() has enabled every servo

	void moveTripodHips(const LEG_ID group[TRIPOD_SIZE], const float hip[LEG_NUM]);
	void liftTripod(const LEG_ID group[TRIPOD_SIZE]);
	void lowerTripod(const LEG_ID group[TRIPOD_SIZE]);
	void tripodCycle(const float stride[LEG_NUM]);
	bool rampTo(const float target[LEG_NUM][SpiderLeg::JOINT_NUM]);

public:
	Movement(MMap *mmio);
	~Movement();

	// Setup / pose
	bool Init(void);					// enable all 18 servos, one at a time, at the init pose
	bool Standup(void);					// ramp from the init pose to the stance pose
	void Stand(void);					// all legs to the stance pose
	void SetSpeed(int speed);			// 0-100, applied to all 18 joints
	int  GetSpeed(void);
	bool WaitUntilReady(void);			// block until every joint is idle; false on timeout
	bool IsReady(void);

	// Motion primitives (each is one full tripod cycle, blocking)
	void Step(float x, float y);		// joystick: y = forward/back, x = turn right/left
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
