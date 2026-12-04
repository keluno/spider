/**
 * @file   Spider.cpp
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   12/04/2026
 * @brief  Whole-body control of the Terasic Spider: 6 legs, tripod gait
 *
 * Implements the Spider class. Walking uses two tripods that take turns:
 *   tripod A = right front, right back, left middle
 *   tripod B = left front,  left back,  right middle
 * Each tripod lifts, swings its hips forward, lowers, then sweeps back
 * while the other tripod holds the body up.
 *
 * Angles use the left-side convention (positive = forward/up);
 * Motor::Move negates them for the right legs.
 *
 * There is no heading sensor, so the heading is dead-reckoned from the turn
 * commands. TURN_DEG_PER_STEP must be measured on the robot (see below).
 */

#include <math.h>
#include <unistd.h>
#include <iostream>
#include "Spider.h"
using namespace std;

static const int    LEG_SPEED      = 60;		// abstract speed 0-100; not full power
static const float  STANCE_KNEE    = 15.0f;		// resting knee angle with all legs down
static const float  LIFT_KNEE      = 35.0f;		// knee angle with the foot lifted
static const float  LIFT_ANKLE     = 20.0f;		// ankle angle with the foot lifted
static const float  HIP_SWING      = 25.0f;		// max hip travel, forward (+) and back (-)
static const useconds_t POLL_US        = 1000;
static const useconds_t LEG_POWERUP_US = 2000000;	// settle time after enabling each leg

// Rotation of the body, in degrees, for one Step() with turn = 1 and forward = 0.
// TODO: calibrate. Run a few TurnStep()s, measure the angle turned, and update.
static const float  TURN_DEG_PER_STEP = 25.0f;
// Turn amount used by TurnStep(); TURN_DEG_PER_STEP * MIN_TURN must stay below
// 2 * HEADING_TOLERANCE or RotateTo() can overshoot back and forth.
static const float  MIN_TURN          = 0.3f;	// ~7.5 degrees per TurnStep
static const float  HEADING_TOLERANCE = 5.0f;	// degrees
static const int    MAX_TURN_STEPS    = 100;	// safety stop for RotateTo()

static const char *LEG_NAMES[Spider::LEG_NUM] = {
	"right_front", "right_middle", "right_back", "left_front", "left_middle", "left_back"
};
static const int TRIPOD_A[3] = { Spider::RightFront, Spider::RightBack,  Spider::LeftMiddle  };
static const int TRIPOD_B[3] = { Spider::LeftFront,  Spider::LeftBack,   Spider::RightMiddle };

// +1 for left legs, -1 for right legs; used to split a turn between the sides
static float sideSign(int leg) {
	return (leg >= Spider::LeftFront) ? 1.0f : -1.0f;
}

static float clampf(float v, float lo, float hi) {
	return (v < lo) ? lo : (v > hi) ? hi : v;
}

/**
 * Enable the legs one at a time so all 18 servos do not snap to center at once
 */
Spider::Spider(MMap* mmio)
{
	m_heading = 0.0f;
	for (int i = 0; i < LEG_NUM; i++) {
		int hipID = 3 * i;
		cout << "Enabling " << LEG_NAMES[i] << " leg (motors " << hipID << "-" << hipID + 2 << ")..." << endl;
		m_legs[i] = new SpiderLeg(mmio, hipID, hipID + 1, hipID + 2);
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			m_legs[i]->SetSpeed((SpiderLeg::JOINT_ID)j, LEG_SPEED);
		}
		usleep(LEG_POWERUP_US);
	}
}

Spider::~Spider()
{
	for (int i = 0; i < LEG_NUM; i++) {
		delete m_legs[i];
	}
}

/**
 * Block until every leg in the group finishes its current move
 */
void Spider::WaitForLegs(const int *group, int count)
{
	bool ready = false;
	while (!ready) {
		ready = true;
		for (int i = 0; i < count; i++) {
			if (!m_legs[group[i]]->IsReady()) { ready = false; break; }
		}
		if (!ready) usleep(POLL_US);
	}
}

/**
 * Put all six knees at the stance angle with the hips and ankles centered
 */
void Spider::Stand(void)
{
	static const int ALL[LEG_NUM] = { 0, 1, 2, 3, 4, 5 };
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i]->MoveJoint(SpiderLeg::Hip, 0.0f);
		m_legs[i]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
		m_legs[i]->MoveJoint(SpiderLeg::Ankle, 0.0f);
	}
	WaitForLegs(ALL, LEG_NUM);
}

/**
 * Return every joint to 0 degrees
 */
void Spider::Reset(void)
{
	static const int ALL[LEG_NUM] = { 0, 1, 2, 3, 4, 5 };
	for (int i = 0; i < LEG_NUM; i++) {
		m_legs[i]->Reset();
	}
	WaitForLegs(ALL, LEG_NUM);
}

/**
 * One cycle of one tripod: lift, swing forward, lower, sweep back
 * @param group		the 3 legs of the tripod
 * @param hipSwing	hip swing per leg (indexed by LEG_ID); negative swings backward
 */
void Spider::TripodStep(const int *group, const float *hipSwing)
{
	// Lift the foot: knee and ankle together
	for (int i = 0; i < 3; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
		m_legs[group[i]]->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
	}
	WaitForLegs(group, 3);

	// Swing while the foot is off the ground
	for (int i = 0; i < 3; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Hip, hipSwing[group[i]]);
	}
	WaitForLegs(group, 3);

	// Lower the foot back to the stance height
	for (int i = 0; i < 3; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
		m_legs[group[i]]->MoveJoint(SpiderLeg::Ankle, 0.0f);
	}
	WaitForLegs(group, 3);

	// Sweep back with the foot down; this stroke is what moves the body
	for (int i = 0; i < 3; i++) {
		m_legs[group[i]]->MoveJoint(SpiderLeg::Hip, -hipSwing[group[i]]);
	}
	WaitForLegs(group, 3);
}

/**
 * One-step motion algorithm based on joystick x and y.
 * Each leg's hip swing mixes the drive and turn commands, like tank steering:
 * turning right drives the left legs forward and the right legs backward.
 *
 * @param forward	[-1, 1], positive walks forward
 * @param turn		[-1, 1], positive turns right (clockwise)
 */
void Spider::Step(float forward, float turn)
{
	forward = clampf(forward, -1.0f, 1.0f);
	turn    = clampf(turn, -1.0f, 1.0f);
	if (forward == 0.0f && turn == 0.0f) return;

	float hipSwing[LEG_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		hipSwing[i] = HIP_SWING * clampf(forward + sideSign(i) * turn, -1.0f, 1.0f);
	}

	TripodStep(TRIPOD_A, hipSwing);
	TripodStep(TRIPOD_B, hipSwing);

	// Dead-reckon the heading from the turn that was actually applied after clamping
	float effectiveTurn = (hipSwing[LeftFront] - hipSwing[RightFront]) / (2.0f * HIP_SWING);
	m_heading += effectiveTurn * TURN_DEG_PER_STEP;
}

/**
 * Rotate in place by the smallest amount the gait allows
 * @param direction	positive = clockwise, negative = counterclockwise
 */
void Spider::TurnStep(int direction)
{
	Step(0.0f, (direction >= 0) ? MIN_TURN : -MIN_TURN);
}

/**
 * rotate_to: turn in place by the given number of degrees.
 *   gather initial heading, target = initial + degrees,
 *   while |heading - target| > tolerance: rotate min amount toward target
 *
 * @param degrees	relative turn, positive = clockwise
 */
void Spider::RotateTo(float degrees)
{
	float target = m_heading + degrees;
	for (int n = 0; n < MAX_TURN_STEPS && fabsf(m_heading - target) > HEADING_TOLERANCE; n++) {
		TurnStep((target > m_heading) ? 1 : -1);
	}
	// The final TurnStep leaves the hips swept back; square up before the next move
	Stand();
}

/**
 * @return the estimated heading in degrees since start-up, clockwise positive
 */
float Spider::GetHeading(void)
{
	return m_heading;
}
