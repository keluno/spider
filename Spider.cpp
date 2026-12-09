/**
 * @file   Spider.cpp
 * @brief  Whole-robot control for the Terasic Spider: stand up, walk, turn, follow a path
 *
 * Follows Lecture 21 (EECE2160 Spider Robot Walking):
 *  - Tripod B = LM, RF, RB and Tripod R = RM, LF, LB.
 *  - One step = one tripod: raise it, swing it forward while the other tripod
 *    swings back on the ground, lower it. Backward is the same with directions
 *    reversed. Each MoveForward()/MoveBackward() call is one step and the
 *    tripods alternate, so two calls = the lecture's "two steps forward".
 *  - Rotating right (CW): raise B, rotate B clockwise, lower B, raise R, rotate B
 *    counterclockwise on the ground (turns the body), lower R. Left is mirrored.
 */

#include <iostream>
#include <math.h>
#include <unistd.h>
#include "Spider.h"

using namespace std;

// Stance and gait angles follow the professor's reference Spider.cpp
static const float STANCE_KNEE  = 45.0f;	// knee raised; raise a little to sit lower
static const float STANCE_ANKLE = 45.0f;	// ankle folded down toward the floor
static const float LIFT_KNEE    = 15.0f;	// extra knee raise for a foot in the air
static const float HIP_SPREAD   = 20.0f;	// front legs angled back, back legs forward
static const float HIP_SWING    = 20.0f;	// hip travel each side of neutral

static const int        LEG_SPEED      = 60;		// 0-100
static const useconds_t LEG_SETTLE_US  = 1000000;	// time for the legs to reach the flat pose
static const useconds_t START_LOAD_US  = 4000000;	// max wait for start angles to load (outputs off)
static const float      STANDUP_STEP   = 5.0f;		// degrees per stand-up increment

// Project 4.1: the spider rests on its body with its legs extended flat, then bends
// them so the feet press into the floor and lift the body up into the stance.
// Ankle 0 points the lower leg straight down from the upper leg (the "table" pose), so
// a negative ankle swings it outward. Knee 0 + ankle -80 is nearly straight out, kept
// 10 degrees short of the servo limit. Hips start at their spread angle so the legs
// never swivel while carrying weight.
static const float INIT_KNEE  = 0.0f;
static const float INIT_ANKLE = -80.0f;

// ---- Stand-up poses (knee, ankle) ----
// The stand-up moves the legs through these poses. Between two poses every joint moves in
// equal small steps (RampTo), so all six legs move together.
//   FEET_UP: knees raised, lower legs still pointing out at the same angle as when flat
//            (ankle - knee is the same as in the flat pose), so the feet only go up.
//   PLACE:   lower legs folded down so the feet are placed on the floor out to the side
//            (like the reference code's knee 90, ankle 45).
//   WIDE:    the body pushed up to full height with the feet still out to the side.
//            Going from PLACE to WIDE keeps each foot within about 0.7 cm of where it was
//            placed, so the feet press down instead of sliding sideways on the floor.
// From WIDE, each tripod steps in to the normal stance (STANCE_KNEE, STANCE_ANKLE).
static const float FEET_UP_KNEE = 85.0f;
static const float FEET_UP_ANKLE = 5.0f;
static const float PLACE_KNEE   = 85.0f;
static const float PLACE_ANKLE  = 40.0f;
static const float WIDE_KNEE    = 33.0f;
static const float WIDE_ANKLE   = 12.0f;
static const float TUCK_KNEE    = 70.0f;	// knee while a tripod steps in or out (extra clearance)

// Closed path: a square. Calibrate these on the floor you test on.
static const int PATH_SIDES         = 4;
static const int PATH_STEPS_PER_SIDE = 6;	// forward steps along each side
static const int PATH_TURN_STEPS    = 4;	// right-turn steps that add up to about 90 degrees

// TRIPOD1 is the lecture's Tripod B, TRIPOD2 is Tripod R
static const int TRIPOD_LEGS[Spider::TRIPOD_NUM][3] = {
	{ Spider::LEG_RF, Spider::LEG_LM, Spider::LEG_RB },
	{ Spider::LEG_LF, Spider::LEG_RM, Spider::LEG_LB },
};

static const char *LEG_NAME[Spider::LEG_NUM] = {
	"right front", "right middle", "right back", "left front", "left middle", "left back"
};

// Hip direction per leg, in our convention (+ = forward on both sides; Motor::Move
// negates the right legs, as Lecture 21 slide 15 says to).
// Lecture 21 slide 14: every hip servo turns clockwise (seen from above) as its duty
// cycle rises, so clockwise is + on the left legs and - on the right legs.
//                                                    RF  RM  RB  LF  LM  LB
static const float DIR_FORWARD[Spider::LEG_NUM]  = { +1, +1, +1, +1, +1, +1 };
static const float DIR_BACKWARD[Spider::LEG_NUM] = { -1, -1, -1, -1, -1, -1 };
static const float DIR_CW[Spider::LEG_NUM]       = { -1, -1, -1, +1, +1, +1 };

Spider::Spider(MMap *mmio)
{
	m_mmio = mmio;
	for (int i = 0; i < LEG_NUM; i++) {
		m_szLeg[i] = NULL;	// created in Init(); creating a Motor enables its PWM
		m_hipOffset[i] = 0.0f;
	}
}

Spider::~Spider()
{
	for (int i = 0; i < LEG_NUM; i++) {
		delete m_szLeg[i];	// Motor destructor disables the PWM
	}
}

void Spider::WaitReady(void)
{
	for (int i = 0; i < LEG_NUM; i++) {
		if (m_szLeg[i]) m_szLeg[i]->WaitReady();
	}
}

bool Spider::HasFault(void)
{
	for (int i = 0; i < LEG_NUM; i++) {
		if (m_szLeg[i] && m_szLeg[i]->HasFault()) return true;
	}
	return false;
}

float Spider::HipNeutral(int leg)
{
	if (leg == LEG_RF || leg == LEG_LF) return -HIP_SPREAD;
	if (leg == LEG_RB || leg == LEG_LB) return +HIP_SPREAD;
	return 0.0f;
}

/**
 * Project 4.1, step 1, from whatever position the spider is in. The servos cannot report
 * where they are, so all 18 are switched on at the same instant straight to the flat
 * INIT pose (see the Motor constructor: the first pulse each one gets is this pose).
 * Every leg moves together, so nothing can tip the body over: whether it was standing,
 * lying flat or folded up, it settles evenly onto its belly with the legs extended.
 */
void Spider::Init(void)
{
	cout << "Enabling all legs" << endl;
	for (int i = 0; i < LEG_NUM; i++) {
		int hip = i * 3;
		m_szLeg[i] = new SpiderLeg(m_mmio, hip, hip + 1, hip + 2,
		                           HipNeutral(i), INIT_KNEE, INIT_ANKLE);
		m_hipOffset[i] = 0.0f;
	}
	// Give the servo controller time to load the start angles while the outputs are off
	// (at most the longest move at the slowest speed, about 3.4 s). Not an error if it
	// does not: then each servo moves to its start angle slowly once switched on.
	for (useconds_t waited = 0; waited < START_LOAD_US; waited += 10000) {
		bool all = true;
		for (int i = 0; i < LEG_NUM; i++) if (!m_szLeg[i]->IsReady()) all = false;
		if (all) break;
		usleep(10000);
	}
	for (int i = 0; i < LEG_NUM; i++) {
		m_szLeg[i]->Enable();
	}
	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			m_szLeg[i]->SetSpeed((SpiderLeg::JOINT_ID)j, LEG_SPEED);
		}
	}
	usleep(LEG_SETTLE_US);	// servos are open loop: give them time to physically arrive
	WaitReady();
	cout << "  all legs flat" << endl;
}

/**
 * Move every joint of every leg from where it is now to target[][], all arriving at
 * the same time, in increments of at most STANDUP_STEP degrees.
 */
void Spider::RampTo(const float target[LEG_NUM][SpiderLeg::JOINT_NUM])
{
	float start[LEG_NUM][SpiderLeg::JOINT_NUM];
	float largest = 0.0f;
	for (int i = 0; i < LEG_NUM; i++) {
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			start[i][j] = m_szLeg[i]->GetfAngle((SpiderLeg::JOINT_ID)j);
			largest = fmaxf(largest, fabsf(target[i][j] - start[i][j]));
		}
	}

	int increments = (int)ceilf(largest / STANDUP_STEP);
	for (int n = 1; n <= increments; n++) {
		float t = (float)n / (float)increments;
		for (int i = 0; i < LEG_NUM; i++) {
			for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
				m_szLeg[i]->MoveJoint((SpiderLeg::JOINT_ID)j, start[i][j] + (target[i][j] - start[i][j]) * t);
			}
		}
		WaitReady();
	}
}

// Ramp every leg's knee and ankle to the same angles, hips at neutral
void Spider::RampAllLegs(float knee, float ankle)
{
	float target[LEG_NUM][SpiderLeg::JOINT_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		target[i][SpiderLeg::Hip]   = HipNeutral(i);
		target[i][SpiderLeg::Knee]  = knee;
		target[i][SpiderLeg::Ankle] = ankle;
		m_hipOffset[i] = 0.0f;
	}
	RampTo(target);
}

/**
 * Project 4.1, step 2: bend from the extended (flat) pose and stand up.
 *  1. FEET_UP: raise the knees. The body is still on the floor, so the feet only rise.
 *  2. PLACE:   fold the lower legs down so the feet land on the floor out to the side.
 *  3. WIDE:    push the body up to full height. The feet stay where they were placed.
 *  4. One tripod at a time: lift its legs, fold them into the stance, set them down.
 *     The other tripod holds the body the whole time.
 * (Pushing straight into the stance does not work: the feet would land far out and then
 * drag inward along the floor under the robot's weight, shoving it sideways.)
 */
void Spider::Standup(void)
{
	cout << "  Placing feet..." << endl;
	RampAllLegs(FEET_UP_KNEE, FEET_UP_ANKLE);
	RampAllLegs(PLACE_KNEE, PLACE_ANKLE);

	cout << "  Pushing body up..." << endl;
	RampAllLegs(WIDE_KNEE, WIDE_ANKLE);

	cout << "  Stepping legs in..." << endl;
	for (int t = 0; t < TRIPOD_NUM; t++) {
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, TUCK_KNEE);
		WaitReady();
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Ankle, STANCE_ANKLE);
		WaitReady();
		SetTripodFeet((TRIPOD_ID)t, false);
		WaitReady();
	}
}

/**
 * Reverse of Standup(), run before the program exits, so the spider ends lying flat.
 *  1. Recenter the hips, then one tripod at a time step the legs out to WIDE.
 *  2. Lower the body to the floor (WIDE back to PLACE).
 *  3. Lift the feet (FEET_UP), then lay the legs flat.
 */
void Spider::Sitdown(void)
{
	Reset();

	cout << "  Stepping legs out..." << endl;
	for (int t = 0; t < TRIPOD_NUM; t++) {
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, TUCK_KNEE);
		WaitReady();
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Ankle, WIDE_ANKLE);
		WaitReady();
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, WIDE_KNEE);
		WaitReady();
	}

	cout << "  Lowering body..." << endl;
	RampAllLegs(PLACE_KNEE, PLACE_ANKLE);

	cout << "  Laying legs flat..." << endl;
	RampAllLegs(FEET_UP_KNEE, FEET_UP_ANKLE);
	RampAllLegs(INIT_KNEE, INIT_ANKLE);
}

/**
 * Lift and lower one leg at a time; the other five keep the body stable.
 */
void Spider::TestLegs(void)
{
	for (int i = 0; i < LEG_NUM; i++) {
		cout << "Testing " << LEG_NAME[i] << " leg" << endl;
		m_szLeg[i]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE + LIFT_KNEE);
		WaitReady();
		m_szLeg[i]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
		WaitReady();
	}
}

void Spider::SetTripodFeet(TRIPOD_ID t, bool lifted)
{
	float knee = lifted ? STANCE_KNEE + LIFT_KNEE : STANCE_KNEE;
	for (int k = 0; k < 3; k++) {
		m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, knee);
	}
}

/**
 * Lecture 21 slide 11: raise the swing tripod, swing it to dir*SWING while the
 * tripod on the ground swings to -dir*SWING (this moves the body), lower it.
 */
void Spider::HalfStep(TRIPOD_ID swing, const float dir[LEG_NUM])
{
	TRIPOD_ID stance = (swing == TRIPOD1) ? TRIPOD2 : TRIPOD1;

	SetTripodFeet(swing, true);
	WaitReady();

	for (int k = 0; k < 3; k++) {
		int s = TRIPOD_LEGS[swing][k];
		int p = TRIPOD_LEGS[stance][k];
		m_hipOffset[s] = +dir[s] * HIP_SWING;
		m_hipOffset[p] = -dir[p] * HIP_SWING;
		m_szLeg[s]->MoveJoint(SpiderLeg::Hip, HipNeutral(s) + m_hipOffset[s]);
		m_szLeg[p]->MoveJoint(SpiderLeg::Hip, HipNeutral(p) + m_hipOffset[p]);
	}
	WaitReady();

	SetTripodFeet(swing, false);
	WaitReady();
}

/**
 * One step (Lecture 21 slide 11). Lecture step 1, "determine which tripod to raise":
 * pick the tripod whose step moves the legs the farthest. From the stance this is
 * Tripod B, and after that the tripods alternate; it also never wastes a step when
 * switching between forward and backward.
 */
void Spider::Step(const float dir[LEG_NUM])
{
	float travel1 = 0.0f;
	for (int k = 0; k < 3; k++) {
		int a = TRIPOD_LEGS[TRIPOD1][k];
		int b = TRIPOD_LEGS[TRIPOD2][k];
		travel1 += fabsf(+dir[a] * HIP_SWING - m_hipOffset[a]);
		travel1 += fabsf(-dir[b] * HIP_SWING - m_hipOffset[b]);
	}
	float travel2 = 0.0f;
	for (int k = 0; k < 3; k++) {
		int a = TRIPOD_LEGS[TRIPOD1][k];
		int b = TRIPOD_LEGS[TRIPOD2][k];
		travel2 += fabsf(-dir[a] * HIP_SWING - m_hipOffset[a]);
		travel2 += fabsf(+dir[b] * HIP_SWING - m_hipOffset[b]);
	}
	HalfStep((travel1 >= travel2) ? TRIPOD1 : TRIPOD2, dir);
}

void Spider::MoveTripodHips(TRIPOD_ID t, const float dir[LEG_NUM], float amount)
{
	for (int k = 0; k < 3; k++) {
		int l = TRIPOD_LEGS[t][k];
		m_hipOffset[l] = dir[l] * amount;
		m_szLeg[l]->MoveJoint(SpiderLeg::Hip, HipNeutral(l) + m_hipOffset[l]);
	}
}

/**
 * One rotation step (Lecture 21 slide 12). clockwise = true turns right.
 */
void Spider::Rotate(bool clockwise)
{
	float turn = clockwise ? +HIP_SWING : -HIP_SWING;

	// 1-2) Raise Tripod B and rotate it in the turn direction while it is in the air
	SetTripodFeet(TRIPOD1, true);
	WaitReady();
	MoveTripodHips(TRIPOD1, DIR_CW, +turn);
	WaitReady();

	// 2-3) Lower Tripod B, then raise Tripod R so it does not drag
	SetTripodFeet(TRIPOD1, false);
	WaitReady();
	SetTripodFeet(TRIPOD2, true);
	WaitReady();

	// 4) Rotate Tripod B the other way on the ground: this turns the body
	MoveTripodHips(TRIPOD1, DIR_CW, -turn);
	WaitReady();

	// 5) Lower Tripod R
	SetTripodFeet(TRIPOD2, false);
	WaitReady();
}

void Spider::MoveForward(void)  { Step(DIR_FORWARD); }
void Spider::MoveBackward(void) { Step(DIR_BACKWARD); }
void Spider::LeftTurn(void)     { Rotate(false); }
void Spider::RightTurn(void)    { Rotate(true); }

/**
 * Walk a square: go forward along a side, turn right about 90 degrees, repeat.
 */
void Spider::FollowPath(void)
{
	for (int side = 0; side < PATH_SIDES; side++) {
		cout << "Side " << side + 1 << " of " << PATH_SIDES << endl;
		for (int i = 0; i < PATH_STEPS_PER_SIDE; i++) MoveForward();
		for (int i = 0; i < PATH_TURN_STEPS; i++)     RightTurn();
	}
	Reset();
}

void Spider::RecenterTripod(TRIPOD_ID t)
{
	SetTripodFeet(t, true);
	WaitReady();
	for (int k = 0; k < 3; k++) {
		int l = TRIPOD_LEGS[t][k];
		m_hipOffset[l] = 0.0f;
		m_szLeg[l]->MoveJoint(SpiderLeg::Hip, HipNeutral(l));
	}
	WaitReady();
	SetTripodFeet(t, false);
	WaitReady();
}

/**
 * Bring every hip back to neutral one tripod at a time, so no foot is dragged.
 */
void Spider::Reset(void)
{
	RecenterTripod(TRIPOD1);
	RecenterTripod(TRIPOD2);
}
