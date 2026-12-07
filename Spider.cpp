/**
 * @file   Spider.cpp
 * @brief  Whole-robot control for the Terasic Spider: stand up, walk, turn, follow a path
 *
 * Every motion is built from one tripod half-step: the swing tripod lifts,
 * swings its hips in the air WHILE the planted tripod pushes the opposite way
 * on the floor (this is what moves the body), then the swing tripod plants.
 * Forward, backward and turning only differ in which way each leg swings.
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
static const useconds_t LEG_ENABLE_US  = 1000000;	// pause between enabling legs
static const useconds_t POLL_US        = 1000;
static const float      STANDUP_STEP   = 5.0f;		// degrees per stand-up increment

// Project 4.1: the spider rests on its body with its legs extended flat, then bends
// them so the feet press into the floor and lift the body up into the stance.
// Ankle 0 points the lower leg straight down from the upper leg (the "table" pose), so
// a negative ankle swings it outward. Knee 0 + ankle -80 is nearly straight out, kept
// 10 degrees short of the servo limit. Hips start at their spread angle so the legs
// never swivel while carrying weight.
static const float INIT_KNEE  = 0.0f;
static const float INIT_ANKLE = -80.0f;

// Closed path: a square. Calibrate these on the floor you test on.
static const int PATH_SIDES         = 4;
static const int PATH_STEPS_PER_SIDE = 3;	// full gait cycles along each side
static const int PATH_TURN_STEPS    = 3;	// turn cycles that add up to about 90 degrees

static const int TRIPOD_LEGS[Spider::TRIPOD_NUM][3] = {
	{ Spider::LEG_RF, Spider::LEG_LM, Spider::LEG_RB },
	{ Spider::LEG_LF, Spider::LEG_RM, Spider::LEG_LB },
};

static const char *LEG_NAME[Spider::LEG_NUM] = {
	"right front", "right middle", "right back", "left front", "left middle", "left back"
};

// Direction each leg's hip swings while in the air (+1 forward, -1 back).
// For turning, a left turn swings the right legs forward and the left legs back,
// so the planted feet push the body around counter-clockwise.
//                                    RF    RM    RB    LF    LM    LB
static const float DIR_FORWARD[Spider::LEG_NUM]  = { +1, +1, +1, +1, +1, +1 };
static const float DIR_BACKWARD[Spider::LEG_NUM] = { -1, -1, -1, -1, -1, -1 };
static const float DIR_LEFT[Spider::LEG_NUM]     = { +1, +1, +1, -1, -1, -1 };
static const float DIR_RIGHT[Spider::LEG_NUM]    = { -1, -1, -1, +1, +1, +1 };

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
		while (m_szLeg[i] && !m_szLeg[i]->IsReady()) {
			usleep(POLL_US);
		}
	}
}

float Spider::HipNeutral(int leg)
{
	if (leg == LEG_RF || leg == LEG_LF) return -HIP_SPREAD;
	if (leg == LEG_RB || leg == LEG_LB) return +HIP_SPREAD;
	return 0.0f;
}

/**
 * Project 4.1, step 1: enable one leg at a time with every joint at the extended
 * INIT_* pose, so all 18 servos do not jump at once and no leg hyperextends.
 */
void Spider::Init(void)
{
	for (int i = 0; i < LEG_NUM; i++) {
		int hip = i * 3;
		cout << "Enabling " << LEG_NAME[i] << " leg (motors " << hip << "-" << hip + 2 << ")" << endl;
		m_szLeg[i] = new SpiderLeg(m_mmio, hip, hip + 1, hip + 2,
		                           HipNeutral(i), INIT_KNEE, INIT_ANKLE);
		m_hipOffset[i] = 0.0f;
		for (int j = 0; j < SpiderLeg::JOINT_NUM; j++) {
			m_szLeg[i]->SetSpeed((SpiderLeg::JOINT_ID)j, LEG_SPEED);
		}
		usleep(LEG_ENABLE_US);
	}
	WaitReady();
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

/**
 * Project 4.1, step 2: bend from the extended pose into the stance, all six legs together.
 *  Phase 1: raise the knees while the lower legs stay extended. The body is still resting
 *           on the floor, so the feet only rise and nothing carries weight yet.
 *  Phase 2: fold the ankles down. The feet sweep down, meet the floor and press the body
 *           up into the stance. The feet only ever move downward in this phase, so the
 *           body rises steadily without overshooting or dropping back.
 */
void Spider::Standup(void)
{
	float target[LEG_NUM][SpiderLeg::JOINT_NUM];

	for (int i = 0; i < LEG_NUM; i++) {
		target[i][SpiderLeg::Hip]   = HipNeutral(i);
		target[i][SpiderLeg::Knee]  = STANCE_KNEE;
		target[i][SpiderLeg::Ankle] = m_szLeg[i]->GetfAngle(SpiderLeg::Ankle);
		m_hipOffset[i] = 0.0f;
	}
	RampTo(target);

	for (int i = 0; i < LEG_NUM; i++) {
		target[i][SpiderLeg::Ankle] = STANCE_ANKLE;
	}
	RampTo(target);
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
 * Lift the swing tripod, move its hips to dir*SWING in the air while the other
 * tripod pushes to -dir*SWING on the floor, then plant the swing tripod.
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
 * One full cycle (every leg moves once). Starts with whichever tripod has the
 * farthest to travel, so switching between commands never wastes a half-step.
 */
void Spider::Gait(const float dir[LEG_NUM])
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

	TRIPOD_ID first = (travel1 >= travel2) ? TRIPOD1 : TRIPOD2;
	TRIPOD_ID second = (first == TRIPOD1) ? TRIPOD2 : TRIPOD1;
	HalfStep(first, dir);
	HalfStep(second, dir);
}

void Spider::MoveForward(void)  { Gait(DIR_FORWARD); }
void Spider::MoveBackward(void) { Gait(DIR_BACKWARD); }
void Spider::LeftTurn(void)     { Gait(DIR_LEFT); }
void Spider::RightTurn(void)    { Gait(DIR_RIGHT); }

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
