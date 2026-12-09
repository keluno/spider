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
static const useconds_t LEG_SETTLE_US  = 1000000;	// time for the legs to reach the power-up pose
static const float      STANDUP_STEP   = 5.0f;		// degrees per stand-up increment

// Project 4.1: the spider rests on its body with its legs extended flat, then bends
// them so the feet press into the floor and lift the body up into the stance.
// Ankle 0 points the lower leg straight down from the upper leg (the "table" pose), so
// a negative ankle swings it outward. Knee 0 + ankle -80 is nearly straight out, kept
// 10 degrees short of the servo limit. Hips start at their spread angle so the legs
// never swivel while carrying weight.
static const float INIT_KNEE  = 0.0f;
static const float INIT_ANKLE = -80.0f;

// ---- Stand-up geometry ----
// Measure these on the robot with a ruler, as straight lines (the lower leg is curved):
//   FEMUR_CM: knee servo shaft to ankle servo shaft
//   TIBIA_CM: ankle servo shaft to the tip of the foot
// They let Standup() push the body straight up without the feet sliding on the floor.
static const float FEMUR_CM = 4.5f;
static const float TIBIA_CM = 10.0f;

// Where the feet are placed before they take any weight: knee high, lower leg angled
// down and out, foot well out to the side (like the reference code's knee 90, ankle 45)
static const float PLACE_KNEE  = 85.0f;
static const float PLACE_ANKLE = 40.0f;
static const float LIFT_STEP_CM = 0.25f;	// body height change per stand-up increment

// Power-up pose, safe from ANY starting position: knees raised, lower legs pointing out at
// the same angle as in the flat INIT pose, so every foot ends up above the body and
// nothing can push against the floor. All servos go there at once, so the body simply
// settles onto its belly evenly whether it was standing, lying flat or folded up.
static const float POWERUP_KNEE  = PLACE_KNEE;
static const float POWERUP_ANKLE = INIT_ANKLE + (PLACE_KNEE - INIT_KNEE);
static const float TUCK_KNEE    = 70.0f;	// knee while a tripod steps in to the stance (extra clearance)

static const float DEG = 3.14159265f / 180.0f;

// Foot position relative to the knee shaft, in cm: x outward, z up.
// Angle convention: knee up is +; ankle 0 points the lower leg at 90 degrees down from the
// upper leg and + folds it further under, so the lower leg's angle is knee - 90 - ankle.
static void footPosition(float knee, float ankle, float &x, float &z)
{
	float tibia = knee - 90.0f - ankle;
	x = FEMUR_CM * cosf(knee * DEG) + TIBIA_CM * cosf(tibia * DEG);
	z = FEMUR_CM * sinf(knee * DEG) + TIBIA_CM * sinf(tibia * DEG);
}

// Inverse of footPosition(): knee and ankle angles that put the foot at (x, z),
// choosing the knee-up solution (the spider posture).
static void legAngles(float x, float z, float &knee, float &ankle)
{
	float d = sqrtf(x * x + z * z);
	float c = (FEMUR_CM * FEMUR_CM + d * d - TIBIA_CM * TIBIA_CM) / (2.0f * FEMUR_CM * d);
	if (c > 1.0f)  c = 1.0f;		// out of reach: get as close as possible
	if (c < -1.0f) c = -1.0f;
	float k = atan2f(z, x) + acosf(c);
	float tibia = atan2f(z - FEMUR_CM * sinf(k), x - FEMUR_CM * cosf(k));
	knee  = k / DEG;
	ankle = knee - 90.0f - tibia / DEG;
}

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

float Spider::HipNeutral(int leg)
{
	if (leg == LEG_RF || leg == LEG_LF) return -HIP_SPREAD;
	if (leg == LEG_RB || leg == LEG_LB) return +HIP_SPREAD;
	return 0.0f;
}

/**
 * Project 4.1, step 1, from whatever position the spider is in. The servos cannot report
 * where they are, so:
 *  1. All 18 servos are switched on at the same instant, straight to the feet-up
 *     POWERUP pose (see the Motor constructor: the first pulse each one gets is this
 *     pose). With every foot above the body, the spider ends up resting evenly on its
 *     belly, and since every leg moves together nothing can tip it over.
 *  2. Once every servo is at a known angle, the legs are lowered slowly and in step
 *     to the flat INIT pose ("extend the legs horizontally").
 */
void Spider::Init(void)
{
	cout << "Enabling all legs" << endl;
	for (int i = 0; i < LEG_NUM; i++) {
		int hip = i * 3;
		m_szLeg[i] = new SpiderLeg(m_mmio, hip, hip + 1, hip + 2,
		                           HipNeutral(i), POWERUP_KNEE, POWERUP_ANKLE);
		m_hipOffset[i] = 0.0f;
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

	cout << "  Extending legs flat..." << endl;
	RampAllLegs(INIT_KNEE, INIT_ANKLE);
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
 * Project 4.1, step 2: bend from the extended pose and stand up. The body cannot rise
 * straight into the stance, because a foot cannot touch the floor under its knee
 * while the body is still lying down. So:
 *  Phase 1: in the air, raise the knees (lower legs keep their angle), then fold the
 *           lower legs down over the top until the feet are placed out to the side.
 *  Phase 2: push the body STRAIGHT UP: each increment lowers every foot by
 *           LIFT_STEP_CM at the same distance out, so the feet press down without
 *           sliding on the floor. This ends in a wide stance at the final height.
 *  Phase 3: one tripod at a time, lift the legs, fold them into the stance and set
 *           them down. The other tripod holds the body the whole time.
 */
void Spider::Standup(void)
{
	cout << "  Placing feet..." << endl;
	// Phase 1a: raise the knees, keeping the lower legs pointing the same way
	float knee0  = m_szLeg[0]->GetfAngle(SpiderLeg::Knee);
	float ankle0 = m_szLeg[0]->GetfAngle(SpiderLeg::Ankle);
	RampAllLegs(PLACE_KNEE, ankle0 + (PLACE_KNEE - knee0));

	// Phase 1b: fold the lower legs down to place the feet
	RampAllLegs(PLACE_KNEE, PLACE_ANKLE);

	cout << "  Pushing body up..." << endl;
	// Phase 2: lower the feet straight down to the stance height, keeping them in place
	float placeX, placeZ, stanceX, stanceZ;
	footPosition(PLACE_KNEE, PLACE_ANKLE, placeX, placeZ);
	footPosition(STANCE_KNEE, STANCE_ANKLE, stanceX, stanceZ);
	int increments = (int)ceilf(fabsf(placeZ - stanceZ) / LIFT_STEP_CM);
	for (int n = 1; n <= increments; n++) {
		float z = placeZ + (stanceZ - placeZ) * (float)n / (float)increments;
		float knee, ankle;
		legAngles(placeX, z, knee, ankle);
		for (int i = 0; i < LEG_NUM; i++) {
			m_szLeg[i]->MoveJoint(SpiderLeg::Knee,  knee);
			m_szLeg[i]->MoveJoint(SpiderLeg::Ankle, ankle);
		}
		WaitReady();
	}

	cout << "  Stepping legs in..." << endl;
	// Phase 3: step each tripod in from the wide stance to the normal stance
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
 * Reverse of Standup(), run before the program exits. Leaving every servo at the flat
 * INIT pose means the FPGA remembers that pose, so the next run starts from the same
 * position the legs are physically in.
 *  1. Recenter the hips, then step each tripod out to the wide stance.
 *  2. Lower the body straight down (feet stay in place) until it rests on the floor.
 *  3. Lift the lower legs up and out, then lower the knees so the legs lie flat.
 */
void Spider::Sitdown(void)
{
	Reset();

	float placeX, placeZ, stanceX, stanceZ, wideKnee, wideAnkle;
	footPosition(PLACE_KNEE, PLACE_ANKLE, placeX, placeZ);
	footPosition(STANCE_KNEE, STANCE_ANKLE, stanceX, stanceZ);
	legAngles(placeX, stanceZ, wideKnee, wideAnkle);

	cout << "  Stepping legs out..." << endl;
	for (int t = 0; t < TRIPOD_NUM; t++) {
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, TUCK_KNEE);
		WaitReady();
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Ankle, wideAnkle);
		WaitReady();
		for (int k = 0; k < 3; k++) m_szLeg[TRIPOD_LEGS[t][k]]->MoveJoint(SpiderLeg::Knee, wideKnee);
		WaitReady();
	}

	cout << "  Lowering body..." << endl;
	int increments = (int)ceilf(fabsf(placeZ - stanceZ) / LIFT_STEP_CM);
	for (int n = 1; n <= increments; n++) {
		float z = stanceZ + (placeZ - stanceZ) * (float)n / (float)increments;
		float knee, ankle;
		legAngles(placeX, z, knee, ankle);
		for (int i = 0; i < LEG_NUM; i++) {
			m_szLeg[i]->MoveJoint(SpiderLeg::Knee,  knee);
			m_szLeg[i]->MoveJoint(SpiderLeg::Ankle, ankle);
		}
		WaitReady();
	}

	cout << "  Laying legs flat..." << endl;
	RampAllLegs(PLACE_KNEE, INIT_ANKLE + (PLACE_KNEE - INIT_KNEE));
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
