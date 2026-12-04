/**
 * @file   Main.cpp
 * @brief  Joystick-driven Spider robot with obstacle scanning
 *
 * Control loop (see example_control_loop):
 *   while true:
 *     while the forward HC-SR04 is not tripped:
 *       read joystick x and y, take one step based on them
 *     scan 360 degrees in 15 degree slices with both sensors,
 *     then turn toward the most open direction.
 *
 * Walking uses two tripods that take turns:
 *   tripod A = right front, right back, left middle
 *   tripod B = left front,  left back,  right middle
 * Angles use the left-side convention (positive = forward/up);
 * Motor::Move negates them for the right legs.
 *
 * There is no heading sensor, so the heading is dead-reckoned from the turn
 * commands. TURN_DEG_PER_STEP must be measured on the robot (see below).
 *
 * The HC-SR04 sonars and the joystick ADC are accessed through the memory map
 * like the LEDs; their offsets are placeholders at the bottom of RegisterMap.h.
 *
 * KEY0 starts the loop. Hold KEY1 (or press Ctrl+C) to stop; the robot
 * finishes its current step, returns to neutral and powers down the servos.
 */

#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <signal.h>
#include <math.h>
#include <time.h>
#include <iostream>
#include "MMap.h"
#include "Motor.h"
#include "LEDControl.h"
#include "SpiderLeg.h"
#include "RegisterMap.h"

using namespace std;

// Gait
static const int    LEG_SPEED   = 60;		// abstract speed 0-100; not full power
static const float  STANCE_KNEE = 15.0f;	// resting knee angle once all legs are enabled
static const float  LIFT_KNEE   = 35.0f;	// knee angle with the foot lifted
static const float  LIFT_ANKLE  = 20.0f;	// degrees to raise the ankle
static const float  HIP_SWING   = 25.0f;	// max hip travel, forward (+) and back (-)
static const useconds_t POLL_US        = 1000;
static const useconds_t LEG_POWERUP_US = 2000000;	// settle time after enabling each leg

// Turning
// Rotation of the body, in degrees, for one Step() with turn = 1 and forward = 0.
// TODO: calibrate. Run a few turn steps, measure the angle turned, and update.
static const float  TURN_DEG_PER_STEP = 25.0f;
// Turn amount used by turnStep(); TURN_DEG_PER_STEP * MIN_TURN must stay below
// 2 * HEADING_TOLERANCE or rotateTo() can overshoot back and forth.
static const float  MIN_TURN          = 0.3f;	// ~7.5 degrees per turn step
static const float  HEADING_TOLERANCE = 5.0f;	// degrees
static const int    MAX_TURN_STEPS    = 100;	// safety stop for rotateTo()

// Control loop
static const float  OBSTACLE_CM    = 20.0f;		// forward sensor "tripped" below this distance
static const float  SCAN_STEP_DEG  = 15.0f;		// rotation between scan readings
static const int    SCAN_STEPS     = 12;		// 12 x 15 = 180 degrees; two sensors cover 360
static const int    SCAN_SIZE      = 2 * SCAN_STEPS;	// 24 slices of 15 degrees
static const useconds_t IDLE_US    = 20000;		// wait when the joystick is centered

// ---------------------------------------------------------------------------
// HC-SR04 sonars: bit 0 = forward sensor, bit 1 = reverse sensor on both PIOs
// ---------------------------------------------------------------------------
static const int    SONAR_FORWARD_BIT = 0x1;
static const int    SONAR_REVERSE_BIT = 0x2;
static const double TRIG_PULSE_US     = 10.0;		// HC-SR04 needs >= 10 us
static const double ECHO_TIMEOUT_US   = 40000.0;	// sensor gives up after ~38 ms
static const double US_PER_CM         = 58.0;		// round trip at ~343 m/s
static const double PING_INTERVAL_US  = 60000.0;	// datasheet: >= 60 ms between pings
static const float  MAX_RANGE_CM      = 400.0f;		// returned when nothing echoes back

// ---------------------------------------------------------------------------
// Joystick on the LTC2308 ADC (12-bit, 0-4095)
// TODO: set these to the ADC channels the joystick is wired to
// ---------------------------------------------------------------------------
static const int   JOY_X_CHANNEL = 0;
static const int   JOY_Y_CHANNEL = 1;
static const bool  JOY_INVERT_X  = false;	// flip if right reads as negative
static const bool  JOY_INVERT_Y  = false;	// flip if forward reads as negative
static const int   ADC_MAX       = 4095;
static const float JOY_DEADZONE  = 0.15f;	// fraction of full scale ignored at center
static const int   ADC_CMD_REG   = 0 * 4;	// word 0: command / status
static const int   ADC_DATA_REG  = 1 * 4;	// word 1: sample count / FIFO data
static const int   ADC_TIMEOUT   = 10000;	// polls before giving up on a conversion

// LEDs show what the loop is doing
static const int LED_WALK = 0;
static const int LED_SCAN = 1;

// Legs in motor order: leg i uses motors 3i (hip), 3i+1 (knee), 3i+2 (ankle), see Motor.h
enum { RIGHT_FRONT = 0, RIGHT_MIDDLE, RIGHT_BACK, LEFT_FRONT, LEFT_MIDDLE, LEFT_BACK, LEG_NUM };
static const char *LEG_NAMES[LEG_NUM] = {
	"right_front", "right_middle", "right_back", "left_front", "left_middle", "left_back"
};
static const int TRIPOD_A[3] = { RIGHT_FRONT, RIGHT_BACK, LEFT_MIDDLE  };
static const int TRIPOD_B[3] = { LEFT_FRONT,  LEFT_BACK,  RIGHT_MIDDLE };
static const int ALL_LEGS[LEG_NUM] = { 0, 1, 2, 3, 4, 5 };

static SpiderLeg *legs[LEG_NUM];
static float heading = 0.0f;	// estimated heading in degrees, clockwise positive
static double lastPingUs = 0.0;	// time of the last sonar trigger
static int joyCenterX = ADC_MAX / 2;	// raw joystick reading at rest, set by calibrateJoystick()
static int joyCenterY = ADC_MAX / 2;

static volatile sig_atomic_t g_stop = 0;
static void onSigint(int) { g_stop = 1; }

static bool stopRequested(LEDControl *pio) {
	return g_stop || pio->ReadButton(1);
}

static float clampf(float v, float lo, float hi) {
	return (v < lo) ? lo : (v > hi) ? hi : v;
}

// Wrap an angle to [-180, 180) so the robot always takes the short way around
static float wrap180(float deg) {
	while (deg >= 180.0f) deg -= 360.0f;
	while (deg < -180.0f) deg += 360.0f;
	return deg;
}

// Microseconds from a monotonic clock
static double nowUs(void) {
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e6 + t.tv_nsec / 1e3;
}

// Convert a measured echo pulse to cm; a missing edge means no echo
static float pulseToCm(double riseUs, double fallUs) {
	if (riseUs < 0 || fallUs < 0) return MAX_RANGE_CM;
	float cm = (float)((fallUs - riseUs) / US_PER_CM);
	return (cm > MAX_RANGE_CM) ? MAX_RANGE_CM : cm;
}

/**
 * hcsr04 gather function:
 *  send trig pulse to both, gather echo pulse from both,
 *  convert to distances (cm = echo high time in us / 58), return forward and reverse
 */
static void gatherSonar(MMap *m_map, float &forwardCm, float &reverseCm) {
	// Space pings out so a late echo from the last one is not read as this one
	double sinceLast = nowUs() - lastPingUs;
	if (sinceLast < PING_INTERVAL_US) {
		usleep((useconds_t)(PING_INTERVAL_US - sinceLast));
	}

	// Send the trigger pulse to both sensors
	m_map->RegisterWrite(SONAR_TRIG_PIO_BASE, SONAR_FORWARD_BIT | SONAR_REVERSE_BIT);
	double t = nowUs();
	while (nowUs() - t < TRIG_PULSE_US) { }		// busy wait; usleep is too coarse
	m_map->RegisterWrite(SONAR_TRIG_PIO_BASE, 0);
	lastPingUs = nowUs();

	// Time the rising and falling edge of each ECHO line
	const int bits[2] = { SONAR_FORWARD_BIT, SONAR_REVERSE_BIT };
	double rise[2] = { -1.0, -1.0 };
	double fall[2] = { -1.0, -1.0 };
	while (true) {
		double now = nowUs();
		if (now - lastPingUs > ECHO_TIMEOUT_US) break;

		int echo = m_map->RegisterRead(SONAR_ECHO_PIO_BASE);
		for (int k = 0; k < 2; k++) {
			if (rise[k] < 0 && (echo & bits[k])) {
				rise[k] = now;
			} else if (rise[k] >= 0 && fall[k] < 0 && !(echo & bits[k])) {
				fall[k] = now;
			}
		}
		if (fall[0] >= 0 && fall[1] >= 0) break;	// both measured
	}

	forwardCm = pulseToCm(rise[0], fall[0]);
	reverseCm = pulseToCm(rise[1], fall[1]);
}

/**
 * Convert one sample on the given ADC channel
 * @return 12-bit reading, or the mid-scale value if the ADC never finished
 */
static int readAdc(MMap *m_map, int channel) {
	m_map->RegisterWrite(ADC_LTC2308_BASE + ADC_DATA_REG, 1);						// one sample
	m_map->RegisterWrite(ADC_LTC2308_BASE + ADC_CMD_REG, (channel << 1) | 0x0);
	m_map->RegisterWrite(ADC_LTC2308_BASE + ADC_CMD_REG, (channel << 1) | 0x1);	// start
	m_map->RegisterWrite(ADC_LTC2308_BASE + ADC_CMD_REG, (channel << 1) | 0x0);

	for (int i = 0; i < ADC_TIMEOUT; i++) {
		if (m_map->RegisterRead(ADC_LTC2308_BASE + ADC_CMD_REG) & 0x1) {			// done
			return m_map->RegisterRead(ADC_LTC2308_BASE + ADC_DATA_REG) & ADC_MAX;
		}
	}
	return ADC_MAX / 2;		// treat a stuck ADC as a centered stick so the robot stays put
}

// Map a raw reading to [-1, 1] around its center, with a deadzone
static float normalizeAxis(int raw, int center) {
	float span = (raw >= center) ? (float)(ADC_MAX - center) : (float)center;
	if (span <= 0) return 0.0f;
	float v = clampf((float)(raw - center) / span, -1.0f, 1.0f);
	if (v > -JOY_DEADZONE && v < JOY_DEADZONE) return 0.0f;
	return v;
}

// Record the resting position of both axes as their centers; call with the stick untouched
static void calibrateJoystick(MMap *m_map) {
	joyCenterX = readAdc(m_map, JOY_X_CHANNEL);
	joyCenterY = readAdc(m_map, JOY_Y_CHANNEL);
	cout << "Joystick center: x=" << joyCenterX << " y=" << joyCenterY << endl;
}

/**
 * Save joystick x and y
 * @param x	turn command, positive = turn right (clockwise)
 * @param y	drive command, positive = forward
 */
static void readJoystick(MMap *m_map, float &x, float &y) {
	x = normalizeAxis(readAdc(m_map, JOY_X_CHANNEL), joyCenterX);
	y = normalizeAxis(readAdc(m_map, JOY_Y_CHANNEL), joyCenterY);
	if (JOY_INVERT_X) x = -x;
	if (JOY_INVERT_Y) y = -y;
}

// +1 for left legs, -1 for right legs; used to split a turn between the sides
static float sideSign(int leg) {
	return (leg >= LEFT_FRONT) ? 1.0f : -1.0f;
}

// Block until every leg in the group finishes its current move
static void waitForLegs(const int *group, int count) {
	bool ready = false;
	while (!ready) {
		ready = true;
		for (int i = 0; i < count; i++) {
			if (!legs[group[i]]->IsReady()) { ready = false; break; }
		}
		if (!ready) usleep(POLL_US);
	}
}

// Set the same speed on all 3 joints of a leg
static void setLegSpeed(SpiderLeg *leg, int speed) {
	for (int joint = 0; joint < SpiderLeg::JOINT_NUM; joint++) {
		leg->SetSpeed((SpiderLeg::JOINT_ID)joint, speed);
	}
}

// Enable one leg, then pause so all 18 servos do not snap to center at the same instant
static SpiderLeg *bringUpLeg(MMap *m_map, int leg) {
	int hipID = 3 * leg;
	cout << "Enabling " << LEG_NAMES[leg] << " leg (motors " << hipID << "-" << hipID + 2 << ")..." << endl;
	SpiderLeg *l = new SpiderLeg(m_map, hipID, hipID + 1, hipID + 2);
	setLegSpeed(l, LEG_SPEED);
	usleep(LEG_POWERUP_US);
	return l;
}

// All knees at the stance angle with the hips and ankles centered
static void stand(void) {
	for (int i = 0; i < LEG_NUM; i++) {
		legs[i]->MoveJoint(SpiderLeg::Hip, 0.0f);
		legs[i]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
		legs[i]->MoveJoint(SpiderLeg::Ankle, 0.0f);
	}
	waitForLegs(ALL_LEGS, LEG_NUM);
}

/**
 * One cycle of one tripod: lift, swing forward, lower, sweep back
 * @param group		the 3 legs of the tripod
 * @param hipSwing	hip swing per leg (indexed by leg); negative swings backward
 */
static void LegStep(const int *group, const float *hipSwing) {

	// Lift the foot: knee and ankle together
	for (int i = 0; i < 3; i++) {
		legs[group[i]]->MoveJoint(SpiderLeg::Knee, LIFT_KNEE);
		legs[group[i]]->MoveJoint(SpiderLeg::Ankle, LIFT_ANKLE);
	}
	waitForLegs(group, 3);

	// Swing while the foot is off the ground
	for (int i = 0; i < 3; i++) {
		legs[group[i]]->MoveJoint(SpiderLeg::Hip, hipSwing[group[i]]);
	}
	waitForLegs(group, 3);

	// Lower the foot back to the stance height
	for (int i = 0; i < 3; i++) {
		legs[group[i]]->MoveJoint(SpiderLeg::Knee, STANCE_KNEE);
		legs[group[i]]->MoveJoint(SpiderLeg::Ankle, 0.0f);
	}
	waitForLegs(group, 3);

	// Sweep back with the foot down; this stroke is what moves the body
	for (int i = 0; i < 3; i++) {
		legs[group[i]]->MoveJoint(SpiderLeg::Hip, -hipSwing[group[i]]);
	}
	waitForLegs(group, 3);
}

/**
 * One-step motion algorithm based on joystick x and y.
 * Each leg's hip swing mixes the drive and turn commands, like tank steering:
 * turning right drives the left legs forward and the right legs backward.
 *
 * @param forward	[-1, 1], positive walks forward
 * @param turn		[-1, 1], positive turns right (clockwise)
 */
static void step(float forward, float turn) {
	forward = clampf(forward, -1.0f, 1.0f);
	turn    = clampf(turn, -1.0f, 1.0f);
	if (forward == 0.0f && turn == 0.0f) return;

	float hipSwing[LEG_NUM];
	for (int i = 0; i < LEG_NUM; i++) {
		hipSwing[i] = HIP_SWING * clampf(forward + sideSign(i) * turn, -1.0f, 1.0f);
	}

	LegStep(TRIPOD_A, hipSwing);
	LegStep(TRIPOD_B, hipSwing);

	// Dead-reckon the heading from the turn that was actually applied after clamping
	float effectiveTurn = (hipSwing[LEFT_FRONT] - hipSwing[RIGHT_FRONT]) / (2.0f * HIP_SWING);
	heading += effectiveTurn * TURN_DEG_PER_STEP;
}

// Rotate in place by the smallest amount the gait allows; positive = clockwise
static void turnStep(int direction) {
	step(0.0f, (direction >= 0) ? MIN_TURN : -MIN_TURN);
}

/**
 * rotate_to: turn in place by the given number of degrees.
 *   gather initial heading, target = initial + degrees,
 *   while |heading - target| > tolerance: rotate min amount toward target
 *
 * @param degrees	relative turn, positive = clockwise
 */
static void rotateTo(float degrees) {
	float target = heading + degrees;
	for (int n = 0; n < MAX_TURN_STEPS && fabsf(heading - target) > HEADING_TOLERANCE; n++) {
		turnStep((target > heading) ? 1 : -1);
	}
	// The final turn step leaves the hips swept back; square up before the next move
	stand();
}

/**
 * Find the set of 3 adjacent values with the highest average.
 * The 24 slices cover a full circle, so the window wraps around the ends.
 * Ties go to the lowest center index.
 * @return the center index of the best window
 */
static int findOpenDirection(const float *dist, int size) {
	int best = 0;
	float bestAvg = -1.0f;
	for (int c = 0; c < size; c++) {
		float avg = (dist[(c + size - 1) % size] + dist[c] + dist[(c + 1) % size]) / 3.0f;
		if (avg > bestAvg) {	// strict > keeps the lowest index on a tie
			bestAvg = avg;
			best = c;
		}
	}
	cout << "Most open direction: slice " << best << " (" << best * SCAN_STEP_DEG
	     << " deg), average " << bestAvg << " cm" << endl;
	return best;
}

/**
 * hcsr04 scanning function:
 *   for i in 0..11: forward reading -> slot i, reverse reading -> slot 12+i, rotate 15 deg
 *   find the most open 3-slice window, then rotate to index * 15 degrees.
 *
 * Slot k is the direction k * 15 degrees clockwise from where the scan started.
 * The reverse sensor points 180 degrees away, so its reading at step i is slot 12+i.
 * The scan itself turns the robot ~180 degrees, so the final turn is measured
 * from the scan's starting heading, not from wherever the robot ended up.
 */
static void scanAndTurn(MMap *m_map, LEDControl *pio) {
	pio->Write1Led(LED_WALK, 0);
	pio->Write1Led(LED_SCAN, 1);
	cout << "Obstacle ahead, scanning..." << endl;

	float dist[SCAN_SIZE];
	float scanStart = heading;
	stand();

	for (int i = 0; i < SCAN_STEPS && !stopRequested(pio); i++) {
		float fwd, rev;
		gatherSonar(m_map, fwd, rev);
		dist[i]              = fwd;
		dist[SCAN_STEPS + i] = rev;
		cout << "  " << i * SCAN_STEP_DEG << " deg: " << fwd << " cm, "
		     << (SCAN_STEPS + i) * SCAN_STEP_DEG << " deg: " << rev << " cm" << endl;
		rotateTo(SCAN_STEP_DEG);
	}
	if (stopRequested(pio)) return;

	int index = findOpenDirection(dist, SCAN_SIZE);
	float turn = wrap180(scanStart + index * SCAN_STEP_DEG - heading);
	cout << "Turning " << turn << " deg" << endl;
	rotateTo(turn);

	pio->Write1Led(LED_SCAN, 0);
}

int main(int argc, char *argv[]){

	cout << "\nProgram Starting...! (build " << __DATE__ << " " << __TIME__ << ")" << endl;

	// Nothing has touched the hardware yet; no PWM register is written until Enter is pressed
	cout << "Hold the spider off the table, center the joystick, then press Enter to enable the servos." << endl;
	cin.ignore(10000, '\n');

	signal(SIGINT, onSigint);

	// Create necessary class objects
	MMap *m_map = new MMap();
	LEDControl *pio = new LEDControl(m_map);
	m_map->RegisterWrite(SONAR_TRIG_PIO_BASE, 0);	// both sonar TRIG lines start low
	calibrateJoystick(m_map);
	for (int i = 0; i < LEG_NUM; i++) {
		legs[i] = bringUpLeg(m_map, i);
	}
	stand();

	cout << "Set the spider down, then press KEY0 to start. Hold KEY1 to stop." << endl;
	while (!pio->ReadButton(0) && !g_stop) {
		usleep(10000);
	}

	while (!stopRequested(pio)) {
		// Drive with the joystick until something is in front of the robot
		pio->Write1Led(LED_WALK, 1);
		while (!stopRequested(pio)) {
			float fwd, rev;
			gatherSonar(m_map, fwd, rev);
			if (fwd < OBSTACLE_CM) break;

			float x, y;
			readJoystick(m_map, x, y);
			if (x == 0.0f && y == 0.0f) {
				usleep(IDLE_US);
				continue;
			}
			step(y, x);
		}
		if (stopRequested(pio)) break;

		scanAndTurn(m_map, pio);
	}

	cout << "Stopping..." << endl;
	pio->WriteAllLeds(0);
	for (int i = 0; i < LEG_NUM; i++) {
		legs[i]->Reset();
	}
	waitForLegs(ALL_LEGS, LEG_NUM);

	// delete dynamic objects
	for (int i = 0; i < LEG_NUM; i++) {
		delete legs[i];
	}
	delete pio;
	delete m_map;
	cout << "Terminating..." << endl;
	return 0;
}
