 /**
 * @file   Motor.cpp
 * @Author Kailin Downey (downey.k@northeastern.edu)
 * @date   Modified on: 11/23/2026
 * @brief  Process an RC Serco motor in the Terasic Spider
 *
 * Implements the Motor class that provides functions to operate
 * on the various rc servos on the Terasic Spider robot
 */
 
#include "Motor.h"
#include "RegisterMap.h"
#include <math.h>
#include <iostream>
#include <unistd.h>
#include "SpiderUtils.h"
using namespace std;

// Local constants; the PWM, speed and angle limits are macros in Motor.h
static const int        FIRST_LEFT_MOTOR_ID = 9;     // IDs 0-8 are right legs, 9-17 are left legs
static const uint32_t   READY_BIT_MASK      = 0x1;
static const useconds_t READY_POLL_US       = 1000;  // 1 ms between Servo Ready checks
static const float      TICKS_PER_DEGREE    = (float)(PWM_MAX - PWM_MIN) / (float)(DEGREE_MAX - DEGREE_MIN);  // 100000/180

/*
*	Constructor sets up the specified servo but leaves its PWM output OFF,
*	so creating the object never moves the leg. Call Enable() to start it.
*/
Motor::Motor(MMap* mio, int MonotrID)
{
	m_nMotorID = MonotrID;		// Motor ID (0-17) specifies rc servo to test
	motor_angle = 0.0;			// Angle [-90 to 90] degrees. Not valid until Enable()
	motor_speed = DELAY_MAX; 	// Actual delay in cycles. Higher delay ==> slow speed
	mmio = mio;					// Memory map object for register access
	m_enabled = false;

	// Setup the PWM period and default speed; abort = 1 keeps the output disabled.
	// The duty cycle is not written until Enable() knows the angle to start at.
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 1);	// disable PWM signal
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_TOTAL_DUR), PWM_PERIOD);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ADJ_SPEED), motor_speed);
}

/**
*	Destructor
*/
Motor::~Motor() {
	// Stop sending PWM
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 1);	// Disable PWM signal
}

/**
 * Puts the motor into the neutral, angle 0 position by
 * calling the specific function Move(...).
 */
void Motor::Reset(void){
	Move(0.0f);
}

/**
 * @return true when this motor is prepared to receive
 * a new SetSpeed or Move method call; otherwise false.
*/
bool Motor::IsReady(void)
{
	// A disabled servo is not moving; don't rely on what the status bit reads while off
	if (!m_enabled) return true;

	// A read at the Servo Adjust Delay offset returns the status; LSB = 1 means done moving
	int status = mmio->RegisterRead(szPWM_Base[m_nMotorID] + REG_ADJ_STATUS);
	return (status & READY_BIT_MASK) == READY_BIT_MASK;
}

/**
 *	Check the current motor angle
 */
float Motor::GetfAngle(void)
{
	// Caller-side angle; the right-side negation is applied only in Move()
	return motor_angle;
}

/**
 * Compute an appropriate delay value based on the given speed.
 * @param speed - a number between SPEED_MIN and SPEED_MAX,
 * Limit the angle to SPEED_MAX or SPEED_MIN if out of bounds
 * Compute motor_speed with your algorithm before writing to register
 */
void Motor::SetSpeed(int speed)
{
	if (speed < SPEED_MIN) speed = SPEED_MIN;
	if (speed > SPEED_MAX) speed = SPEED_MAX;

	// Never change the delay while the servo is moving
	waitReady();

	// Pre-lab 2: delay = 1700 - 7*speed (speed 0 -> 1700 cycles, speed 100 -> 1000 cycles)
	motor_speed = DELAY_MAX - ((DELAY_MAX - DELAY_MIN) * speed) / (SPEED_MAX - SPEED_MIN);

	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ADJ_SPEED), motor_speed);
}

/**
 *	Return the current motor speed
 */
uint32_t Motor::GetSpeed(void)
{
	// Returns the programmed delay in clock cycles (1000-1700), as stored by the constructor
	return motor_speed;
}

/**
 *	Move motor to the specified angle (DEGREE_MIN..DEGREE_MAX, clamped),
 *	after the previous move has finished.
 */
void Motor::Move(float fAngle) {
	// A servo that was never enabled starts at this angle instead
	if (!m_enabled) {
		Enable(fAngle);
		return;
	}

	// Never change the duty cycle while the servo is moving
	waitReady();

	writeAngle(fAngle);
}

/**
 *	Start the PWM output with the servo commanded to fAngle. The duty cycle is
 *	written while the output is still off, so the first pulse is already fAngle.
 */
void Motor::Enable(float fAngle) {
	writeAngle(fAngle);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 0);	// wake up mode
	m_enabled = true;
}

bool Motor::IsEnabled(void) {
	return m_enabled;
}

/**
 *	Wait until IsReady(), polling every READY_POLL_US.
 *	@return false if MOTOR_READY_TIMEOUT_US passed first (the caller carries on)
 */
bool Motor::waitReady(void) {
	uint64_t start = nowMicros();
	while (!IsReady()) {
		if (timedOut(start, MOTOR_READY_TIMEOUT_US)) {
			cout << "Motor " << m_nMotorID << ": ready timeout" << endl;
			return false;
		}
		usleep(READY_POLL_US);
	}
	return true;
}

/**
 *	Write fAngle to the servo.
 *  Limit the angle to DEGREE_MAX or DEGREE_MIN if out of bounds
 *  If angle = -0.0 then set it to 0.0
 *  If controlling right side motors, set fAngle = -fAngle
 *  Compute PWM duty cycle with your algorithm before writing to register
 */
void Motor::writeAngle(float fAngle) {
	if (fAngle < DEGREE_MIN) fAngle = DEGREE_MIN;
	if (fAngle > DEGREE_MAX) fAngle = DEGREE_MAX;

	// -0.0 == 0.0 is true, so this replaces -0.0 with +0.0
	if (fAngle == 0.0f) fAngle = 0.0f;

	motor_angle = fAngle;

	// Right-side servos are mounted mirrored, so negate for the hardware only
	float hwAngle = fAngle;
	if (m_nMotorID < FIRST_LEFT_MOTOR_ID) {
		hwAngle = -hwAngle;
		if (hwAngle == 0.0f) hwAngle = 0.0f;
	}

	// Pre-lab 1: duty = 25000 + (angle + 90) * 100000/180, rounded to the nearest tick
	float duty = PWM_MIN + (hwAngle - DEGREE_MIN) * TICKS_PER_DEGREE;
	uint32_t duty_cycle = (uint32_t)roundf(duty);

	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_HIGH_DUR), duty_cycle);
}
