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
using namespace std;

// Local constants; the PWM, speed and angle limits are macros in Motor.h
static const int        FIRST_LEFT_MOTOR_ID = 9;     // IDs 0-8 are right legs, 9-17 are left legs
static const uint32_t   READY_BIT_MASK      = 0x1;
static const useconds_t READY_POLL_US       = 1000;  // 1 ms between Servo Ready checks
static const float      TICKS_PER_DEGREE    = (float)(PWM_MAX - PWM_MIN) / (float)(DEGREE_MAX - DEGREE_MIN);  // 100000/180

/*
*	Constructor initializes the specified servo
*	with defualt values
*/
Motor::Motor(MMap* mio, int MonotrID, float initAngle)
{
	m_nMotorID = MonotrID;		// Motor ID (0-17) specifies rc servo to test
	if (initAngle < DEGREE_MIN) initAngle = DEGREE_MIN;
	if (initAngle > DEGREE_MAX) initAngle = DEGREE_MAX;
	motor_angle = initAngle;	// Angle [-90 to 90] degrees the servo starts at
	motor_speed = DELAY_MAX; 	// Actual delay in cycles. Higher delay ==> slow speed
	mmio = mio;					// Memory map object for register access
	
	// Program period, slowest speed and the starting angle BEFORE enabling the PWM, so the
	// first position the servo sees is initAngle (not 0 degrees followed by a second move)
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_TOTAL_DUR), PWM_PERIOD);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ADJ_SPEED), motor_speed);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_HIGH_DUR), AngleToDuty(motor_angle));
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 0);	// wake up mode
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
	while (!IsReady()) {
		usleep(READY_POLL_US);
	}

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
 *	Move motor to the specified angle. First...
 * @param fAngle - a number between DEGREE_MIN and DEGREE_MAX,
 *  Limit the angle to DEGREE_MAX or DEGREE_MIN if out of bounds
 *  If angle = -0.0 then set it to 0.0
 *  If controlling right side motors, set fAngle = -fAngle
 *  Compute PWM duty cycle with your algorithm before writing to register
 */
void Motor::Move(float fAngle) {
	if (fAngle < DEGREE_MIN) fAngle = DEGREE_MIN;
	if (fAngle > DEGREE_MAX) fAngle = DEGREE_MAX;

	// -0.0 == 0.0 is true, so this replaces -0.0 with +0.0
	if (fAngle == 0.0f) fAngle = 0.0f;

	// Never change the duty cycle while the servo is moving
	while (!IsReady()) {
		usleep(READY_POLL_US);
	}

	motor_angle = fAngle;
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_HIGH_DUR), AngleToDuty(fAngle));
}

/**
 *	Convert a caller-side angle to a PWM duty cycle, mirroring right-side servos
 */
uint32_t Motor::AngleToDuty(float fAngle)
{
	// Right-side servos are mounted mirrored, so negate for the hardware only
	float hwAngle = fAngle;
	if (m_nMotorID < FIRST_LEFT_MOTOR_ID) {
		hwAngle = -hwAngle;
		if (hwAngle == 0.0f) hwAngle = 0.0f;
	}

	// Pre-lab 1: duty = 25000 + (angle + 90) * 100000/180, rounded to the nearest tick
	float duty = PWM_MIN + (hwAngle - DEGREE_MIN) * TICKS_PER_DEGREE;
	return (uint32_t)roundf(duty);
}