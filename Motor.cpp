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
// Longest legal move: full range at the slowest delay = 100000 * 1700 cycles / 50 MHz = 3.4 s
static const useconds_t READY_TIMEOUT_US    = 5000000;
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
	no_ready_bit = false;
	
	// The FPGA remembers the last duty cycle from the previous run (usually the standing
	// pose) and ramps from it to any new target. If the output were turned on now, the
	// servo would first jump to that old pose. So with the output OFF, move the FPGA's
	// duty cycle to initAngle at the fastest delay; Enable() then turns the output on.
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 1);	// output off
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_TOTAL_DUR), PWM_PERIOD);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ADJ_SPEED), DELAY_MIN);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_HIGH_DUR), AngleToDuty(motor_angle));
}

/**
 * Turn the PWM output on. Waits (silently, at most ~2.5 s, the longest ramp at the
 * fastest delay) for the FPGA to reach the starting duty cycle first, so the very first
 * pulse the servo receives is initAngle. Then restores the slow default speed.
 */
void Motor::Enable(void)
{
	// If one servo's ramp never finished while its output was off, the FPGA does not ramp
	// while off; skip the wait for the rest so start-up does not take 18 x 2.5 s.
	static bool rampsWhileOff = true;
	useconds_t waited = 0;
	while (rampsWhileOff && !IsReady()) {
		if (waited >= 2500000) { rampsWhileOff = false; break; }
		usleep(READY_POLL_US);
		waited += READY_POLL_US;
	}
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ADJ_SPEED), motor_speed);
	mmio->RegisterWrite((szPWM_Base[m_nMotorID] + REG_ABORT), 0);	// output on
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
	if (no_ready_bit) return true;	// stopped reporting; do not hang the program on it
	// A read at the Servo Adjust Delay offset returns the status; LSB = 1 means done moving
	int status = mmio->RegisterRead(szPWM_Base[m_nMotorID] + REG_ADJ_STATUS);
	return (status & READY_BIT_MASK) == READY_BIT_MASK;
}

/**
 * Wait until this servo reports ready. If it never does (servo power off, FPGA not
 * programmed, wiring), print a warning once and stop waiting on it, instead of
 * hanging the whole program silently.
 */
bool Motor::WaitReady(void)
{
	useconds_t waited = 0;
	while (!IsReady()) {
		if (waited >= READY_TIMEOUT_US) {
			int status = mmio->RegisterRead(szPWM_Base[m_nMotorID] + REG_ADJ_STATUS);
			cout << "WARNING: motor " << m_nMotorID << " never reported ready (status register = 0x"
			     << hex << status << dec << "). Check the 12 V servo power, the motor's cable, and"
			     << " that the FPGA was programmed at boot. No longer waiting on this motor." << endl;
			no_ready_bit = true;
			return false;
		}
		usleep(READY_POLL_US);
		waited += READY_POLL_US;
	}
	return true;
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
	WaitReady();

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
	WaitReady();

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