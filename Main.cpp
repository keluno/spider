/**
 * @file   Main.cpp
 * @brief  Whole-robot movement test for the Terasic Spider
 *
 * No joystick yet, so the keyboard (the terminal running this program, e.g. over
 * SSH or the serial console) stands in for it. One keypress, no Enter:
 *   w   step forward
 *   s   step backward
 *   a   turn left
 *   d   turn right
 *   r   reset to Stand() (no power cycle needed)
 *   q   stand and quit (Ctrl-C also quits cleanly)
 *   Start-up: any key (robot held) = Init, any key again (robot on floor) = Standup
 *
 * Keys pressed while a step is running are discarded, so holding a key down
 * does not queue up steps that keep going after it is released.
 *
 * Every step goes through Movement::Step(x, y), the same call the joystick
 * will use, so swapping in the real joystick only replaces keyToInput().
 */

#include <iostream>
#include <signal.h>
#include <termios.h>
#include <unistd.h>
#include "MMap.h"
#include "Movement.h"

using namespace std;

static const char KEY_FORWARD  = 'w';
static const char KEY_BACKWARD = 's';
static const char KEY_LEFT     = 'a';
static const char KEY_RIGHT    = 'd';
static const char KEY_RESET    = 'r';
static const char KEY_QUIT     = 'q';
static const char KEY_NONE     = 0;		// returned when the read was interrupted (Ctrl-C)

/* ---------- terminal: single keypress, no echo ---------- */

static struct termios g_savedTerm;
static bool g_termRaw = false;
static volatile sig_atomic_t g_quit = 0;

static void onSigint(int) {
	g_quit = 1;		// main loop stands, disables the servos and exits
}

// Deliver each key as it is pressed, without Enter and without echoing it
static void keyboardRaw(void) {
	if (tcgetattr(STDIN_FILENO, &g_savedTerm) != 0) return;	// not a terminal
	struct termios raw = g_savedTerm;
	raw.c_lflag &= ~(ICANON | ECHO);	// ISIG stays on, so Ctrl-C still sends SIGINT
	raw.c_cc[VMIN]  = 1;
	raw.c_cc[VTIME] = 0;
	g_termRaw = (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0);
}

static void keyboardRestore(void) {
	if (g_termRaw) tcsetattr(STDIN_FILENO, TCSANOW, &g_savedTerm);
	g_termRaw = false;
}

// Throw away keys typed while the robot was busy
static void keyboardFlush(void) {
	tcflush(STDIN_FILENO, TCIFLUSH);
}

// Block until a key is pressed. Returns KEY_NONE on Ctrl-C or end of input.
static char readKey(void) {
	char c;
	if (g_quit) return KEY_NONE;
	if (read(STDIN_FILENO, &c, 1) != 1) {
		g_quit = 1;		// EINTR from Ctrl-C, or stdin closed
		return KEY_NONE;
	}
	return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;	// accept caps lock
}

// Key -> joystick-style (x, y) in [-1, 1]. Returns false for a non-movement key.
static bool keyToInput(char key, float *x, float *y, const char **name) {
	switch (key) {
	case KEY_FORWARD:  *x =  0.0f; *y =  1.0f; *name = "forward";    return true;
	case KEY_BACKWARD: *x =  0.0f; *y = -1.0f; *name = "backward";   return true;
	case KEY_LEFT:     *x = -1.0f; *y =  0.0f; *name = "turn left";  return true;
	case KEY_RIGHT:    *x =  1.0f; *y =  0.0f; *name = "turn right"; return true;
	default: return false;
	}
}

static void shutdown(Movement *body, MMap *m_map) {
	delete body;	// disables all 18 PWM outputs
	delete m_map;
	keyboardRestore();
}

int main() {
	cout << "\nProgram Starting...!" << endl;

	MMap *m_map = new MMap();
	if (!m_map->isMapped()) {
		cout << "Memory map failed (run as root). Terminating..." << endl;
		delete m_map;
		return 1;
	}
	Movement *body = new Movement(m_map);

	// No SA_RESTART: Ctrl-C interrupts a blocking read() so the program can exit cleanly
	struct sigaction sa = {};
	sa.sa_handler = onSigint;
	sigemptyset(&sa.sa_mask);
	sigaction(SIGINT, &sa, NULL);
	keyboardRaw();

	// Servos stay disabled (limp) until the operator is holding the robot
	cout << "Hold the spider off the ground, then press any key to enable the servos." << endl;
	if (readKey() == KEY_NONE) { shutdown(body, m_map); return 0; }
	cout << "Init: enabling servos one at a time..." << endl;
	if (!body->Init()) {
		cout << "Init failed: a servo never reported ready. Terminating..." << endl;
		shutdown(body, m_map);
		return 1;
	}

	keyboardFlush();
	cout << "Set the spider down on the floor, then press any key to stand up." << endl;
	if (readKey() == KEY_NONE) { shutdown(body, m_map); return 0; }
	cout << "Standing up..." << endl;
	if (!body->Standup()) {
		cout << "Standup failed: a servo never reported ready. Terminating..." << endl;
		shutdown(body, m_map);
		return 1;
	}

	keyboardFlush();
	cout << "w fwd, s back, a left, d right, r reset to Stand, q quit." << endl;
	int steps = 0;
	while (!g_quit) {
		char key = readKey();
		if (key == KEY_NONE || key == KEY_QUIT) break;

		if (key == KEY_RESET) {
			cout << "Reset: Stand" << endl;
			body->Stand();
		} else {
			float x, y;
			const char *name;
			if (!keyToInput(key, &x, &y, &name)) continue;	// ignore other keys
			cout << "Step " << ++steps << ": " << name << endl;
			body->Step(x, y);
		}
		keyboardFlush();	// drop keys (and auto-repeat) typed during the move
	}

	cout << "Standing, then disabling servos..." << endl;
	body->Stand();
	shutdown(body, m_map);
	cout << "Terminating..." << endl;
	return 0;
}
