# Compiles Spider Robot program

TARGET = spider

CROSS_COMPILE = arm-linux-gnueabihf-
CFLAGS = -g -Wall -std=gnu++11 -MMD -MP -I ${SOCEDS_DEST_ROOT}/ip/altera/hps/altera_hps/hwlib/include
LDFLAGS =  -g -Wall  -lstdc++  -lrt
CC = $(CROSS_COMPILE)g++

all: $(TARGET)

server: server.o
	$(CC) $(LDFLAGS) $^ -o $@

client: client.o
	$(CC) $(LDFLAGS) $^ -o $@

# Stepper.o SonarHead.o left out: scan head disabled
$(TARGET): Main.o MMap.o LEDControl.o Motor.o SpiderLeg.o Movement.o Sonar.o
	$(CC) $(LDFLAGS)  $^ -o $@ 

%.o : %.cpp
	$(CC) $(CFLAGS) -c $< -o $@

# -MMD writes a .d file per object listing the headers it includes, so editing a
# header (e.g. a constant in Movement.h) rebuilds every object that uses it
-include $(wildcard *.d)

.PHONY: clean
clean:
	rm -f $(TARGET) *.a *.o *.d *~
