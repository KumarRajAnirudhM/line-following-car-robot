/*
 * Line Following Robot - Raspberry Pi (C)
 *
 * Hardware:
 *   - 3x IR line sensors (digital out): LEFT, CENTER, RIGHT
 *   - L298N dual H-bridge motor driver
 *   - 2x DC gear motors (left, right)
 *
 * Library: pigpio (http://abyz.me.uk/rpi/pigpio/)
 * Build:   gcc line_follower.c -o line_follower -lpigpio -lpthread
 * Run:     sudo ./line_follower
 *
 * Control strategy: simple bang-bang / weighted steering based on which
 * of the three IR sensors detect the line (assumes dark line on light
 * surface, sensor reads HIGH when line is detected - adjust IR_ACTIVE
 * if your sensors are active-low).
 */

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <pigpio.h>

/* ---- GPIO pin assignments (BCM numbering) ---- */
#define SENSOR_LEFT     17
#define SENSOR_CENTER   27
#define SENSOR_RIGHT    22

#define MOTOR_LEFT_IN1  23
#define MOTOR_LEFT_IN2  24
#define MOTOR_LEFT_EN   12   /* PWM capable */

#define MOTOR_RIGHT_IN1 5
#define MOTOR_RIGHT_IN2 6
#define MOTOR_RIGHT_EN  13   /* PWM capable */

#define IR_ACTIVE 1          /* sensor output level that means "line detected" */

#define BASE_SPEED   150     /* 0-255 PWM duty */
#define TURN_SPEED   90

static volatile int running = 1;

static void handle_sigint(int sig) {
    (void)sig;
    running = 0;
}

static void motor_stop(void) {
    gpioWrite(MOTOR_LEFT_IN1, 0);
    gpioWrite(MOTOR_LEFT_IN2, 0);
    gpioWrite(MOTOR_RIGHT_IN1, 0);
    gpioWrite(MOTOR_RIGHT_IN2, 0);
    gpioPWM(MOTOR_LEFT_EN, 0);
    gpioPWM(MOTOR_RIGHT_EN, 0);
}

static void set_left_motor(int speed, int forward) {
    gpioWrite(MOTOR_LEFT_IN1, forward ? 1 : 0);
    gpioWrite(MOTOR_LEFT_IN2, forward ? 0 : 1);
    gpioPWM(MOTOR_LEFT_EN, speed);
}

static void set_right_motor(int speed, int forward) {
    gpioWrite(MOTOR_RIGHT_IN1, forward ? 1 : 0);
    gpioWrite(MOTOR_RIGHT_IN2, forward ? 0 : 1);
    gpioPWM(MOTOR_RIGHT_EN, speed);
}

static void drive_forward(void) {
    set_left_motor(BASE_SPEED, 1);
    set_right_motor(BASE_SPEED, 1);
}

static void turn_left(void) {
    set_left_motor(TURN_SPEED, 0);
    set_right_motor(BASE_SPEED, 1);
}

static void turn_right(void) {
    set_left_motor(BASE_SPEED, 1);
    set_right_motor(TURN_SPEED, 0);
}

static int setup_gpio(void) {
    if (gpioInitialise() < 0) {
        fprintf(stderr, "pigpio initialisation failed\n");
        return -1;
    }

    gpioSetMode(SENSOR_LEFT, PI_INPUT);
    gpioSetMode(SENSOR_CENTER, PI_INPUT);
    gpioSetMode(SENSOR_RIGHT, PI_INPUT);

    gpioSetMode(MOTOR_LEFT_IN1, PI_OUTPUT);
    gpioSetMode(MOTOR_LEFT_IN2, PI_OUTPUT);
    gpioSetMode(MOTOR_LEFT_EN, PI_OUTPUT);
    gpioSetMode(MOTOR_RIGHT_IN1, PI_OUTPUT);
    gpioSetMode(MOTOR_RIGHT_IN2, PI_OUTPUT);
    gpioSetMode(MOTOR_RIGHT_EN, PI_OUTPUT);

    gpioSetPWMrange(MOTOR_LEFT_EN, 255);
    gpioSetPWMrange(MOTOR_RIGHT_EN, 255);

    return 0;
}

int main(void) {
    signal(SIGINT, handle_sigint);

    if (setup_gpio() != 0) {
        return EXIT_FAILURE;
    }

    printf("Line follower started. Press Ctrl+C to stop.\n");

    while (running) {
        int left   = gpioRead(SENSOR_LEFT)   == IR_ACTIVE;
        int center = gpioRead(SENSOR_CENTER) == IR_ACTIVE;
        int right  = gpioRead(SENSOR_RIGHT)  == IR_ACTIVE;

        if (center && !left && !right) {
            /* line centered - go straight */
            drive_forward();
        } else if (left && !right) {
            /* line drifted left - steer left */
            turn_left();
        } else if (right && !left) {
            /* line drifted right - steer right */
            turn_right();
        } else if (!left && !center && !right) {
            /* line lost - stop (could also implement a search routine) */
            motor_stop();
        } else {
            /* intersection or all sensors active - go straight through */
            drive_forward();
        }

        gpioDelay(20000); /* 20ms loop delay */
    }

    printf("\nStopping motors and cleaning up.\n");
    motor_stop();
    gpioTerminate();

    return EXIT_SUCCESS;
}
