/*
 * Line Following Robot - Raspberry Pi (C++)
 *
 * Same hardware as the C version:
 *   - 3x IR line sensors (digital out): LEFT, CENTER, RIGHT
 *   - L298N dual H-bridge motor driver, 2x DC gear motors
 *
 * This version uses a small PID controller on a computed "error" value
 * derived from the three sensors, giving smoother steering than pure
 * bang-bang control.
 *
 * Library: pigpio (http://abyz.me.uk/rpi/pigpio/)
 * Build:   g++ -std=c++17 LineFollower.cpp -o line_follower -lpigpio -lpthread
 * Run:     sudo ./line_follower
 */

#include <pigpio.h>
#include <csignal>
#include <cstdio>
#include <algorithm>

namespace {
    volatile std::sig_atomic_t g_running = 1;

    void handleSigint(int) {
        g_running = 0;
    }
}

class Motor {
public:
    Motor(int in1, int in2, int enable)
        : in1_(in1), in2_(in2), enable_(enable) {}

    void setup() const {
        gpioSetMode(in1_, PI_OUTPUT);
        gpioSetMode(in2_, PI_OUTPUT);
        gpioSetMode(enable_, PI_OUTPUT);
        gpioSetPWMrange(enable_, 255);
    }

    // speed: -255..255, negative = reverse
    void drive(int speed) const {
        speed = std::clamp(speed, -255, 255);
        bool forward = speed >= 0;
        gpioWrite(in1_, forward ? 1 : 0);
        gpioWrite(in2_, forward ? 0 : 1);
        gpioPWM(enable_, std::abs(speed));
    }

    void stop() const {
        gpioWrite(in1_, 0);
        gpioWrite(in2_, 0);
        gpioPWM(enable_, 0);
    }

private:
    int in1_;
    int in2_;
    int enable_;
};

class IrSensorArray {
public:
    IrSensorArray(int leftPin, int centerPin, int rightPin, int activeLevel = 1)
        : leftPin_(leftPin), centerPin_(centerPin), rightPin_(rightPin),
          activeLevel_(activeLevel) {}

    void setup() const {
        gpioSetMode(leftPin_, PI_INPUT);
        gpioSetMode(centerPin_, PI_INPUT);
        gpioSetMode(rightPin_, PI_INPUT);
    }

    struct Reading {
        bool left;
        bool center;
        bool right;
        bool lineDetected() const { return left || center || right; }
    };

    Reading read() const {
        return {
            gpioRead(leftPin_) == activeLevel_,
            gpioRead(centerPin_) == activeLevel_,
            gpioRead(rightPin_) == activeLevel_
        };
    }

    // Maps sensor pattern to a signed error term for the PID loop.
    // Negative = line is to the left, positive = line is to the right.
    static double errorFromReading(const Reading& r) {
        if (r.center && !r.left && !r.right)  return 0.0;
        if (r.left && !r.center && !r.right)  return -1.0;
        if (r.right && !r.center && !r.left)  return 1.0;
        if (r.left && r.center && !r.right)   return -0.5;
        if (r.right && r.center && !r.left)   return 0.5;
        return 0.0; // line lost or all sensors active - hold last course
    }

private:
    int leftPin_;
    int centerPin_;
    int rightPin_;
    int activeLevel_;
};

class PidController {
public:
    PidController(double kp, double ki, double kd)
        : kp_(kp), ki_(ki), kd_(kd) {}

    double compute(double error) {
        integral_ += error;
        double derivative = error - lastError_;
        lastError_ = error;
        return (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    }

    void reset() {
        integral_ = 0.0;
        lastError_ = 0.0;
    }

private:
    double kp_;
    double ki_;
    double kd_;
    double integral_ = 0.0;
    double lastError_ = 0.0;
};

class LineFollowerRobot {
public:
    LineFollowerRobot()
        : sensors_(17, 27, 22),
          leftMotor_(23, 24, 12),
          rightMotor_(5, 6, 13),
          pid_(60.0, 0.0, 30.0) {}

    bool init() {
        if (gpioInitialise() < 0) {
            std::fprintf(stderr, "pigpio initialisation failed\n");
            return false;
        }
        sensors_.setup();
        leftMotor_.setup();
        rightMotor_.setup();
        return true;
    }

    void run() {
        std::printf("Line follower started. Press Ctrl+C to stop.\n");

        while (g_running) {
            auto reading = sensors_.read();

            if (!reading.lineDetected()) {
                leftMotor_.stop();
                rightMotor_.stop();
                gpioDelay(20000);
                continue;
            }

            double error = IrSensorArray::errorFromReading(reading);
            double correction = pid_.compute(error);

            int leftSpeed  = static_cast<int>(kBaseSpeed - correction);
            int rightSpeed = static_cast<int>(kBaseSpeed + correction);

            leftMotor_.drive(leftSpeed);
            rightMotor_.drive(rightSpeed);

            gpioDelay(20000); // 20ms control loop
        }

        std::printf("\nStopping motors and cleaning up.\n");
        leftMotor_.stop();
        rightMotor_.stop();
        gpioTerminate();
    }

private:
    static constexpr int kBaseSpeed = 150;

    IrSensorArray sensors_;
    Motor leftMotor_;
    Motor rightMotor_;
    PidController pid_;
};

int main() {
    std::signal(SIGINT, handleSigint);

    LineFollowerRobot robot;
    if (!robot.init()) {
        return EXIT_FAILURE;
    }

    robot.run();
    return EXIT_SUCCESS;
}
