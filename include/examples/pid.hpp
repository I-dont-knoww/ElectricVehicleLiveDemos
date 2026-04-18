/*
========== PURPOSE ==========
uses a pid controller to bring the right wheel angle to be the
same as the left wheel angle
*/

#include "Constants.hpp"

#include "control/Controller.hpp"
#include "control/pid/DController.hpp"
#include "control/pid/IController.hpp"
#include "control/pid/PController.hpp"

#include "drivers/Encoders.hpp"
#include "drivers/Gyroscope.hpp"
#include "drivers/LedRGB.hpp"
#include "drivers/Motors.hpp"

#include "state/Radians.hpp"
#include "state/Vector.hpp"

#include "hardware/pio.h"

#include "pico/stdlib.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

// define simpler pid class based off of controller class
class PID : public Controller<PController, IController, DController> {
private:
    using Base = Controller<PController, IController, DController>;

public:
    // set up controller with no bounds on IController, and a filter alpha of 1 for the DController
    PID(float kP, float kI, float kD, float dt)
        : Base{ { kP },
                { kI, std::numeric_limits<float>::min(), std::numeric_limits<float>::max(), dt },
                { kD, 1.0f, dt } } {}

    float update(float error) {
        // technically the controller takes a setpoint and a measurement
        // but calculating the angle error is goofy so we just take an error
        // and pretend the error is the measurement and 0 is the setpoint
        return Base::update(0.0f, error);
    }
};

int main() {
    // allows us to send data to computer from PCB using USB
    stdio_init_all();

    // instantiate drivers
    LedRGB ledRGB{ Pins::LedRGB::RED, Pins::LedRGB::GREEN, Pins::LedRGB::BLUE };

    Motors motors{
        Pins::Motors::LEFT_MOTOR_IN1,     Pins::Motors::LEFT_MOTOR_IN2,
        Pins::Motors::RIGHT_MOTOR_IN1,    Pins::Motors::RIGHT_MOTOR_IN2,
        Pins::Motors::LEFT_MOTOR_CURRENT, Pins::Motors::RIGHT_MOTOR_CURRENT,
    };

    Encoders encoders{
        pio0,
        Pins::Encoders::CS_LEFT,
        Pins::Encoders::CS_RIGHT,
        Pins::Encoders::SCK,
        Pins::Encoders::MISO,
    };

    // constructing IMU driver also calibrates it
    // so we set LED colors before and after construction
    ledRGB.setRGB(Colors::RED);
    Gyroscope gyroscope{
        pio0,
        Pins::Gyroscope::CS,
        Pins::Gyroscope::SCK,
        Pins::Gyroscope::MISO,
        Pins::Gyroscope::MOSI,
        Pins::Gyroscope::INT,
    };
    ledRGB.setRGB(Colors::GREEN);

    constexpr static float deltaTime = 0.01f;

    PID pid{ 5000.0f, 0.0f, 0.0f, deltaTime };

    while (true) {
        auto const [leftWheelAngle, rightWheelAngle] = encoders.data();

        float const error = std::remainder(leftWheelAngle - rightWheelAngle, 2.0f * Constants::PI);
        std::printf(">error:%f\n", error);

        float const power = pid.update(error);
        motors.right().spin(power);

        sleep_ms(static_cast<unsigned>(deltaTime * 1000.0f));
    }
}
