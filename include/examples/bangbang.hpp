/*
========== PURPOSE ==========
uses a bang bang controller to bring the right wheel angle to be
the same as the left wheel angle
*/

#include "Constants.hpp"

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

    int motorSpeed = Drivers::Motors::MAX_POWER / 20;
    float epsilon = 0.1f;

    while (true) {
        auto const [leftWheelAngle, rightWheelAngle] = encoders.data();

        float const error = std::remainder(leftWheelAngle - rightWheelAngle, 2.0f * Constants::PI);
        std::printf(">error:%f\n", error);

        if (error < -epsilon) motors.right().spin(motorSpeed);
        else if (error > epsilon) motors.right().spin(-motorSpeed);
        else motors.right().spin(0);

        sleep_ms(static_cast<unsigned>(deltaTime * 1000.0f));
    }
}
