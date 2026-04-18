/*
========== PURPOSE ==========
print out the angular velocity and current angle every 0.01 seconds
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

    float currentAngle = 0.0f;
    while (true) {
        // get the angular velocity from gyroscope
        // and integrate it to get the current angle
        // finally, print out both meaurements

        float const angularVelocity = gyroscope.angularVelocity();
        currentAngle += angularVelocity * deltaTime;

        std::printf(">angularVelocity:%f\n", angularVelocity);
        std::printf(">currentAngle:%f\n", currentAngle);

        sleep_ms(static_cast<uint32_t>(deltaTime * 1000.0f));
    }
}
