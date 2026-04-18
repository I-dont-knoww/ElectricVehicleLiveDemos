/*
========== PURPOSE ==========
calculate and print out the current position and angle of the robot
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

    Vec2 position{ 0.0f, 0.0f };
    Vec2 previousWheelAngles{ encoders.data() };
    float angle = 0.0f;

    while (true) {
        Vec2 const wheelAngles = encoders.data();

        float const leftAngleChange = -std::remainder(wheelAngles.x - previousWheelAngles.x,
                                                      2.0f * Constants::PI);
        float const rightAngleChange = std::remainder(wheelAngles.y - previousWheelAngles.y,
                                                      2.0f * Constants::PI);
        previousWheelAngles = wheelAngles;

        float const leftDistanceChange = leftAngleChange * Chassis::WHEEL_RADIUS;
        float const rightDistanceChange = rightAngleChange * Chassis::WHEEL_RADIUS;

        float const distanceTraveled = (leftDistanceChange + rightDistanceChange) / 2.0f;

        float const angularVelocity = gyroscope.angularVelocity();
        angle += angularVelocity * deltaTime;

        Vec2 const positionChange{ distanceTraveled * std::cos(angle),
                                   distanceTraveled * std::sin(angle) };
        position += positionChange;

        std::printf(">x:%f\n", position.x);
        std::printf(">y:%f\n", position.y);
        std::printf(">theta:%f\n", angle);

        sleep_ms(static_cast<uint32_t>(deltaTime * 1000.0f));
    }
}
