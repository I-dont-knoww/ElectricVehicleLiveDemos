/*
========== PURPOSE ==========
print out the left and right wheel angles every 0.01 seconds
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

    while (true) {
        // get the wheel angles from the encoders and
        // print them out

        Vec2 const wheelAngles = encoders.data();

        std::printf(">leftAngle:%f\n", wheelAngles.x);
        std::printf(">rightAngle:%f\n", wheelAngles.y);

        sleep_ms(static_cast<uint32_t>(deltaTime * 1000.0f));
    }
}
