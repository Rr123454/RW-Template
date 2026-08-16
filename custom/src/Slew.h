

#include <cmath>
#include <algorithm>

class SnapSlew {
private:
    double current_out;
    double accel_step;
    double decel_step;
    double safe_jump; // The voltage we can instantly jump to without tipping

public:
    // Constructor
    // accel: acceleration step per loop
    // decel: braking step per loop
    // jump: instant voltage jump to eliminate motor deadband delay (e.g., 4.0 or 5.0)
    SnapSlew(double accel, double decel, double jump) 
        : current_out(0), accel_step(accel), decel_step(decel), safe_jump(jump) {}

    // Calculate the next motor output based on the target
    double calculate(double target) {
        // 1. Instant Start / Direction Change (The "Snap")
        // If we are starting from near zero, instantly jump to the safe voltage to kill delay.
        if (std::abs(current_out) < safe_jump && std::abs(target) >= safe_jump) {
            current_out = (target > 0) ? safe_jump : -safe_jump;
        }

        // 2. Determine if accelerating or braking
        double step = (std::abs(target) > std::abs(current_out)) ? accel_step : decel_step;
        double error = target - current_out;

        // 3. Apply Slew Rate (The smooth ramp)
        if (std::abs(error) > step) {
            current_out += (error > 0) ? step : -step;
        } else {
            current_out = target;
        }

        // 4. Instant Stop 
        // Removes the "coasting" feeling at the very end when the joystick is released
        if (target == 0 && std::abs(current_out) < safe_jump) {
            current_out = 0;
        }

        return current_out;
    }

    // Reset the controller (useful if switching between auton and driver)
    void reset() { 
        current_out = 0; 
    }
};
