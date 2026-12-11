#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include <cmath>
#include <cstdint>
#include <mutex>

// ========================================
// TEAM 242E - ROBOT CONFIGURATION
// ========================================
pros::Controller controller(pros::E_CONTROLLER_MASTER);
// Drive motors: blue cartridges (600 RPM)
pros::MotorGroup left_motors({11, 12, 13}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({-7, -8, -9}, pros::MotorGearset::blue);
// Lift motors
pros::Motor lift_motor_left(14);
pros::Motor lift_motor_right(-16);
// IMU and spinning claw
pros::Imu imu(20);
pros::Motor claw(-10);

// ========================================
// CLAW SETTINGS AND STATE MACHINE
// ========================================
// 0 = Intake, 1 = Stopped/Holding, 2 = Releasing, 3 = Waiting
// L1 toggles intake; L2 releases for 1 second, waits 2 seconds,
// then resumes intake. DOWN stops for 5 seconds.
const bool AUTO_CLAW_STOP = true;
const double CLAW_STALL_RPM = 10.0;
const int CLAW_STALL_CURRENT = 1500; // mA
const uint32_t CLAW_STALL_TIME = 250;
const uint32_t CLAW_STARTUP_TIME = 400;
const double LIFT_BOTTOM = 0.1; // motor rotations
int clawState = 1;
uint32_t clawTimer = 0;
bool clawEmergency = false;
uint32_t emergencyStart = 0, emergencyDuration = 0;
uint32_t clawIntakeStart = 0, clawStallStart = 0;
bool clawStalling = false;
bool detectStall = true;
int intakePower = 127;
// Shared claw state is protected because a background task updates it.
pros::Mutex clawMutex;

// ========================================
// LEMLIB DRIVETRAIN AND ODOMETRY
// ========================================
lemlib::Drivetrain drivetrain(&left_motors, &right_motors,
    10, // track width in inches
    lemlib::Omniwheel::NEW_325, // 3.25 inch omnis
    450, // configured drivetrain RPM
    2); // horizontal drift
// Tracking wheels are not currently used. Do not assign another sensor to IMU port 20.
// Odometry uses integrated motor encoders and IMU.
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &imu);
// Lateral PID: kP, kI, kD, anti-windup, small error/time, large error/time, slew
lemlib::ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 20);
// Angular PID: same parameter order, errors in degrees
lemlib::ControllerSettings angular_controller(2, 0, 10, 3, 1, 100, 3, 500, 0);
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

// ========================================
// INTERNAL CLAW CONTROL (not student auton commands)
// ========================================
// Call these internal functions only while holding clawMutex.
void startIntakeLocked(int power, bool automatic) {
    intakePower = power;
    detectStall = automatic;
    clawIntakeStart = pros::millis();
    clawStalling = false;
    clawState = 0;
    claw.move(power);
}
void stopClawLocked() {
    clawState = 1;
    clawStalling = false;
    claw.brake();
}
bool clawObjectDetected() {
    uint32_t now = pros::millis();
    if (now - clawIntakeStart < CLAW_STARTUP_TIME) return false;
    double rpm = std::abs(claw.get_actual_velocity());
    int current = claw.get_current_draw();
    if (!std::isfinite(rpm) || current == PROS_ERR) {
        clawStalling = false;
        return false;
    }
    if (rpm < CLAW_STALL_RPM && current > CLAW_STALL_CURRENT) {
        if (!clawStalling) {
            clawStalling = true;
            clawStallStart = now;
        }
        return now - clawStallStart >= CLAW_STALL_TIME;
    }
    clawStalling = false;
    return false;
}
void emergencyClawStop(int seconds) {
    std::lock_guard<pros::Mutex> lock(clawMutex);
    clawEmergency = true;
    emergencyStart = pros::millis();
    emergencyDuration = seconds * 1000;
    stopClawLocked();
}
// Runs during autonomous and driver control, including while driving.
void updateClaw() {
    std::lock_guard<pros::Mutex> lock(clawMutex);
    if (pros::competition::is_disabled()) {
        stopClawLocked();
        clawEmergency = false;
        return;
    }
    uint32_t now = pros::millis();
    if (clawEmergency) {
        if (now - emergencyStart >= emergencyDuration) clawEmergency = false;
        return; // stay stopped until L1 or L2 is pressed
    }
    if (clawState == 0 && AUTO_CLAW_STOP && detectStall && clawObjectDetected()) {
        stopClawLocked();
    } else if (clawState == 2 && now - clawTimer >= 1000) {
        claw.brake();
        clawState = 3;
        clawTimer = now;
    } else if (clawState == 3 && now - clawTimer >= 2000) {
        startIntakeLocked(127, true);
    }
}

// ========================================
// AUTONOMOUS LIFT HELPERS
// ========================================
// Position = absolute motor rotations; speed = RPM.
// Start the program with the lift physically lowered.
void stopLift() {
    lift_motor_left.brake();
    lift_motor_right.brake();
}
void moveLift(double position, int speed = 50) {
    if (!std::isfinite(position) || position < 0 || speed <= 0) return;
    lift_motor_left.move_absolute(position, speed);
    lift_motor_right.move_absolute(position, speed);
    uint32_t start = pros::millis();
    while (!pros::competition::is_disabled() && pros::millis() - start < 2000) {
        if (std::abs(lift_motor_left.get_position() - position) < 0.03 &&
            std::abs(lift_motor_right.get_position() - position) < 0.03) break;
        pros::delay(20);
    }
    stopLift();
}
void raiseLift(double position, int speed = 50) { moveLift(position, speed); }
void lowerLift(double position = LIFT_BOTTOM, int speed = 50) { moveLift(position, speed); }

// ========================================
// AUTONOMOUS CLAW HELPERS
// ========================================
// Continuous intake without automatic detection; returns immediately.
void intakeClaw(int power = 127) {
    std::lock_guard<pros::Mutex> lock(clawMutex);
    if (!clawEmergency) startIntakeLocked(power, false);
}
// Continuous intake WITH automatic detection; returns immediately.
void intakeClawAuto(int power = 127) {
    std::lock_guard<pros::Mutex> lock(clawMutex);
    if (!clawEmergency) startIntakeLocked(power, true);
}
void stopClaw() {
    std::lock_guard<pros::Mutex> lock(clawMutex);
    stopClawLocked();
}
// Intake until stall detected or timeout (milliseconds), then hold.
void grabClaw(int duration = 2000, int power = 127) {
    intakeClawAuto(power);
    uint32_t start = pros::millis();
    while (!pros::competition::is_disabled() && pros::millis() - start < static_cast<uint32_t>(duration)) {
        { std::lock_guard<pros::Mutex> lock(clawMutex); if (clawState != 0) break; }
        pros::delay(20);
    }
    stopClaw();
}
// Timed outward spin, then hold. Does not automatically restart intake.
void releaseClaw(int duration = 1000, int power = 127) {
    {
        std::lock_guard<pros::Mutex> lock(clawMutex);
        if (clawEmergency) return;
        // State 1 prevents the driver release timer from controlling this command.
        clawState = 1;
        claw.move(-power);
    }
    uint32_t start = pros::millis();
    while (!pros::competition::is_disabled() && pros::millis() - start < static_cast<uint32_t>(duration)) pros::delay(20);
    stopClaw();
}

// ========================================
// INITIALIZATION
// ========================================
void initialize() {
    pros::lcd::initialize();
    chassis.calibrate();
    // COAST: spin freely; BRAKE: actively slow; HOLD: maintain position.
    lift_motor_left.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    lift_motor_right.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    lift_motor_left.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
    lift_motor_right.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
    lift_motor_left.tare_position();
    lift_motor_right.tare_position();
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    stopClaw();
    static pros::Task claw_task([]() { while (true) { updateClaw(); pros::delay(20); } });
    static pros::Task screen_task([]() {
        while (true) {
            auto pose = chassis.getPose();
            pros::lcd::print(0, "X: %.2f", pose.x);
            pros::lcd::print(1, "Y: %.2f", pose.y);
            pros::lcd::print(2, "Theta: %.2f", pose.theta);
            pros::lcd::print(3, "Claw RPM: %.1f", claw.get_actual_velocity());
            pros::lcd::print(4, "Claw mA: %d", claw.get_current_draw());
            int state;
            { std::lock_guard<pros::Mutex> lock(clawMutex); state = clawState; }
            pros::lcd::print(5, "Claw state: %d", state);
            pros::lcd::print(6, "Lift L: %.2f", lift_motor_left.get_position());
            pros::lcd::print(7, "Lift R: %.2f", lift_motor_right.get_position());
            pros::delay(100);
        }
    });
}
void disabled() { stopClaw(); stopLift(); }
void competition_initialize() {}

// ========================================
// AUTONOMOUS - ENABLE ONE TEST AT A TIME
// ========================================
void autonomous() {
    stopClaw();
    chassis.setPose(0, 0, 0);
    // TEST 1: CLAW (enabled)
    grabClaw(2000);
    pros::delay(1000);
    releaseClaw(1000);
    // TEST 2: LIFT
    /*
    raiseLift(0.75, 30);
    pros::delay(500);
    lowerLift(0.5, 30);
    lowerLift();
    */
    // TEST 3: DRIVETRAIN
    /*
    chassis.moveToPoint(0, 24, 3000);
    chassis.waitUntilDone();
    chassis.turnToHeading(90, 2000);
    chassis.waitUntilDone();
    */
    // TEST 4: DRIVE AND AUTOMATIC INTAKE
    /*
    lowerLift();
    intakeClawAuto();
    chassis.moveToPoint(0, 24, 3000);
    chassis.waitUntilDone();
    stopClaw();
    */
    // TEST 5: COLLECT AND SCORE (example positions only)
    /*
    lowerLift();
    intakeClawAuto();
    chassis.moveToPoint(0, 24, 3000);
    chassis.waitUntilDone();
    stopClaw();
    raiseLift(1.5, 50);
    chassis.moveToPoint(0, 36, 2000);
    chassis.waitUntilDone();
    lowerLift(1.2, 30);
    releaseClaw(1000);
    chassis.moveToPoint(0, 30, 2000, {.forwards = false});
    chassis.waitUntilDone();
    lowerLift();
    */
    stopClaw();
}

// ========================================
// DRIVER CONTROL
// ========================================
void opcontrol() {
    stopClaw(); // Do not start spinning until L1 is pressed.
    while (true) {
        chassis.arcade(controller.get_analog(ANALOG_LEFT_Y), -controller.get_analog(ANALOG_RIGHT_X));
        // R1 raises, R2 lowers, neither holds.
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            lift_motor_left.move(127);
            lift_motor_right.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            if (lift_motor_left.get_position() > 0.05 && lift_motor_right.get_position() > 0.05) {
                lift_motor_left.move_velocity(-100);
                lift_motor_right.move_velocity(-100);
            } else stopLift();
        } else stopLift();
        // Read new presses once per loop.
        bool down = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN);
        bool l1 = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1);
        bool l2 = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2);
        if (down) emergencyClawStop(5);
        else {
            std::lock_guard<pros::Mutex> lock(clawMutex);
            if (!clawEmergency) {
                if (l2) {
                    clawState = 2;
                    clawTimer = pros::millis();
                    claw.move(-127);
                } else if (l1) {
                    if (clawState == 1) startIntakeLocked(127, true);
                    else stopClawLocked(); // also cancels release/wait
                }
            }
        }
        pros::delay(20);
    }
}