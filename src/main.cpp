    #include "main.h"
    #include "lemlib/api.hpp" // IWYU pragma: keep
    #include "lemlib/chassis/chassis.hpp"

    void drawLogo();

    /**
    * Runs initialization code. This occurs as soon as the program is started.
    *
    * All other competition modes are blocked by initialize; it is recommended
    * to keep execution time for this mode under a few seconds.
    */

    pros::Controller master(pros::E_CONTROLLER_MASTER);

    pros::MotorGroup left_motors({-1, -8, -17}, pros::MotorGearset::blue); // left motors on ports 1, 2, 3
    pros::MotorGroup right_motors({11, 15, 7}, pros::MotorGearset::blue); // right motors on ports 4, 5, 6

    pros::MotorGroup cascade_motors({-4, -16, 14}, pros::MotorGearset::green); // cascade motors on ports 7, 8, 9

    pros::adi::Pneumatics claw('H', false);

    // drivetrain settings
    lemlib::Drivetrain drivetrain(&left_motors, // left motor group
                                &right_motors, // right motor group
                                7, // 10 inch track width
                                lemlib::Omniwheel::NEW_275, // using new 4" omnis
                                450, // drivetrain rpm is 360
                                2 // horizontal drift is 2 (stays here)
    );

    // create an imu on port 10
    pros::Imu imu(9);

    // tracking wheels
    // horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
    pros::Rotation horizontalEnc(-10);
    // vertical tracking wheel encoder. Rotation sensor, port 11, reversed
    pros::Rotation verticalEnc(-21);
    // horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
    lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 5.5);
    // vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
    lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2);

    // driver control stuff

    // lateral motion controller
    lemlib::ControllerSettings linearController(7, // proportional gain (kP)
                                                0, // integral gain (kI)
                                                28, // derivative gain (kD)
                                                3, // anti windup
                                                1, // small error range, in inches
                                                100, // small error range timeout, in milliseconds
                                                3, // large error range, in inches
                                                500, // large error range timeout, in milliseconds
                                                20 // maximum acceleration (slew)
    );

    // angular motion controller
    lemlib::ControllerSettings angularController(3.6, // proportional gain (kP)
                                                0, // integral gain (kI)
                                                26, // derivative gain (kD)
                                                3, // anti windup
                                                1, // small error range, in degrees
                                                100, // small error range timeout, in milliseconds
                                                3, // large error range, in degrees
                                                500, // large error range timeout, in milliseconds
                                                0 // maximum acceleration (slew)
    );

    // sensors for odometry
    lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                                nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                                &horizontal, // horizontal tracking wheel
                                nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                                &imu // inertial sensor
    );

    // input curve for throttle input during driver control
    lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                        10, // minimum output where drivetrain will move out of 127
                                        1.019 // expo curve gain
    );

    // input curve for steer input during driver control
    lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                    10, // minimum output where drivetrain will move out of 127
                                    1.019 // expo curve gain
    );

    // create the chassis
    lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors,  &throttleCurve, &steerCurve);

    void initialize() {

        chassis.calibrate();

        pros::lcd::initialize();

        cascade_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);


        pros::Task odomTask([] {
            while (true) {
                lemlib::Pose pose = chassis.getPose();

                // Draw the odometry text
                pros::screen::set_pen(0xFFFFFF);

                pros::screen::print(
                    pros::E_TEXT_MEDIUM,
                    10,
                    20,
                    "X: %.2f",
                    pose.x
                );

                pros::screen::print(
                    pros::E_TEXT_MEDIUM,
                    10,
                    45,
                    "Y: %.2f",
                    pose.y
                );

                pros::screen::print(
                    pros::E_TEXT_MEDIUM,
                    10,
                    70,
                    "H: %.2f",
                    pose.theta
                );

                pros::delay(50);
            }
        });
    }


    /**
    * Runs while the robot is in the disabled state of Field Management System or
    * the VEX Competition Switch, following either autonomous or opcontrol. When
    * the robot is enabled, this task will exit.
    */
    void disabled() {}

    /**
    * Runs after initialize(), and before autonomous when connected to the Field
    * Management System or the VEX Competition Switch. This is intended for
    * competition-specific initialization routines, such as an autonomous selector
    * on the LCD.
    *
    * This task will exit when the robot is enabled and autonomous or opcontrol
    * starts.
    */
    void competition_initialize() {}

    /**
    * Runs the user autonomous code. This function will be started in its own task
    * with the default priority and stack size whenever the robot is enabled via
    * the Field Management System or the VEX Competition Switch in the autonomous
    * mode. Alternatively, this function may be called in initialize or opcontrol
    * for non-competition testing purposes.
    *
    * If the robot is disabled or communications is lost, the autonomous task
    * will be stopped. Re-enabling the robot will restart the task, not re-start it
    * from where it left off.
    */

    void cascadeUp(int time) {
        cascade_motors.move(127);
        pros::delay(time);
        cascade_motors.brake();
    }

    void cascadeDown(int time) {
        cascade_motors.move(-120);
        pros::delay(time);
        cascade_motors.brake();
    }

    void clawOpen(int time) {
        claw.set_value(true);
        pros::delay(time);
    }

    void clawClose(int time) {  
        claw.set_value(false);
        pros::delay(time);
    }

void driveDistance(
    float distance,
    float targetTheta,
    int throttle,
    int timeout
) {
    lemlib::Pose start = chassis.getPose();

    float startTheta = start.theta * M_PI / 180.0;

    float targetX = start.x + distance * sin(startTheta);
    float targetY = start.y + distance * cos(startTheta);

    int startTime = pros::millis();

    while (pros::millis() - startTime < timeout) {

        // Current odometry
        lemlib::Pose current = chassis.getPose();

        // Distance remaining
        float dx = targetX - current.x;
        float dy = targetY - current.y;

        float remaining = sqrt(
            dx * dx + dy * dy
        );

        // =========================
        // MAIN CONTROL = THETA
        // =========================

        float thetaError = targetTheta - current.theta;

        // Normalize to -180 -> +180
        while (thetaError > 180)
            thetaError -= 360;

        while (thetaError < -180)
            thetaError += 360;

        // Strong heading correction
        int turn = thetaError * 3.0;

        // Prevent excessive turning
        turn = std::clamp(turn, -127, 127);

        // =========================
        // DRIVE
        // =========================

        int drivePower = abs(throttle);

        if (distance < 0)
            drivePower = -drivePower;

        chassis.arcade(
            drivePower,
            turn
        );

        // =========================
        // DONE
        // =========================

        if (
            remaining < 0.5 &&
            fabs(thetaError) < 1.0
        ) {
            break;
        }

        pros::delay(10);
    }

    chassis.arcade(0, 0);
}


    void autonomous() {
    chassis.setPose(0, 64, 0);
    driveDistance(6, 0, 110, 400); // 0, 70, 0
    pros::delay(200);
    driveDistance(-7, 0, 100, 400); 
    pros::delay(300);
    driveDistance(12, 0,  100, 700); 
    pros::delay(200);
    driveDistance(-8, 0, 80, 475); 
    pros::delay(700);
    // chassis.turnToHeading(90, 700); 
    // pros::delay(400);
    // cascadeUp(230);
    // pros::delay(400);
    // driveDistance(-20, 90, 80, 1000); 
    // pros::delay(400);
    // cascadeDown(200);
    // pros::delay(400);
    // clawOpen(500);
    // pros::delay(400);
    // driveDistance(15, 90,  80, 500);
    // pros::delay(400);
    // chassis.turnToHeading(44, 700);
    // pros::delay(400);
    // driveDistance(-12, 44, 80, 1300);
    // pros::delay(400);
    // clawClose(500);
    // pros::delay(300);
    // cascadeUp(420);
    // pros::delay(500);
    // chassis.turnToHeading(160, 700);
    // pros::delay(400);
    // driveDistance(-13.5, 160, 80, 2000);
    // pros::delay(600);
    // clawOpen(500);

   


    
    // swing to face 45 degrees, with a timeout of 4000 ms
    // chassis.moveToPose(48, 6.25, 180, 500);
    // chassis.moveToPose(72.8, 0.1, 180, 500);
    //chassis.turnToPoint(47.2, 18.7, 500);
    //chassis.moveToPoint(47.2, 18.7, 500);
    //claw.set_value(false);
    //chassis.moveToPoint();
    //chassis.turnToPoint(42.8, 13.5, 500);, 
    //chassis.moveToPoint(42.8, 13.5, 500);
    //chassis.turnToPoint(23, 23.3, 500);
    //chassis.moveToPoint(23, 23.3, 500);
    //claw.set_value(true);
    //chassis.turnToPoint(40.2, 26.7, 500);
    //cascadeUp(1000);
    //chassis.moveToPoint(40.2, 26.7, 500);
    //cascadeDown(1000);
    //claw.set_value(false);
    //chassis.moveToPoint();
    //chassis.turnToPoint(45.2, 43.2, 500);
    //cascadeDown(1000);
    //chassis.moveToPoint(45.2, 43.2, 500);
    //claw.set_value(true);
    //chassis.turnToPoint(46.7, 30.4, 500);
    //cascadeUp(1000);
    //chassis.moveToPoint(46.7, 30.4, 500);
    //claw.set_value(false);
    //chassis.moveToPoint();
    //cascadeDown(1000);






    }

    /**
    * Runs the operator control code. This function will be started in its own task
    * with the default priority and stack size whenever the robot is enabled via
    * the Field Management System or the VEX Competition Switch in the operator
    * control mode.
    *
    * If no competition control is connected, this function will run immediately
    * following initialize().
    *
    * If the robot is disabled or communications is lost, the
    * operator control task will be stopped. Re-enabling the robot will restart the
    * task, not resume it from where it left off.
    */
    bool pistonState = false;

    void opcontrol() {

        cascade_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

        while (true) {

            int throttle = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

            chassis.arcade(throttle, turn);

            // CASCADE
            if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                cascade_motors.move(127);
            }
            else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                cascade_motors.move(-127);
            }
            else {
                cascade_motors.brake();
            }

            // PISTON
            if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                pistonState = !pistonState;
                claw.set_value(pistonState);
            }

            pros::delay(25);
        }
    }