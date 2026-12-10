#include "main.h"
#include "au/au.hpp"
#include "dlib/controllers/error_derivative_settler.hpp"
#include "dlib/controllers/error_time_settler.hpp"
#include "dlib/controllers/feedforward.hpp"
#include "dlib/controllers/pid.hpp"
#include "dlib/dlib.hpp"
#include "dlib/hardware/chassis.hpp"
#include "dlib/kinematics/odometry.hpp"
#include "dlib/trajectories/trapezoid_profile.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.h"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.h"
#include <algorithm>
#include <initializer_list>
#include <chrono>
#include <thread>
#include <cmath>
using namespace au;

// noob vs pros vs hacker
//                  ^ us btw

// controller
pros::Controller master(pros::E_CONTROLLER_MASTER);


// DRIVETRAIN
pros::Motor leftFrontDrive(-11,pros::v5::MotorGears::blue);
pros::Motor leftMiddleDrive(-12,pros::v5::MotorGears::blue);
pros::Motor leftBackDrive(-14, pros::v5::MotorGears::blue);

pros::Motor rightFrontDrive(20,pros::v5::MotorGears::blue);
pros::Motor rightMiddleDrive(19,pros::v5::MotorGears::blue);
pros::Motor rightBackDrive(17, pros::v5::MotorGears::blue);

pros::MotorGroup leftDrive({-11,-14});
pros::MotorGroup rightDrive({20,17});


// CASCADE
pros::Motor cascadeLeft(3, pros::v5::MotorGears::green);
pros::Motor cascadeRight(-9, pros::v5::MotorGears::green);

pros::Rotation cascadeRotation(7);

pros::MotorGroup cascade({3, -9});


// TOGGLE
// pros::Motor leftToggle(-15, pros::v5::MotorGears::green);
pros::Motor toggle(16, pros::v5::MotorGears::green);

// pros::MotorGroup toggle({-15, 16});

// CLAW
pros::adi::DigitalOut pistonClaw('a', LOW);

pros::Distance clawDistance(18);







class Robot {
public:
	dlib::Chassis chassis;
	dlib::Imu imu;

	dlib::Odometry odom;
	std::unique_ptr<pros::Task> odom_updater;

	dlib::Pid<Meters> move_pid;
	dlib::ErrorDerivativeSettler<Meters> move_settler;

	dlib::Pid<Degrees> turn_pid;
	dlib::ErrorDerivativeSettler<Degrees> turn_settler;

	dlib::Feedforward<Meters> move_feedforward;
	dlib::Pid<Meters> linear_feedforward_pid;

	Robot(
		dlib::ChassisConfig chassis_config, 
		dlib::ImuConfig imu_config,
		dlib::PidConfig move_pid_config,
		dlib::ErrorDerivativeSettler<Meters> move_pid_settler,
		dlib::PidConfig turn_pid_config,
		dlib::ErrorDerivativeSettler<Degrees> turn_pid_settler,
		dlib::FeedforwardGains move_feedforward_gains,
		dlib::PidConfig linear_feedforward_pid_config
	) : 
		chassis(chassis_config), 
		imu(imu_config),
		move_pid(move_pid_config),
		move_settler(move_pid_settler),
		turn_pid(turn_pid_config),
		turn_settler(turn_pid_settler),
		move_feedforward(move_feedforward_gains),
		linear_feedforward_pid(linear_feedforward_pid_config),
		odom() {

	}

	void calibrate_imu() {
		imu.initialize();
	}

	// Odom task
	void start_odom() {
		chassis.initialize();

		odom_updater = std::make_unique<pros::Task>([this]() {
			while (true) {
				odom.update(
					chassis.left_motors_displacement(), 
					chassis.right_motors_displacement(), 
					ZERO,
					imu.get_rotation()
				);

				pros::delay(20);
			}
		});
	}

	// Use PID to do a relative movement
	void move_with_pid(Quantity<Meters, double> displacement, double max_voltage = 12000, uint32_t turn_timeout = 1000, bool interuptable = false){
		auto start_displacement = chassis.forward_motor_displacement();
		auto target_displacement = dlib::relative_target(start_displacement, displacement);

		uint32_t start_time = pros::millis();
		
		move_pid.reset();
		move_settler.reset();

		while (!move_settler.is_settled(move_pid.get_error(), move_pid.get_derivative())) {
			auto error = dlib::linear_error(target_displacement, chassis.forward_motor_displacement());
			pros::lcd::print(3,"error: %f", error.in(inches));
			
			auto voltage = move_pid.update(error, milli(seconds)(20));

			if(std::abs(voltage.in(milli(volts))) > max_voltage){
				if(voltage.in(milli(volts)) > 0){
					voltage = milli(volts)(max_voltage);
				}
				else{
					voltage = milli(volts)(-max_voltage);
				}
			}
			
			chassis.move_voltage(voltage);

			if (pros::millis() - start_time >= turn_timeout) {
				break;
			}

			if (interuptable) {
				if (!((master.get_analog(ANALOG_LEFT_X) == 0) || (master.get_analog(ANALOG_LEFT_Y) == 0) || (master.get_analog(ANALOG_RIGHT_X) == 0) || (master.get_analog(ANALOG_RIGHT_Y)))) {
					break;
				}
			}

			pros::delay(20);
		}
		pros::lcd::print(4,"settled");
		chassis.brake();
	}

	void move_with_pid(double displacement, double max_voltage = 12000, uint32_t turn_timeout = 1000, bool interuptable = false) {
		move_with_pid(inches(displacement),max_voltage, turn_timeout, interuptable);
	}

	void move_boomerang(double x, double y, double max_move, double kp_turn, bool reverse = true, double kp_move=175){
		while(true){
			auto point = dlib::Vector2d(inches(x),inches(y));
			auto displacement = odom.displacement_to(point,reverse);
			auto heading = odom.angle_to(point,reverse);
			auto angle = dlib::angular_error(heading, imu.get_rotation());

			auto power = displacement.in(meters) * kp_move;
			auto turn = angle.in(degrees) * kp_turn;

			auto left = power + turn;
			auto right = power - turn;

			if(left > max_move){
				left = max_move;
			}
			if(right > max_move){
				right = max_move;
			}

			chassis.left_motors.move(left);
			chassis.right_motors.move(right);

			if(std::abs(displacement.in(inches)) < 1.5){
				break;
			}
			pros::delay(20);
		}
		chassis.brake();
		// :)
	}

	void turn_with_pid(Quantity<Degrees, double> heading, uint32_t turn_timeout = 1000, bool interuptable = false) {
		auto target_heaidng = heading;

		uint32_t start_time = pros::millis();

		turn_pid.reset();
		turn_settler.reset();

		while (!turn_settler.is_settled(turn_pid.get_error(), turn_pid.get_derivative())) {
			auto error = dlib::angular_error(heading, imu.get_rotation());
			
			auto voltage = turn_pid.update(error, milli(seconds)(20));
			
			chassis.turn_voltage(voltage);

			if (pros::millis() - start_time >= turn_timeout) {
				break;
			}

			if (interuptable) {
				if (!((master.get_analog(ANALOG_LEFT_X) == 0) || (master.get_analog(ANALOG_LEFT_Y) == 0) || (master.get_analog(ANALOG_RIGHT_X) == 0) || (master.get_analog(ANALOG_RIGHT_Y)))) {
					break;
				}
			}

			pros::delay(20);
		}
		chassis.brake();
	}

	void turn_with_pid(double heading,bool reverse=false, uint32_t turn_timeout = 1000, bool interuptable = false) {
		turn_with_pid(degrees(heading), turn_timeout, interuptable);
	}

	void turn_to_point(dlib::Vector2d point,bool reverse=false, uint32_t turn_timeout = 1000, bool interuptable = false) {
		auto angle = odom.angle_to(point,reverse);
		turn_with_pid(angle, turn_timeout, interuptable);
	}

	void turn_to_point(double x, double y, bool reverse=false, uint32_t turn_timeout = 1000, bool interuptable = false) {
		turn_to_point({inches(x), inches(y)},reverse, turn_timeout, interuptable);
	}

	void move_to_point(dlib::Vector2d point, bool reverse=false, uint32_t turn_timeout = 1000, uint32_t move_timeout = 3000, bool interuptable = false, double max_voltage = 12000) {
		turn_to_point(point,reverse, turn_timeout, interuptable);

		auto displacement = odom.displacement_to(point,reverse);
		// move_with_pid(displacement,max_voltage);
		move_with_ffwd(displacement.in(inches),max_voltage, move_timeout, interuptable);
	}

	void move_to_point(double x, double y, bool reverse=false,  uint32_t turn_timeout = 1000, uint32_t move_timeout = 3000, bool interuptable = false, double max_voltage = 12000) {
		move_to_point({inches(x), inches(y)}, reverse, turn_timeout, move_timeout, interuptable, max_voltage);
	}

	void move_with_ffwd(double displacement, double max_velocity = 12000, uint32_t move_timeout = 3000, bool interuptable = false) {
		auto start_displacement = chassis.forward_motor_displacement();
		dlib::TrapezoidProfile<Meters> profile = dlib::TrapezoidProfile<Meters>::from_constraints(
			inches(displacement),
			meters_per_second(max_velocity/39.37),
			meters_per_second_squared(2)
		);

		linear_feedforward_pid.reset();
		move_settler.reset();

		auto elapsed_time = 0;
		auto current_time = pros::millis();
		auto start_time = pros::millis();

		//auto total_time = profile.get_time();

		while (true) {
			current_time = pros::millis();
			elapsed_time = current_time - start_time;

			auto setpoint = 
			profile.calculate(milli(seconds)(elapsed_time));

			auto current_position = chassis.forward_motor_displacement();
			auto target_position = 
			dlib::relative_target(start_displacement, setpoint.position);

			auto error = dlib::linear_error(target_position, current_position);

			auto pid_voltage = 
			linear_feedforward_pid.update(error, milli(seconds)(10));
			auto ff_voltage = 
			move_feedforward.calculate(setpoint.velocity, 
				setpoint.acceleration);
			
			if(profile.stage(milli(seconds)(elapsed_time)) == dlib::TrapezoidProfileStage::Decelerating){
				chassis.move_voltage(volts(0));
			}

			if(profile.stage(milli(seconds)(elapsed_time)) == 
			dlib::TrapezoidProfileStage::Done){
				break;
			}	

			//std::cout << "voltage: " << ff_voltage << "\n";

			std::cout << elapsed_time << "," << setpoint.velocity.in(au::meters_per_second)<< "," << chassis.forward_motor_velocity().in(au::meters_per_second) << "\n";

			chassis.move_voltage(ff_voltage + pid_voltage);

			if (pros::millis() - start_time >= move_timeout) {
				break;
			}

			if (interuptable) {
				if (!((master.get_analog(ANALOG_LEFT_X) == 0) || (master.get_analog(ANALOG_LEFT_Y) == 0) || (master.get_analog(ANALOG_RIGHT_X) == 0) || (master.get_analog(ANALOG_RIGHT_Y)))) {
					break;
				}
			}
			
			pros::delay(10);
		}
		chassis.move_voltage(volts(0));
}
};

// Create a config for everything used in the Robot class
dlib::ChassisConfig chassis_config = dlib::ChassisConfig::from_drive_rpm(
	{{-11, -12, -14}},	// left motors
	{{20, 19, 17}},	// right motors



	pros::MotorGearset::blue,
	rpm(450),	// the drivebase rpm
	inches(2.75)	// the drivebase wheel diameter
);

// dlib::RotationConfig rotation_config = dlib::RotationConfig(
// 	9, //rot sensor
// 	inches(0.3183098862),
// 	1
// );


dlib::ImuConfig imu_config {
	8,	// imu port
	(3600/3614.7)	// optional imu scaling constant
};

dlib::Imu imu(imu_config);

dlib::PidConfig move_pid_config { // used for robot.move_with_pid()
	{
		85, // kp, proportional gain
		0, 	// ki, integral gain
		1.5	// kd, derivative gain
	}
};

// dlib::PidConfig move_pid_config {
// 	{
// 		135, 	// kp, proportional gain
// 		0, 	// ki, integral gain
// 		10	// kd, derivative gain
// 	}
// };

dlib::FeedforwardGains move_feedforward_gains {
	0, // ks, static friction
	0, // kv, scalable velocity
	0 // ka, acceleration
	// 1.094123824483574,
	// 8.05189133025693,
	// 1.1206435619911086
};

dlib::PidConfig linear_feedforward_pid_config { // used for robot.move_to_point() or anything else using trapazoidal movement (robot.move_with_ffwd())
	{
		250, // kp, porportional gain
		0, 	// ki, integral gain
		0.25	// kd, derivative gain
	}
};

dlib::ErrorDerivativeSettler<Meters> move_pid_settler {
	inches(0.4),		// error threshold, the maximum error the pid can settle at
	meters_per_second(0.1) // derivative threshold, the maximum instantaneous error over time the pid can settle at
};

dlib::PidConfig turn_pid_gains { // used for turning (robot.turn_with_pis() & robot.turn_to_point())
	{
		21.5, 	// kp, porportional gain
		0, 	// ki, integral gain
		1.9	// kd, derivative gain
	}
};

dlib::ErrorDerivativeSettler<Degrees> turn_pid_settler {
	degrees(2),		// error threshold, the maximum error the pid can settle at
	degrees_per_second(20)	// derivative threshold, the maximum instantaneous error over time the pid can settle at
};

Robot robot = Robot(
	chassis_config,
	imu_config,
	move_pid_config,
	move_pid_settler,
	turn_pid_gains,
	turn_pid_settler,
	move_feedforward_gains,
	linear_feedforward_pid_config
);

void on_center_button() {}

void screen()  {
    while (true)  {
        pros::delay(10);
    }
}

void initialize() {
	robot.chassis.initialize();
	robot.calibrate_imu();
	robot.start_odom();
	pros::lcd::initialize(); // initialize brain screen
	// pros::lcd::set_text(1, "Hello PROS User!");
	pros::lcd::register_btn1_cb(on_center_button);
	pros::Task screenTask(screen); // crenate a task to print the position to the screen
    pros::lcd::initialize(); // initialize brain screen
	cascadeRotation.reset_position(); // reset the cascade rotation sensor position to 0 
	cascadeRotation.set_reversed(true);
    // pros::Task screen_task([&]() {
    //     while (true) {
    //         pros::delay(20);
	// 		dlib::Pose2d pose = robot.odom.get_position();
	// 		pros::lcd::print(0,"x: %f", pose.x.in(inches));
	// 		pros::lcd::print(1,"y: %f", pose.y.in(inches));
	// 		pros::lcd::print(2,"theta: %f", pose.theta.in(degrees));
	// 		// pros::lcd::print(0, "cascadeRotation: %d", cascadeRotation.get_position());
	// 		// pros::lcd::print(1, "clawDistance: %d", clawDistance.get());
    //     }
    // });



	auto profile = 
	dlib::TrapezoidProfile<Meters>::from_constraints(
		centi(meters)(60),
		meters_per_second(1.5),
		meters_per_second_squared(3)
	);

	profile.calculate(seconds(0));
	
}

void disabled() {}

void competition_initialize() {

}


void manualMove(int volts){
	leftDrive.move(volts);
	rightDrive.move(volts);
}




// BRAKE MODES MADE BY ADYAN AND DAN USE LATER
void brakeStop(pros::Motor& motor){
	motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	motor.brake();
}
void brakeStop(pros::MotorGroup& motor){
	motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
	motor.brake();
}
void brakeCoast(pros::Motor& motor){
	motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	motor.brake();
}
void brakeCoast(pros::MotorGroup& motor){
	motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	motor.brake();
}


// void mayday(int volt) {
//     while (cascadeRotation.get_position() > 5000) {
//         cascade.move(volt);
//         pros::delay(20);
//     }

//     brakeStop(cascade);
// }

// void autoScore(bool &clawToggle) {

// 	// variables to change all speeds easily
// 	int cascadeDown = -50;
// 	int driveSpeed = 45;

// 	pros::delay(200);
// 	while (clawDistance.get() < 300 /* TEST AND CHANGE VALUE */) {
// 		// check for macro cancel
// 		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
// 			brakeStop(cascade);
// 			brakeCoast(leftDrive);
// 			brakeCoast(rightDrive);
// 			return;
// 		}
		
// 		cascade.move(127);
		
// 		// brings cascade down if it trys to go too high and cancels macro
// 		if (cascadeRotation.get_position() > 111200) {
// 			mayday(cascadeDown);
// 			return;
// 		}

// 		pros::delay(20);
// 	}

// 	// brings cascade up 5000 degrees from when the distance sensor breaks
// 	int currentHeight = cascadeRotation.get_position();
// 	while (currentHeight + 7500 > cascadeRotation.get_position()) {
// 		// check for macro cancel
// 		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
// 			brakeStop(cascade);
// 			brakeCoast(leftDrive);
// 			brakeCoast(rightDrive);
// 			return;
// 		}

// 		cascade.move(127);

// 		// brings cascade down if it trys to go too high and cancels macro
// 		if (cascadeRotation.get_position() > 111200) {
// 			mayday(cascadeDown);
// 			return;
// 		}

// 		pros::delay(20);
// 	}
// 	brakeStop(cascade);

// 	// drives bot into goal (aligns with plastic aligner)
// 	manualMove(driveSpeed);
// 	pros::delay(275);
// 	brakeStop(leftDrive);
// 	brakeStop(rightDrive);

// 	pros::delay(50);

// 	currentHeight = cascadeRotation.get_position();
// 	while (currentHeight - 8000 < cascadeRotation.get_position()) {
// 		// check for macro cancel
// 		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
// 			brakeStop(cascade);
// 			brakeCoast(leftDrive);
// 			brakeCoast(rightDrive);
// 			return;
// 		}
// 		cascade.move(cascadeDown);

// 		pros::delay(20);
// 	}
// 	brakeStop(cascade);

// 	// open claw
// 	pistonClaw.set_value(HIGH);
// 	clawToggle = !clawToggle;
	
// 	// drive back
// 	manualMove(-1*driveSpeed);
// 	pros::delay(250);
// 	brakeCoast(leftDrive);
// 	brakeCoast(rightDrive);
	
// 	// while (cascadeRotation.get_position() > 5000) {
// 	// 	// check for macro cancel
// 	// 	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
// 	// 		brakeStop(cascade);
// 	// 		brakeCoast(leftDrive);
// 	// 		brakeCoast(rightDrive);
// 	// 		return;
// 	// 	}
// 	// 	cascade.move(cascadeDown);

// 	// 	pros::delay(20);
// 	// }
// 	// brakeStop(cascade);
// 	// brakeCoast(leftDrive);
// 	// brakeCoast(rightDrive);

// 	return;
// }



void move_to_point_adjusted(double x, double y, double starting_x, double starting_y, bool reverse = false, double max_volts = 12000){
	robot.move_to_point(x + starting_x,y + starting_y, reverse, max_volts);
}

bool inputChecker() {
	if (master.get_analog(ANALOG_LEFT_X) != 0) {
		return true;
	}
	if (master.get_analog(ANALOG_LEFT_Y) != 0) {
		return true;
	}
	if (master.get_analog(ANALOG_RIGHT_X) != 0) {
		return true;
	}
	if (master.get_analog(ANALOG_RIGHT_Y) != 0) {
		return true;
	}
	return false;
}

void skillStarter() {
	// 1
	toggle.move(100);
	cascade.move(65);
	pros::delay(700);
	brakeStop(toggle);
	brakeStop(cascade);

	// 2
	robot.move_to_point(16, 0, false, 100, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	robot.move_to_point(16, 17, false, 1000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100); // can speed up
		if (inputChecker()) {
			brakeStop(cascade);
			return;
		}
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 3
	robot.move_with_ffwd(-8, 12000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}

	// 4
	robot.move_to_point(17, 2, false, 500, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	pistonClaw.set_value(LOW); // close claw 
	pros::delay(100);
	
	// 5
	cascade.move(75);
	robot.move_to_point(7.25, 5, false, 1000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 25000) {
		cascade.move(-100); // can speed up
		if (inputChecker()) {
			brakeStop(cascade);
			return;
		}
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 6
	robot.move_with_ffwd(-8, 12000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
		if (inputChecker()) {
			brakeStop(cascade);
			return;
		}
	}
	brakeStop(cascade);

	// 7
	robot.move_to_point(-2.5, 19.25, false, 1000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 8
	cascade.move(100);
	robot.move_to_point(-5.5, 8.75, false, 1000, 3000, true);
	if (inputChecker()) {
		brakeStop(cascade);
		return;
	}
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 36600) {
		cascade.move(-100); // can speed up
		if (inputChecker()) {
			brakeStop(cascade);
			return;
		}
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
}

void pidTester() {
	robot.move_to_point(12,10);
	// robot.move_with_ffwd(12);
	// robot.move_with_pid(12);
	// robot.turn_with_pid(180);
	dlib::Pose2d pose = robot.odom.get_position();
	pros::lcd::print(0,"x: %f", pose.x.in(inches));
	pros::lcd::print(1,"y: %f", pose.y.in(inches));
	pros::lcd::print(2,"theta: %f", pose.theta.in(degrees));
}

// two pin auto on left alliance goal
void pinnacleLeftSide() {
	// score preload into alliance goal
	while (cascadeRotation.get_position() <= 20000) { // distance needed for first pin
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_to_point(14, 0);
	// pros::delay(25);
	robot.move_to_point(14, 29);
	// pros::delay(25);
	while (cascadeRotation.get_position() >= 5000) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(25);
	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords
	robot.move_with_ffwd(-29); // (x: 0, y: -29)


	// get matchload
	// pros::delay(25);
	while (cascadeRotation.get_position() >= 0) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_to_point(-14, -29.5); 
	// pros::delay(25);
	pistonClaw.set_value(LOW); // close claw

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	// pros::delay(25);
	while (cascadeRotation.get_position() <= 7500) { // to stop matchload from dragging on tile
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_with_ffwd(-14); // (x: 14, y: 0)
	// pros::delay(25);


	// score matchload into alliance goal
	while (cascadeRotation.get_position() <= 36600) { // distance needed for second pin
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_to_point(14, 29.5);
	// pros::delay(25);

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	while (cascadeRotation.get_position() >= 25000) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(25);
	robot.move_with_ffwd(-29); // (x: 0, y: -29)


	// 3 PIN PAST THIS
	pros::delay(25);
	while (cascadeRotation.get_position() >= 0) { // cascade all the way down
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_to_point(-14, -29.5); // go to matchload
	pistonClaw.set_value(LOW); // close claw

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	// pros::delay(25);
	while (cascadeRotation.get_position() <= 7500) { // to stop matchload from dragging on tile
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_with_ffwd(-14);
	// pros::delay(25);


	// score matchload into alliance goal
	while (cascadeRotation.get_position() <= 60000) { // distance needed for third pin
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	robot.move_to_point(14, 29.5);
	// pros::delay(25);

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	while (cascadeRotation.get_position() >= 36600) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(25);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(25);
	robot.move_with_ffwd(-29); // (x: 0, y: -29)
}




// two pin auto on right alliance goal
void pinnacleRightSide() {
	// score preload into alliance goal
	while (cascadeRotation.get_position() <= 20000) { // distance needed for first pin
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_to_point(14, 0);
	// pros::delay(50);
	robot.move_to_point(14, -29);
	// pros::delay(50);
	while (cascadeRotation.get_position() >= 5000) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(50);
	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords
	robot.move_with_ffwd(-29); // (x: 0, y: 29)


	// get matchload
	// pros::delay(50);
	while (cascadeRotation.get_position() >= 0) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_to_point(-14, 29.5); 
	// pros::delay(50);
	pistonClaw.set_value(LOW); // close claw

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	// pros::delay(50);
	while (cascadeRotation.get_position() <= 7500) { // to stop matchload from dragging on tile
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_with_ffwd(-14); // (x: 14, y: 0)
	// pros::delay(50);


	// score matchload into alliance goal
	while (cascadeRotation.get_position() <= 36600) { // distance needed for second pin
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_to_point(14, -29.5);
	// pros::delay(50);

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	while (cascadeRotation.get_position() >= 25000) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(50);
	robot.move_with_ffwd(-29); // (x: 0, y: 29)


	// 3 PIN PAST THIS
	// pros::delay(50);
	while (cascadeRotation.get_position() >= 0) { // cascade all the way down
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_to_point(-14, 29.5); // go to matchload
	pistonClaw.set_value(LOW); // close claw

	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	// pros::delay(50);
	while (cascadeRotation.get_position() <= 7500) { // to stop matchload from dragging on tile
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_with_ffwd(-14);
	// pros::delay(50);


	// score matchload into alliance goal
	while (cascadeRotation.get_position() <= 50000) { // distance needed for third pin __ADJUST__
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	robot.move_to_point(14, -29.5);
	// pros::delay(50);
	
	robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()}); //reset cords

	while (cascadeRotation.get_position() >= 36600) { // __ADJUST__
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	// pros::delay(50);
	pistonClaw.set_value(HIGH); // open claw
	// pros::delay(50);
	robot.move_with_ffwd(-29); // (x: 0, y: -29)
}

void pinnacleSkills() {

}

void onePinAuto() {
	while (cascadeRotation.get_position() <= 20000) {
		cascade.move(127);
		pros::delay(10);
	}
	brakeStop(cascade);
	pros::delay(500);
	manualMove(50);
	pros::delay(1500);
	brakeCoast(leftDrive);
	brakeCoast(rightDrive);
	while (cascadeRotation.get_position() >= 5000) {
		cascade.move(-50);
		pros::delay(10);
	}
	brakeStop(cascade);
	pros::delay(250);
	pistonClaw.set_value(HIGH);
	pros::delay(250);
	manualMove(-50);
	pros::delay(750);
	brakeCoast(leftDrive);
	brakeCoast(rightDrive);
}


void overrideSkills() {
	// 1
	toggle.move(100);
	cascade.move(65);
	pros::delay(700);
	brakeStop(toggle);
	brakeStop(cascade);

	// 2
	robot.move_to_point(16, 0, false, 100);
	robot.move_to_point(16, 17);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 3
	robot.move_with_ffwd(-8);

	// 4
	robot.move_to_point(17, 2, false, 500);
	pistonClaw.set_value(LOW); // close claw 
	pros::delay(100);
	
	// 5
	cascade.move(75);
	robot.move_to_point(7.25, 5);
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 25000) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 6
	robot.move_with_ffwd(-8);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 7
	robot.move_to_point(-2.5, 19.25);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 8
	cascade.move(100);
	robot.move_to_point(-5.5, 8.75);
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 36600) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// // 9
	// cascade.move(-40);
	// robot.move_with_ffwd(-9);
	// if (cascadeRotation.get_position() > 1250) {
	// 	while (cascadeRotation.get_position() > 1250) {
	// 		cascade.move(-100); // can speed up
	// 	}
	// 	brakeStop(cascade);
	// } else {
	// 	while (cascadeRotation.get_position() < 0) {
	// 		cascade.move(100);
	// 	}
	// 	brakeStop(cascade);
	// }

	// // 10
	// robot.move_to_point(-13, -2.75);

	// // 11
	// manualMove(80);
	// pros::delay(500);
	// manualMove(127);
	// pros::delay(500);
	// brakeCoast(leftDrive);
	// brakeCoast(rightDrive);
	// pistonClaw.set_value(LOW); // close claw
	// pros::delay(100);
	// while (cascadeRotation.get_position() < 30500) {
	// 	cascade.move(127);
	// }
	// brakeStop(cascade);
	// /* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// // 12 & 13
	// // robot.turn_to_point(5, 30, true, 2000);
	// robot.move_to_point(5, 30, true, 2000);
	// /* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	// while (cascadeRotation.get_position() < 80000) {
	// 	cascade.move(127);
	// }
	// brakeStop(cascade);

	// // 14
	// robot.move_to_point(3.75, -19);
	// robot.move_with_ffwd(5, 12000, 250);
	// /* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	// while (cascadeRotation.get_position() > 60000) {
	// 	cascade.move(-100); // can speed up
	// }
	// brakeStop(cascade);
	// pistonClaw.set_value(HIGH); // open claw

	// 15
	cascade.move(-10);
	robot.move_with_ffwd(-28.5);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	
	// 16
	robot.move_to_point(-15.5, 30);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 17
	cascade.move(70);
	robot.move_with_ffwd(-13);
	while (cascadeRotation.get_position() < 80000) {
		cascade.move(127);
	}
	brakeStop(cascade);

	// 18
	robot.move_to_point(13, -26.5);
	while (cascadeRotation.get_position() > 57500) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 19
	cascade.move(-35);
	robot.move_with_ffwd(-27.5);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 20
	robot.move_to_point(-13, 27.5);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 21
	cascade.move(70);
	robot.move_with_ffwd(-13);
	while (cascadeRotation.get_position() < 100000) {
		cascade.move(127);
	}
	brakeStop(cascade);

	// 22
	robot.move_to_point(13, -27.5);
	while (cascadeRotation.get_position() > 78000) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 23
	cascade.move(-35);
	robot.move_with_ffwd(-28.5);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 24
	robot.move_to_point(-13, 28.5);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 25
	cascade.move(45);
	robot.move_with_ffwd(-13);
	brakeStop(cascade);

	// 26
	robot.move_to_point(29, -7.5); // far allience goal
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	
	// 27
	robot.move_with_ffwd(-17.25);

	// 28
	robot.move_to_point(-29, 7.5); // matchloader
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 29
	cascade.move(60);
	robot.move_with_ffwd(-13);
	brakeStop(cascade);

	// 30
	robot.move_to_point(29, -7.5); // goal again
	while (cascadeRotation.get_position() > 25000) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 29
	robot.move_with_ffwd(-17.25);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 30
	robot.move_to_point(-29, 7.5); // matchloader again
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 31
	cascade.move(80);
	robot.move_with_ffwd(-13);
	brakeStop(cascade);


	// 32
	robot.move_to_point(29, -7.5);
	while (cascadeRotation.get_position() > 36600) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 33
	cascade.move(-25);
	robot.move_with_ffwd(-17.25);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 34
	robot.move_to_point(-29, 7.5);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 35
	cascade.move(100);
	robot.move_with_ffwd(-13);
	brakeStop(cascade);

	// 36
	robot.move_to_point(29, -7.5);
	while (cascadeRotation.get_position() > 57500) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 37
	cascade.move(-60);
	robot.move_with_ffwd(-17.25);
	brakeStop(cascade);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 38
	robot.move_to_point(-29, 7.5);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 39
	cascade.move(100);
	robot.move_with_ffwd(-13);
	while (cascadeRotation.get_position() < 100000) {
		cascade.move(127);
	}
	brakeStop(cascade);

	// 40
	robot.move_to_point(29, -7.5);
	while (cascadeRotation.get_position() < 78000) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 41
	cascade.move(-80);
	robot.move_with_ffwd(-17.25);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 42
	robot.move_to_point(-29, 7.5);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 43
	cascade.move(40);
	robot.move_with_ffwd(-45);
	brakeStop(cascade);

	// 44
	robot.turn_with_pid(270);
	
	// 45
	robot.move_with_ffwd(-8);
	toggle.move(100);
	pros::delay(700);

	// 46
	toggle.move(100);
	pros::delay(700);
	brakeStop(toggle);

	// 47
	robot.move_with_ffwd(50);
	while (cascadeRotation.get_position() > 2500) {
		cascade.move(-100);
	}
	brakeStop(cascade);\
}

// match auto for left side/close quadrant
void overrideClose() {
	// 1
	toggle.move(100);
	cascade.move(65);
	pros::delay(700);
	brakeStop(toggle);
	brakeStop(cascade);

	// 2
	robot.move_to_point(16, 0, false, 100);
	robot.move_to_point(16, 17);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 3
	robot.move_with_ffwd(-8);

	// 4
	robot.move_to_point(17, 2, false, 500);
	pistonClaw.set_value(LOW); // close claw 
	pros::delay(100);
	
	// 5
	cascade.move(75);
	robot.move_to_point(7.25, 5);
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 25000) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 6
	robot.move_with_ffwd(-8);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// 7
	robot.move_to_point(-2.5, 19.25);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 8
	cascade.move(100);
	robot.move_to_point(-5.5, 8.75);
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 36600) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 9
	cascade.move(-75);
	robot.move_with_ffwd(-8);
	brakeStop(cascade);
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);

	// // 10
	// robot.move_to_point(17, -22.75);
	// pistonClaw.set_value(LOW); // close claw
	// pros::delay(100);

	// // 11
	// cascade.move(80);
	// robot.move_to_point(38.5, -26.5, false, 300);
	// brakeStop(cascade);
	// while (cascadeRotation.get_position() > 36600) {
	// 	cascade.move(-100); // can speed up
	// }
	// brakeStop(cascade);
	// pistonClaw.set_value(HIGH); // open claw

	// // 12
	// robot.move_with_ffwd(-6);
}

// match auto for right side/far quadrant
void overrideFar() {
	// 0
	toggle.move(100);
	cascade.move(65);
	pros::delay(700);
	brakeStop(toggle);
	brakeStop(cascade);

	// 1
	robot.move_with_ffwd(20.75);

	// 2
	robot.move_to_point(18, -13.25);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});
	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100); // can speed up
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 3
	robot.move_with_ffwd(-8.75);

	// 4
	robot.move_to_point(-12.5, -0.5);

	// 5
	manualMove(80);
	pros::delay(500);
	manualMove(127);
	pros::delay(500);
	brakeCoast(leftDrive);
	brakeCoast(rightDrive);
	pistonClaw.set_value(LOW); // close claw
	pros::delay(100);

	// 6
	robot.move_with_ffwd(-2);
	while (cascadeRotation.get_position() < 40000) {
		cascade.move(127);
	}
	brakeStop(cascade);
	/* RESET */ robot.odom.set_position({inches(0),inches(0),robot.imu.get_rotation()});

	// 7
	robot.move_to_point(1.5, 23.5, true, 1500);

	// 8
	robot.move_to_point(8.25, 7.75);

	while (cascadeRotation.get_position() > 1250) {
		cascade.move(-100);
	}
	brakeStop(cascade);
	pistonClaw.set_value(HIGH); // open claw

	// 9
	robot.move_with_ffwd(-14);

	// // 6
	// robot.move_to_point(15, 24.5, true, 1500);

	// // 7
	// robot.move_to_point(13.5, 7.25);
	// while (cascadeRotation.get_position() > 15000) {
	// 	cascade.move(-100);
	// }
	// pistonClaw.set_value(HIGH); // open claw

	// // 8
	// robot.move_with_ffwd(-26);
}

// void leftSideAuto(){
// 	robot.start_odom();
// 	pistonHood.set_value(HIGH);
// 	intakeFront.move(127);
// 	loadingMini.move(127);
// 	scoringMini.move(-127);
// 	// pros::Task intakeTask([](){
// 	// 	intakeFront.move(127);
// 	// 	loadingMini.move(127);
// 	// });

// 	//first get balls
// 	// robot.move_boomerang(-18,8,5,1.5, true, 175);
// 	// robot.move_with_ffwd(-4, 10);

// 	robot.move_to_point(-18,9, true, 25);
// 	pros::delay(75);
	
// 	// intakeTask.remove();
// 	// brakeStop(loadingMini);
// 	// robot.turn_with_pid(-135);
// 	// pros::delay(20);
// 	// robot.move_to_point(-24.6,0.325);
// 	// robot.move_to_point(-27.9,-0.95);

// 	//go to score them
// 	// robot.move_to_point(-20.5,-0.5, false, 30);
// 	robot.move_to_point(-20.75,-0.5, false, 30); //gay robot
// 	pros::delay(10);

// 	robot.turn_with_pid(-136.5);

// 	// robot.move_with_pid(2);
// 	robot.move_with_ffwd(2.5);
// 	pros::delay(25);

// 	brakeStop(intakeFront);
// 	brakeStop(loadingMini);
// 	brakeStop(scoringMini);
// 	intakeFront.move(-127);
// 	loadingMini.move(-127);
// 	scoringMini.move(-127);
// 	pros::delay(150);
// 	brakeStop(intakeFront);
// 	brakeStop(loadingMini);
// 	brakeStop(scoringMini);
// 	pros::delay(25);
// 	intakeFront.move(127);
// 	loadingMini.move(64);
// 	scoringMini.move(64); // low score
// 	pistonHood.set_value(LOW);

// 	pros::delay(645);

// 	dlib::Pose2d currentpose = robot.odom.get_position();
// 	double current_x = currentpose.x.in(inches);
// 	double current_y = currentpose.y.in(inches);
// 	// move_to_point_adjusted(12, 0, current_x, current_y, true, 25

// 	// brakeStop(scoringMini);
// 	// feather_task.remove();
// 	pistonHood.set_value(HIGH);
// 	brakeStop(scoringMini);
// 	scoringMini.move(-127);
// 	robot.move_with_ffwd(-7, 30);
// 	brakeStop(loadingMini);
// 	loadingMini.move(-127);


// 	//run away to matchloader

// 	// robot.move_to_point(-1.5, 22.5 , false, 25);
// 	move_to_point_adjusted(23.5, 24, current_x, current_y,true, 22.5); //+3, -3


// 	//now repeat
// 	pros::delay(10);//was `125
// 	robot.turn_with_pid(-180);
// 	pros::delay(10);

// 	// intakeFront.move(127);
// 	brakeStop(loadingMini);
// 	loadingMini.move(127);
// 	// scoringMini.move(-127);
// 	pistonMatchLoad.set_value(HIGH);
// 	// pistonIntake.set_value(HIGH);
// 	pistonHood.set_value(HIGH);
// 	pros::delay(125);
// 	//go in

// 	robot.move_with_ffwd(-10.75, 20);

// 	// brakeStop(leftSide);
// 	// brakeStop(rightSide);

// 	pros::delay(345);

// 	dlib::Pose2d currentpose2 = robot.odom.get_position();
// 	double current_x2 = currentpose2.x.in(inches);
// 	double current_y2 = currentpose2.y.in(inches);


// 	//leave
// 	robot.move_with_ffwd(5, 20);

// 	pistonMatchLoad.set_value(LOW);
// 	// robot.move_with_ffwd(13.25, 10);
// 	move_to_point_adjusted(-20, -3, current_x2, current_y2,false, 35); //+3, -3

// 	pistonHood.set_value(LOW);
// 	pros::delay(10);
// 	brakeStop(intakeFront);
// 	brakeStop(loadingMini);
// 	intakeFront.move(-127);
// 	loadingMini.move(-127);
// 	pros::delay(75);
// 	brakeStop(intakeFront);
// 	brakeStop(loadingMini);
// 	pros::delay(10);
// 	intakeFront.move(127);
// 	loadingMini.move(127);

// 	// loadingMini.move(127);
// 	// scoringMini.move(-127);
// 	pros::delay(925);
// 	brakeStop(loadingMini);
// 	brakeStop(scoringMini);


	

// 	// dlib::Pose2d currentpose3 = robot.odom.get_position();
// 	// double current_x3 = currentpose3.x.in(inches);
// 	// double current_y3 = currentpose3.y.in(inches);
// 	// move_to_point_adjusted(5, 0, current_x3, current_y3, true, 25);
// 	robot.move_with_ffwd(-3, 25);
// 	robot.turn_with_pid(270);
// 	robot.move_with_ffwd(-7.8, 22);
// 	pistonWing.set_value(HIGH);
// 	robot.turn_with_pid(0);
// 	pistonWing.set_value(LOW);
// 	robot.move_with_ffwd(-16.8, 21);
// 	// robot.move_with_ffwd(-12);
// }



// }
void record_map_voltages(){
	double current_voltage = 0;

	double start_time = pros::millis();

	while (current_voltage <= 12000){
		double current_time= pros::millis();
		double elapsed_time = current_time - start_time;

		//current_voltage = elapsed_time/1000 * 2;
		current_voltage = 7000;

		double current_position = robot.chassis.forward_motor_displacement().in(meters);
		double velocity = robot.chassis.forward_motor_velocity().in(au::meters_per_second);

		robot.chassis.move_voltage(volts(current_voltage));

		std::cout << elapsed_time/1000.0 << "," << velocity << std::endl;

		pros::delay(10);
	}

	robot.chassis.brake();
}

void autonomous() {
	robot.start_odom();

	// pros::Task killTime(overrideSkills);

	// pros::delay(15000); // 15 second delay

	// killTime.remove();
	
	// brakeCoast(leftDrive);
	// brakeCoast(rightDrive);

	// brakeStop(cascade);
	// brakeStop(toggle);

	// onePinAuto();
	pidTester();
	// pinnacleLeftSide();
	// pinnacleRightSide();
	// pinnacleSkills();
	// overrideSkills();
	// overrideClose();
	// overrideFar();

	dlib::Pose2d pose = robot.odom.get_position();
	pros::lcd::print(0,"x: %f", pose.x.in(inches));
	pros::lcd::print(1,"y: %f", pose.y.in(inches));
	pros::lcd::print(2,"theta: %f", pose.theta.in(degrees));
}




double start = pros::millis(); 

void opcontrol() {

	bool clawToggle = true;
	bool safeCascade = true;

	leftDrive.set_gearing(pros::MotorGears::blue);
	rightDrive.set_gearing(pros::MotorGears::blue);
	cascade.set_gearing(pros::MotorGears::green);


	while(true){

		double elapsed = pros::millis();

		// get power and turn
		double power = master.get_analog(ANALOG_LEFT_Y);
		double turn = master.get_analog(ANALOG_RIGHT_X);
		
		// leftDrive.move(power + turn);
		// rightDrive.move(power - turn);


		// piston claw toggle
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
			if (clawToggle) {
				pistonClaw.set_value(HIGH); // open claw
			} else {
				pistonClaw.set_value(LOW); // close claw
			}
			
			clawToggle = !clawToggle;
			pros::delay(250);
		}


		// CASCADE
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) { // cascade up
			if (cascadeRotation.get_position() <= 114000 && safeCascade) { // wont let cascade up if already at highest point
			cascade.move(127);
			} else if (!safeCascade) {
				cascade.move(127);
			} else {
				brakeStop(cascade);
			}
		} else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) { // cascade down
			if (cascadeRotation.get_position() >= 2000 && safeCascade) { // wont let cascade down if already at lowest point
				cascade.move(-127);
			} else if (!safeCascade) {
				cascade.move(-127);

			} else {
				brakeStop(cascade);
			}
		} else {
			brakeStop(cascade);
		}
		

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) { // turns off cascade limiter in case of emergency
			safeCascade = !safeCascade;
			pros::delay(150);
		}
		
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) { // turns left 90 degrees
			robot.turn_with_pid(imu.get_heading() - degrees(90));
		}

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) { // turns right 90 degrees
			robot.turn_with_pid(imu.get_heading() + degrees(90));
		}

		// if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
		// 	if (cascadeRotation.get_position() > 1000) {
		// 		cascade.move(127);
		// 	} else {
		// 		brakeStop(cascade);
		// 	}
		// }

		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			robot.move_with_ffwd(-13);
		}
		
		// toggle
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
			toggle.move(127);
		} else {
			brakeStop(toggle);
		}

		// toggle color sort
		// if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
			
		// }

		// auto grab
		// if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
		// 	if (clawDistance.get() < 75) {
		// 		pistonClaw.set_value(LOW); // close claw
		// 		clawToggle = true;
		// 	}
		// 	// pros::delay(10);
		// }

		// auto score
		// if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
		// 	autoScore(clawToggle);
		// }

		// first three pins in code auto
		if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
			skillStarter();
		}

		// arcade movement
		robot.chassis.arcade(power, turn);
		dlib::Pose2d pose = robot.odom.get_position();
		pros::lcd::print(0,"x: %f", pose.x.in(inches));
		pros::lcd::print(1,"y: %f", pose.y.in(inches));
		pros::lcd::print(2,"theta: %f", pose.theta.in(degrees));
		// pros::lcd::print(0, "cascadeRotation: %d", cascadeRotation.get_position());
		// pros::lcd::print(1, "clawDistance: %d", clawDistance.get());
		// printData(elapsed);
		pros::delay(20);

	}
}
