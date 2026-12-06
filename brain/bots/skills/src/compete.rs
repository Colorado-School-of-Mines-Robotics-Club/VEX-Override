use std::time::Duration;

use common::differential::Brake as _;
use evian::{drivetrain::model::Tank, math::Angle};
use shrewnit::Volts;
use vexide::{prelude::Compete, smart::motor::BrakeMode, time::sleep};

use crate::{autons::score_16, robot::Robot};

impl Compete for Robot {
	async fn disabled(&mut self) {
		println!("Disabled!");
	}

	async fn autonomous(&mut self) {
		println!("Autonomous!");

		// Bot pushes rollers and proceeds to put preload in the goal to its right.

		_ = self.drivetrain.model.drive_tank(-0.4, -0.4);

		sleep(Duration::from_millis(800)).await;

		_ = self.drivetrain.model.drive_tank(0.33, 0.33);

		sleep(Duration::from_millis(800)).await;

		_ = self.drivetrain.model.drive_tank(-0.4, -0.4);

		sleep(Duration::from_millis(800)).await;

		// After turning the rollers the bot will then turn to the right goal and head towards it.

		_ = self.drivetrain.model.drive_tank(0.5, 0.1);

		sleep(Duration::from_millis(600)).await;

		_ = self.drivetrain.model.drive_tank(0.2, 0.2);

		sleep(Duration::from_millis(1200)).await;

		/*

		// From here code will be added for the bots claw where it will release the pin onto the goal.

		_ = self.drivetrain.model.drive_tank(-0.1, -0.1);

		sleep(Duration::from_millis(200)).await;

		_ = self.drivetrain.model.drive_tank(0.0, 0.5);

		sleep(Duration::from_millis(500)).await;

		_ = self.drivetrain.model.drive_tank(0.5, 0.5);

		sleep(Duration::from_millis(500)).await;

		*/

		_ = self.drivetrain.model.drive_tank(0.0, 0.0);

	}

	async fn driver(&mut self) {
		println!("Driver!");

		let mut claw_zero = true;
		loop {
			if let Ok(controller) = self.controller.state() {
				_ = self
					.drivetrain
					.model
					.drive_tank(controller.left_stick.y(), controller.right_stick.y());

				if controller.button_r1.is_pressed() {
					self.lift.set_voltage(6.0 * Volts);
				} else if controller.button_r2.is_pressed() {
					self.lift.set_voltage(-4.5 * Volts);
				} else {
					self.lift.set_voltage(0.0 * Volts);
				}

				if controller.button_l2.is_now_pressed() {
					claw_zero = !claw_zero;
					_ = match claw_zero {
						true => self.claw_rotate.set_position_target(Angle::ZERO, 100),
						false => self
							.claw_rotate
							.set_position_target(Angle::from_degrees(180.0), 100),
					};
				}

				if controller.button_l1.is_now_pressed() {
					_ = self.claw.toggle();
				}
			}

			sleep(Duration::from_millis(5)).await;
		}
	}
}
