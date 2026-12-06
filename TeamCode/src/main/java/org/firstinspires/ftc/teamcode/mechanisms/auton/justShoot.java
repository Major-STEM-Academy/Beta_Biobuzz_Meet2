package org.firstinspires.ftc.teamcode.mechanisms.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.mechanisms.hardware.RobotHardware;

@Autonomous(name = "justShoot")
public class justShoot extends LinearOpMode {

    RobotHardware robot = new RobotHardware();

    // Encoder calibration
    double ticksPerInch = 31.3;

    // ---------------- SHOOTER PIDF ----------------
    // Same values RobotHardware.init() uses. Change them if you tune better ones in "pidf test".
    private static final double SHOOTER_P = 222;
    private static final double SHOOTER_I = 0;
    private static final double SHOOTER_D = 0;
    private static final double SHOOTER_F = 35;

    // Target shooter speed in ticks per second (same units as getVelocity()).
    // 490 is what TeleOp uses (robot.rpm, the B button). Raise it if far shots fall short.
    private static final double SHOOTER_VELOCITY_FAR = 490;

    // Start feeding when the shooter is at least this close to the target (ticks/sec)
    private static final double READY_TOLERANCE = 25;
    // Stop feeding if the shooter drops further than this below the target (ticks/sec).
    // Bigger than READY_TOLERANCE so the gate doesn't flicker open/closed.
    private static final double DROP_TOLERANCE = 60;
    // How long the shooter must stay ready before the first pollen goes in (ms)
    private static final long AT_SPEED_HOLD_MS = 150;
    // Max time to wait for spin-up. After this, it shoots anyway so auto never gets stuck (ms)
    private static final long SPINUP_TIMEOUT_MS = 3000;
    // Total time to spend feeding/shooting pollen (ms)
    private static final long FEED_TIME_MS = 3000;

    @Override
    public void runOpMode() {

        robot.init(hardwareMap);          // also closes the blocker gate
        robot.setAutoDriveMotorMode();

        telemetry.addLine("Autonomous ready");
        telemetry.update();

        waitForStart();

        int oneTile = (int) Math.ceil(ticksPerInch * 23.0);

        if (opModeIsActive()) {

            // STEP 1: Shoot preloaded pollen using PIDF velocity control
            shootPollen(SHOOTER_VELOCITY_FAR, FEED_TIME_MS);

            // STEP 2: Drive forward 3 tiles
//            driveMotors(oneTile * 3, oneTile * 3, oneTile * 3, oneTile * 3, 0.35, true, robot.getCurrentYaw());

            // STEP 3: Turn 90 degrees
//            double currentYaw = robot.imu
//                    .getRobotYawPitchRollAngles()
//                    .getYaw(AngleUnit.DEGREES);
//
//            double targetYaw = currentYaw + 90;
//
//            // Normalize target angle
//            while (targetYaw > 180) targetYaw -= 360;
//            while (targetYaw < -180) targetYaw += 360;
//
//            turnToTargetYaw(targetYaw, 0.35, 3000);
//
//            // STEP 4: Drive backward 1 tile
//            driveMotors(-oneTile, -oneTile, -oneTile, -oneTile, 0.35, true, robot.getCurrentYaw());
        }

        stopShooting();
        stopDriveMotors();
    }

    // =====================================================================
    // SHOOTER
    // =====================================================================

    /**
     * Spins the shooter up to targetVelocity with PIDF and waits until it's ready.
     * Then it opens the blocker gate and runs the intake to feed pollen.
     * If the shooter slows down after a shot, it closes the gate and pauses the
     * intake until the shooter is back at speed, so every pollen leaves at the same speed.
     */
    private void shootPollen(double targetVelocity, long feedTimeMs) {

        // Gate closed while spinning up so no pollen goes in early
        robot.servoblocker.setPosition(robot.servoClose);

        // Apply PIDF and start spinning
        robot.motorshoot.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.motorshoot.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F)
        );
        robot.motorshoot.setVelocity(targetVelocity);

        // ---- Spin up ----
        long spinupStart = System.currentTimeMillis();
        long atSpeedSince = -1;
        boolean spunUp = false;

        while (opModeIsActive() &&
                System.currentTimeMillis() - spinupStart < SPINUP_TIMEOUT_MS) {

            double velocity = robot.motorshoot.getVelocity();
            boolean ready = velocity >= targetVelocity - READY_TOLERANCE;

            if (ready) {
                if (atSpeedSince < 0) atSpeedSince = System.currentTimeMillis();
                if (System.currentTimeMillis() - atSpeedSince >= AT_SPEED_HOLD_MS) {
                    spunUp = true;
                    break;
                }
            } else {
                atSpeedSince = -1;
            }

            telemetry.addLine("Shooter spinning up");
            telemetry.addData("Shooter velocity", velocity);
            telemetry.addData("Shooter target", targetVelocity);
            telemetry.update();
            idle();
        }

        // If it never reached speed, shoot anyway instead of doing nothing
        boolean forceFeed = !spunUp;

        // ---- Feed pollen ----
        long feedStart = System.currentTimeMillis();
        boolean feeding = false;

        while (opModeIsActive() &&
                System.currentTimeMillis() - feedStart < feedTimeMs) {

            double velocity = robot.motorshoot.getVelocity();

            boolean shouldFeed;
            if (forceFeed) {
                shouldFeed = true;
            } else if (feeding) {
                // keep feeding unless it dropped a lot
                shouldFeed = velocity >= targetVelocity - DROP_TOLERANCE;
            } else {
                // only start feeding again once it's back up to speed
                shouldFeed = velocity >= targetVelocity - READY_TOLERANCE;
            }

            if (shouldFeed && !feeding) {
                robot.servoblocker.setPosition(robot.servoOpen);   // open gate
                robot.spinBothIntakes();                            // push pollen in
                feeding = true;
            } else if (!shouldFeed && feeding) {
                robot.stopIntake();
                robot.servoblocker.setPosition(robot.servoClose);  // close gate
                feeding = false;
            }

            telemetry.addLine("Shooting pollen");
            if (forceFeed) telemetry.addLine("WARNING: shooter never reached speed");
            telemetry.addData("Shooter velocity", velocity);
            telemetry.addData("Shooter target", targetVelocity);
            telemetry.addData("Feeding", feeding);
            telemetry.update();
            idle();
        }

        stopShooting();
    }

    private void stopShooting() {
        robot.stopIntake();
        robot.servoblocker.setPosition(robot.servoClose);
        robot.motorshoot.setVelocity(0);
    }

    // =====================================================================
    // DRIVING (unchanged)
    // =====================================================================

    private void driveMotors(
            int flTarget,
            int blTarget,
            int frTarget,
            int brTarget,
            double power,
            boolean bKeepYaw,
            double targetYaw) {

        double currentYaw;
        double yawError;
        double powerDeltaPct;
        double powerL;
        double powerR;

        int direction;

        // Reset encoders
        robot.motorfl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorbl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorfr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorbr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Set target positions
        robot.motorfl.setTargetPosition(-flTarget);
        robot.motorbl.setTargetPosition(-blTarget);
        robot.motorfr.setTargetPosition(frTarget);
        robot.motorbr.setTargetPosition(-brTarget);

        // Set run mode
        robot.motorfl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorbl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorfr.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorbr.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // RUN_TO_POSITION uses positive power magnitudes.
        robot.motorfl.setPower(power);
        robot.motorbl.setPower(power);
        robot.motorfr.setPower(power);
        robot.motorbr.setPower(power);

        // Heading correction only works for straight movements
        if (!(flTarget == blTarget &&
                flTarget == frTarget &&
                flTarget == brTarget)) {

            bKeepYaw = false;
        }

        direction = (flTarget > 0) ? 1 : -1;

        // Movement timeout
        long startTime = System.currentTimeMillis();
        long timeout = 5000;

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime < timeout &&
                (robot.motorfl.isBusy() ||
                        robot.motorbl.isBusy() ||
                        robot.motorfr.isBusy() ||
                        robot.motorbr.isBusy())) {

            if (bKeepYaw) {

                currentYaw = robot.imu
                        .getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.DEGREES);

                // Normalize heading error
                yawError = targetYaw - currentYaw;

                while (yawError > 180) yawError -= 360;
                while (yawError < -180) yawError += 360;

                // Calculate correction amount
                powerDeltaPct = Math.min(
                        Math.abs(yawError) / 2.0 * 0.25,
                        0.25
                );

                if (yawError > 0) {

                    powerL = power * (1 - direction * powerDeltaPct);
                    powerR = power * (1 + direction * powerDeltaPct);

                } else {

                    powerL = power * (1 + direction * powerDeltaPct);
                    powerR = power * (1 - direction * powerDeltaPct);
                }

                // Keep power within valid limits
                powerL = Math.max(0, Math.min(1.0, powerL));
                powerR = Math.max(0, Math.min(1.0, powerR));

                robot.motorfl.setPower(powerL);
                robot.motorbl.setPower(powerL);
                robot.motorfr.setPower(powerR);
                robot.motorbr.setPower(powerR);
            }

            idle();
        }

        stopDriveMotors();
    }


    private void driveStrafe(
            int flTarget,
            int blTarget,
            int frTarget,
            int brTarget,
            double power,
            boolean bKeepYaw,
            double targetYaw) {

        // Reset encoders
        robot.motorfl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorbl.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorfr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.motorbr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Set target positions
        robot.motorfl.setTargetPosition(flTarget);
        robot.motorbl.setTargetPosition(blTarget);
        robot.motorfr.setTargetPosition(frTarget);
        robot.motorbr.setTargetPosition(brTarget);

        // Set run mode
        robot.motorfl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorbl.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorfr.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.motorbr.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Positive power magnitudes.
        // Encoder target signs determine each wheel's direction.
        robot.motorfl.setPower(power);
        robot.motorbl.setPower(power);
        robot.motorfr.setPower(power);
        robot.motorbr.setPower(power);

        // Timeout
        long startTime = System.currentTimeMillis();
        long timeout = 5000;

        // Heading correction is intentionally not applied here.
        // Strafing requires a different correction calculation.

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime < timeout &&
                (robot.motorfl.isBusy() ||
                        robot.motorbl.isBusy() ||
                        robot.motorfr.isBusy() ||
                        robot.motorbr.isBusy())) {

            idle();
        }

        stopDriveMotors();
    }


    private void turnToTargetYaw(
            double targetYawDegree,
            double power,
            long maxAllowedTimeInMills) {

        long startTime = System.currentTimeMillis();

        double currentYaw;
        double error;

        // Switch out of RUN_TO_POSITION before turning
        robot.motorfl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.motorbl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.motorfr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.motorbr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime <
                        maxAllowedTimeInMills) {

            currentYaw = robot.imu
                    .getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.DEGREES);

            // Calculate and normalize angle error
            error = targetYawDegree - currentYaw;

            while (error > 180) error -= 360;
            while (error < -180) error += 360;

            // Stop when close enough
            if (Math.abs(error) < 1.5) {
                break;
            }

            // Proportional turning power
            double turnPower = Math.abs(error) * 0.012;

            turnPower = Math.min(turnPower, power);
            turnPower = Math.max(turnPower, 0.12);

            // Determine turn direction
            double direction = Math.signum(error);

            // Opposite motor directions rotate the robot
            robot.motorfl.setPower(-direction * turnPower);
            robot.motorbl.setPower(-direction * turnPower);
            robot.motorfr.setPower(direction * turnPower);
            robot.motorbr.setPower(direction * turnPower);

            telemetry.addData("Current yaw", currentYaw);
            telemetry.addData("Target yaw", targetYawDegree);
            telemetry.addData("Error", error);
            telemetry.addData("Turn power", turnPower);
            telemetry.update();

            idle();
        }

        stopDriveMotors();
    }


    private void stopDriveMotors() {

        robot.motorfl.setPower(0);
        robot.motorbl.setPower(0);
        robot.motorfr.setPower(0);
        robot.motorbr.setPower(0);
    }
}