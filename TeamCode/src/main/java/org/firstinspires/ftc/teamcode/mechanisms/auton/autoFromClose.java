package org.firstinspires.ftc.teamcode.mechanisms.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.hardware.RobotHardware;

@Autonomous(name = "autoFromClose")
public class autoFromClose extends LinearOpMode {

    RobotHardware robot = new RobotHardware();

    // =====================================================================
    // DRIVING SETTINGS
    // =====================================================================

    private static final double TILE_INCHES = 23.0;

    // Encoder ticks per inch going forward (your old calibration)
    private static final double FORWARD_TICKS_PER_INCH = 31.3;
    // Encoder ticks per inch strafing. Mecanum wheels slip a bit sideways,
    // so if strafes come up short, raise this number.
    private static final double STRAFE_TICKS_PER_INCH = 31.3;

    private static final double DRIVE_POWER = 0.5;       // top speed for drives/strafes
    private static final double MIN_DRIVE_POWER = 0.15;  // slowest speed near the end of a move
    private static final double SLOWDOWN_GAIN = 0.002;   // how early it starts slowing down
    private static final double HEADING_KP = 0.02;       // how hard it fixes drift while driving
    private static final double TURN_POWER = 0.4;        // top speed for turns
    private static final long MOVE_TIMEOUT_MS = 5000;    // safety limit per move

    // If the robot turns the WRONG way (or spins out of control while driving),
    // change this to -1.0
    private static final double TURN_SIGN = 1.0;

    // =====================================================================
    // SHOOTER SETTINGS
    // =====================================================================

    // Same values RobotHardware.init() uses. Change them if you tune better ones in "pidf test".
    private static final double SHOOTER_P = 222;
    private static final double SHOOTER_I = 0;
    private static final double SHOOTER_D = 0;
    private static final double SHOOTER_F = 35;

    // Target shooter speed in ticks per second (same units as getVelocity()).
    // 490 is what TeleOp uses (robot.rpm, the B button). Lower it if close shots go too far,
    // raise it if they fall short.
    private static final double SHOOTER_VELOCITY_CLOSE = 490;

    // Start feeding when the shooter is at least this close to the target (ticks/sec)
    private static final double READY_TOLERANCE = 25;
    // Stop feeding if the shooter drops further than this below the target (ticks/sec).
    // Bigger than READY_TOLERANCE so the gate doesn't flicker open/closed.
    private static final double DROP_TOLERANCE = 60;
    // How long the shooter must stay ready before the first pollen goes in (ms)
    private static final long AT_SPEED_HOLD_MS = 200;
    // Max time to wait for spin-up. After this, it shoots anyway so auto never gets stuck (ms)
    private static final long SPINUP_TIMEOUT_MS = 3000;
    // Total time to spend feeding/shooting pollen (ms)
    private static final long FEED_TIME_MS = 3000;

    // The heading (degrees) the robot tries to hold while driving
    private double targetHeading = 0;

    @Override
    public void runOpMode() {
        sleep(10000);
        robot.init(hardwareMap);          // also closes the blocker gate
        robot.setAutoDriveMotorMode();    // drive motors: RUN_USING_ENCODER + BRAKE

        telemetry.addLine("Autonomous ready");
        telemetry.update();

        waitForStart();

        // Hold whatever direction the robot starts facing
        targetHeading = robot.getCurrentYaw();

        if (opModeIsActive()) {

            // STEP 1: Forward 2 tiles
            driveForwardTiles(2);

            // STEP 2: Turn right 90 degrees
            turnRightDegrees(90);

            // STEP 3: Back up 0.15 tiles
            driveForwardTiles(-0.15);

            // STEP 4: Strafe right 0.1 tiles
            strafeRightTiles(0.1);

            // STEP 5: Shoot preloaded pollen
            shootPollen(SHOOTER_VELOCITY_CLOSE, FEED_TIME_MS);

            // STEP 6: Forward 1 tile
            driveForwardTiles(0.6);

            // STEP 7: Strafe right 1.25 tiles
            strafeRightTiles(1.8);
        }

        stopShooting();
        stopDriveMotors();
    }

    // =====================================================================
    // DRIVING
    // All moves are robot-centric: "forward" means the way the robot is facing.
    // They use the same wheel math as TeleOp, so "forward" here = pushing the
    // left stick forward, and "strafe right" = pushing the left stick right.
    // =====================================================================

    /** Drive forward (positive) or backward (negative) a number of tiles. */
    private void driveForwardTiles(double tiles) {
        double ticks = Math.abs(tiles) * TILE_INCHES * FORWARD_TICKS_PER_INCH;
        moveRobot(Math.signum(tiles), 0, ticks, "Forward " + tiles + " tiles");
    }

    /** Strafe right (positive) or left (negative) a number of tiles. */
    private void strafeRightTiles(double tiles) {
        double ticks = Math.abs(tiles) * TILE_INCHES * STRAFE_TICKS_PER_INCH;
        moveRobot(0, Math.signum(tiles), ticks, "Strafe right " + tiles + " tiles");
    }

    /** Turn left (positive) or right (negative) by some degrees. */
    private void turnLeftDegrees(double degrees) {
        turnToHeading(normalizeAngle(targetHeading + degrees), "Turn left " + degrees);
    }

    /** Turn right by some degrees. */
    private void turnRightDegrees(double degrees) {
        turnToHeading(normalizeAngle(targetHeading - degrees), "Turn right " + degrees);
    }

    /**
     * Moves the robot in a straight line (forward/back or sideways) until the
     * wheels have traveled targetTicks. Slows down near the end and keeps the
     * robot pointed at targetHeading the whole time.
     */
    private void moveRobot(double forwardDir, double strafeDir, double targetTicks, String label) {

        int[] start = getDrivePositions();
        long startTime = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime < MOVE_TIMEOUT_MS) {

            double traveled = averageTravel(start);
            double remaining = targetTicks - traveled;
            if (remaining <= 0) break;

            // Full speed most of the way, slowing down near the end
            double power = Range.clip(remaining * SLOWDOWN_GAIN, MIN_DRIVE_POWER, DRIVE_POWER);

            // Fix any drift so the robot keeps facing the same way
            double headingError = normalizeAngle(targetHeading - robot.getCurrentYaw());
            double turn = Range.clip(-TURN_SIGN * HEADING_KP * headingError, -0.3, 0.3);

            setMecanumPower(forwardDir * power, strafeDir * power, turn);

            telemetry.addLine(label);
            telemetry.addData("Traveled / target (ticks)", "%.0f / %.0f", traveled, targetTicks);
            telemetry.addData("Heading error", "%.1f", headingError);
            telemetry.update();
            idle();
        }

        stopDriveMotors();
        sleep(100); // let the robot settle
    }

    /** Turns in place until the robot faces heading (degrees). */
    private void turnToHeading(double heading, String label) {

        long startTime = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime < MOVE_TIMEOUT_MS) {

            double error = normalizeAngle(heading - robot.getCurrentYaw());
            if (Math.abs(error) < 1.5) break;

            // Proportional: fast when far away, slow when close
            double turnPower = Range.clip(Math.abs(error) * 0.012, 0.12, TURN_POWER);

            // Positive error = need to turn left
            double turn = -TURN_SIGN * Math.signum(error) * turnPower;
            setMecanumPower(0, 0, turn);

            telemetry.addLine(label);
            telemetry.addData("Current heading", "%.1f", robot.getCurrentYaw());
            telemetry.addData("Target heading", "%.1f", heading);
            telemetry.addData("Error", "%.1f", error);
            telemetry.update();
            idle();
        }

        stopDriveMotors();
        targetHeading = heading;  // drive straight in this new direction from now on
        sleep(100);
    }

    /**
     * Same wheel math as TeleOp.
     * forward = left stick forward, strafe = left stick right, turn = right stick right.
     */
    private void setMecanumPower(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double bl = strafe - forward - turn;
        double fr = strafe - forward + turn;
        double br = strafe + forward - turn;

        // Scale down if any wheel is over 1 so the robot still moves straight
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))));

        robot.setDrivePower(-fl / max, -fr / max, -bl / max, -br / max);
    }

    private int[] getDrivePositions() {
        return new int[] {
                robot.motorfl.getCurrentPosition(),
                robot.motorfr.getCurrentPosition(),
                robot.motorbl.getCurrentPosition(),
                robot.motorbr.getCurrentPosition()
        };
    }

    /** Average distance (ticks) the 4 wheels have moved since start. */
    private double averageTravel(int[] start) {
        int[] now = getDrivePositions();
        double total = 0;
        for (int i = 0; i < 4; i++) {
            total += Math.abs(now[i] - start[i]);
        }
        return total / 4.0;
    }

    /** Keeps an angle between -180 and 180. */
    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private void stopDriveMotors() {
        robot.motorfl.setPower(0);
        robot.motorbl.setPower(0);
        robot.motorfr.setPower(0);
        robot.motorbr.setPower(0);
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
}