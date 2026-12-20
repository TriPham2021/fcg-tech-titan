
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Tank Drive + Odometry", group = "Drive")
public class TankDriveTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {

        // Initialize drivetrain and Pinpoint localization
        MecanumDrive drive = new MecanumDrive(
                hardwareMap,
                new Pose2d(0, 0, 0)
        );
        DcMotor shooter = hardwareMap.get(DcMotor.class, "shooter");
        DcMotor frontIntake = hardwareMap.get(DcMotor.class, "frontIntake");
        DcMotor backIntake = hardwareMap.get(DcMotor.class, "backIntake");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        backIntake.setDirection(DcMotorSimple.Direction.REVERSE);

        frontIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Tank Drive initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Control shooter power
            if (gamepad1.b) {
                shooter.setPower(1);
            } else {
                shooter.setPower(0);
            }

            // Add power to telemetry
            telemetry.addData("Shooter", gamepad1.b ? "ON" : "OFF");

            // Control intake power
            if (gamepad1.x) {
                frontIntake.setPower(1);
                backIntake.setPower(1);
            } else {
                frontIntake.setPower(0);
                backIntake.setPower(0);
            }

            // Add power to telemetry
            telemetry.addData("Intake", gamepad1.x ? "ON" : "OFF");

            // Read tank drive inputs
            double leftPower = -gamepad1.left_stick_y;
            double rightPower = -gamepad1.right_stick_y;

            // Convert tank inputs into forward and rotational commands
            double forward = (leftPower + rightPower) / 2.0;
            double turn = (rightPower - leftPower) / 2.0;

            // Command drivetrain
            drive.setDrivePowers(
                    new PoseVelocity2d(
                            new Vector2d(forward, 0),
                            turn
                    )
            );

            // Update Pinpoint localization
            drive.updatePoseEstimate();

            // Read estimated robot pose
            Pose2d pose = drive.localizer.getPose();;

            // Display telemetry
            telemetry.addData("Left Power", "%.2f", leftPower);
            telemetry.addData("Right Power", "%.2f", rightPower);

            telemetry.addData("X Position", "%.2f in",
                    pose.position.x);

            telemetry.addData("Y Position", "%.2f in",
                    pose.position.y);

            telemetry.addData("Heading", "%.2f degrees",
                    Math.toDegrees(pose.heading.toDouble()));

            telemetry.update();
        }

        // Stop drivetrain when OpMode ends
        drive.setDrivePowers(
                new PoseVelocity2d(
                        new Vector2d(0, 0),
                        0
                )
        );
    }
}
