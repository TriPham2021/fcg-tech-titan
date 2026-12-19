
package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.MecanumDrive;

public class LocalizationTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        if (TuningOpModes.DRIVE_CLASS.equals(MecanumDrive.class)) {

            MecanumDrive drive = new MecanumDrive(
                    hardwareMap,
                    new Pose2d(0, 0, 0)
            );

            telemetry.addLine("Tank Drive + Pinpoint initialized");
            telemetry.addLine("Waiting for start...");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {

                // Tank drive inputs
                double leftPower = -gamepad1.left_stick_y;
                double rightPower = -gamepad1.right_stick_y;

                // Convert tank inputs to mecanum commands
                double forward = (leftPower + rightPower) / 2.0;
                double turn = (rightPower - leftPower) / 2.0;

                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(forward, 0),
                        turn
                ));

                // Update odometry
                drive.updatePoseEstimate();

                Pose2d pose = drive.localizer.getPose();

                // Driver Station telemetry
                telemetry.addData("Left Power", "%.2f", leftPower);
                telemetry.addData("Right Power", "%.2f", rightPower);
                telemetry.addData("X Position (in)", "%.2f",
                        pose.position.x);
                telemetry.addData("Y Position (in)", "%.2f",
                        pose.position.y);
                telemetry.addData("Heading (deg)", "%.2f",
                        Math.toDegrees(pose.heading.toDouble()));

                telemetry.update();

                // Dashboard visualization
                TelemetryPacket packet = new TelemetryPacket();
                packet.fieldOverlay().setStroke("#3F51B5");

                Drawing.drawRobot(packet.fieldOverlay(), pose);

                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }

            // Stop drivetrain
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(0, 0),
                    0
            ));

        } else {
            throw new RuntimeException("Unsupported drive class");
        }
    }
}
