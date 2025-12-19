package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "AutoSquare", group = "RoadRunner")
public class AutoSquare extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Define the side length of the square in inches
        final double SIDE_LENGTH = 10.0;

        // Define the starting pose of the robot.
        // We start at (0, 0) on the field, facing forward (0 radians).
        Pose2d beginPose = new Pose2d(0, 0, 0);

        // Initialize the MecanumDrive class.
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

        Action driveSquare = drive.actionBuilder(beginPose)

                // 1. Drive forward to the first corner (0, 24)
                .lineToY(SIDE_LENGTH)

                // 2. Turn 90 degrees left
                .turn(Math.toRadians(90))

                // 3. Drive "forward" (now left) to the second corner (-24, 24)
                .lineToX(-SIDE_LENGTH)

                // 4. Turn 90 degrees left
                .turn(Math.toRadians(90))

                // 5. Drive "forward" (now back) to the third corner (-24, 0)
                .lineToY(-SIDE_LENGTH)

                // 6. Turn 90 degrees left
                .turn(Math.toRadians(90))

                // 7. Drive "forward" (now right) back to the start (0, 0)
                .lineToX(SIDE_LENGTH)

                // 8. Turn 90 degrees left to face the original direction
                .turn(Math.toRadians(90))

                // The build() method finalizes the action
                .build();


        telemetry.addLine("Initialization Complete. Ready to start.");
        telemetry.addLine("Robot will drive in a " + SIDE_LENGTH + "x" + SIDE_LENGTH + " inch square.");
        telemetry.update();

        // Wait for the user to press the "Start" button on the Driver Hub
        waitForStart();

        // Check if the OpMode has been stopped (e.g., user pressed "Stop")
        if (isStopRequested()) return;

        // Run the entire "driveSquare" action sequence.
        //Actions.runBlocking(driveSquare);

        // NOTE: If the robot *still* doesn't move, it is 100% because
        // your tuning values in MecanumDrive.java -> Params are all zero.
        // You MUST tune the robot first.
    }
}