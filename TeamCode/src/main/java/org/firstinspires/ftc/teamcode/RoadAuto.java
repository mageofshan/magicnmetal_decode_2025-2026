package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * RoadAuto.java - Roadrunner-based Autonomous with helper methods
 *
 * Robot Specs:
 * - Wheel Diameter: 104mm (4.094 inches)
 * - Motor: goBILDA Yellowjacket Planetary
 * - Gear Ratio: 19:2:1
 * - CPR: 537.6 counts per revolution
 * - Drive Motors: All forward direction
 *
 * Encoder Calculation:
 * - Wheel Circumference: 104mm × π = 326.73mm
 * - Ticks per mm: 537.6 / 326.73 = 1.6455 ticks/mm
 * - Ticks per inch: 537.6 / 4.094 = 131.35 ticks/inch
 */
@Autonomous(name = "RoadAuto", group = "Autonomous")
public class RoadAuto extends LinearOpMode {

    private MecanumDrive drive;
    private AutoHelper autoHelper;

    @Override
    public void runOpMode() {

        // Initialize drive
        Pose2d initialPose = new Pose2d(0, 0, 0);
        drive = new MecanumDrive(hardwareMap, initialPose);

        // Initialize helper
        autoHelper = new AutoHelper(drive, this);

        telemetry.addLine("Ready to start autonomous");
        telemetry.update();

        waitForStart();

        // ===== AUTONOMOUS ROUTINE =====
        // Customize this section with your desired movements

        while (opModeIsActive()) {
            // Example: Move forward 24 inches
            autoHelper.moveForward(24);

            // Example: Move backward 12 inches
            autoHelper.moveBackward(12);

            // Example: Strafe right 18 inches
            autoHelper.strafeRight(18);

            // Example: Strafe left 18 inches
            autoHelper.strafeLeft(18);

            // Example: Turn right 90 degrees
            autoHelper.turnDegrees(90);

            // Example: Turn left 90 degrees
            autoHelper.turnDegrees(-90);

            telemetry.addLine("Autonomous complete!");
            telemetry.update();
        }
        if (isStopRequested()) return;
    }
}

/**
 * Helper class with convenient methods for autonomous movement
 * All distances in inches, all angles in degrees
 */
class AutoHelper {

    private MecanumDrive drive;
    private LinearOpMode opMode;

    // Encoder calculations
    private static final double WHEEL_DIAMETER_MM = 104.0;
    private static final double WHEEL_DIAMETER_INCHES = 4.094;
    private static final double GEAR_RATIO = 19.0 / 2.0; // 19:2 = 9.5:1
    private static final double CPR = 537.6;

    // Derived values
    private static final double WHEEL_CIRCUMFERENCE_MM = WHEEL_DIAMETER_MM * Math.PI;
    private static final double TICKS_PER_MM = CPR / WHEEL_CIRCUMFERENCE_MM;
    private static final double TICKS_PER_INCH = CPR / (WHEEL_DIAMETER_INCHES * Math.PI);

    public AutoHelper(MecanumDrive drive, LinearOpMode opMode) {
        this.drive = drive;
        this.opMode = opMode;

        opMode.telemetry.addData("Ticks per Inch", TICKS_PER_INCH);
        opMode.telemetry.addData("Ticks per MM", TICKS_PER_MM);
        opMode.telemetry.update();
    }

    /**
     * Move robot forward (positive Y direction)
     *
     * @param inches Distance to move forward
     */
    public void moveForward(double inches) {
//        opMode.telemetry.addData("Moving", "Forward %.2f inches", inches);
//        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double targetY = currentPose.position.y + inches;

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToY(targetY);

        executeAction(tab.build());
        opMode.telemetry.addData("Moving", "Forward %.2f inches", inches);
        opMode.telemetry.update();
    }

    /**
     * Move robot backward (negative Y direction)
     *
     * @param inches Distance to move backward
     */
    public void moveBackward(double inches) {
        opMode.telemetry.addData("Moving", "Backward %.2f inches", inches);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double targetY = currentPose.position.y - inches;

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToY(targetY);

        executeAction(tab.build());
    }

    /**
     * Strafe robot right (negative X direction)
     *
     * @param inches Distance to strafe right
     */
    public void strafeRight(double inches) {
        opMode.telemetry.addData("Moving", "Strafe Right %.2f inches", inches);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double targetX = currentPose.position.x - inches;

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToX(targetX);

        executeAction(tab.build());
    }

    /**
     * Strafe robot left (positive X direction)
     *
     * @param inches Distance to strafe left
     */
    public void strafeLeft(double inches) {
        opMode.telemetry.addData("Moving", "Strafe Left %.2f inches", inches);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double targetX = currentPose.position.x + inches;

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToX(targetX);

        executeAction(tab.build());
    }

    /**
     * Turn robot to absolute heading
     * Positive = counterclockwise, Negative = clockwise
     *
     * @param degrees Degrees to turn (absolute heading)
     */
    public void turnDegrees(double degrees) {
        opMode.telemetry.addData("Turning", "%.2f degrees", degrees);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double radians = Math.toRadians(degrees);

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .turnTo(radians);

        executeAction(tab.build());
    }

    /**
     * Move to absolute position with specified heading
     * Roadrunner will plan optimal path
     *
     * @param x Target X position in inches
     * @param y Target Y position in inches
     * @param headingDegrees Target heading in degrees
     */
    public void moveToPosition(double x, double y, double headingDegrees) {
        opMode.telemetry.addData("Moving to", "X:%.2f Y:%.2f H:%.2f°", x, y, headingDegrees);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();
        double headingRadians = Math.toRadians(headingDegrees);

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToXSplineHeading(x, headingRadians)
                .lineToY(y);

        executeAction(tab.build());
    }

    /**
     * Move to position then turn to heading (two-step)
     *
     * @param x Target X position in inches
     * @param y Target Y position in inches
     * @param headingDegrees Target heading in degrees
     */
    public void moveAndTurn(double x, double y, double headingDegrees) {
        opMode.telemetry.addData("Moving to", "X:%.2f Y:%.2f then turning to %.2f°", x, y, headingDegrees);
        opMode.telemetry.update();

        // First move to position
        Pose2d currentPose = drive.localizer.getPose();
        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToXLinearHeading(x, currentPose.heading)
                .lineToY(y);

        executeAction(tab.build());

        // Then turn to heading
        turnDegrees(headingDegrees);
    }

    /**
     * Move in a straight line to target position maintaining current heading
     *
     * @param x Target X in inches
     * @param y Target Y in inches
     */
    public void moveToPositionLinear(double x, double y) {
        opMode.telemetry.addData("Moving to", "X:%.2f Y:%.2f (linear)", x, y);
        opMode.telemetry.update();

        Pose2d currentPose = drive.localizer.getPose();

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToXLinearHeading(x, currentPose.heading)
                .lineToY(y);

        executeAction(tab.build());
    }

    /**
     * Strafe in a specific direction with specified distance
     * Direction: 0° = right, 90° = forward, 180° = left, 270° = backward
     *
     * @param inches Distance to move
     * @param directionDegrees Direction of movement in degrees
     */
    public void moveInDirection(double inches, double directionDegrees) {
        opMode.telemetry.addData("Moving", "%.2f inches at %.2f°", inches, directionDegrees);
        opMode.telemetry.update();

        double radians = Math.toRadians(directionDegrees);
        Pose2d currentPose = drive.localizer.getPose();

        // Calculate end position
        double deltaX = inches * Math.cos(radians);
        double deltaY = inches * Math.sin(radians);
        double endX = currentPose.position.x + deltaX;
        double endY = currentPose.position.y + deltaY;

        TrajectoryActionBuilder tab = drive.actionBuilder(currentPose)
                .lineToXLinearHeading(endX, currentPose.heading)
                .lineToY(endY);

        executeAction(tab.build());
    }

    /**
     * Execute an action and run it until complete
     * Continuously updates pose estimate during execution
     *
     * @param action Action to execute
     */
    private void executeAction(Action action) {
        TelemetryPacket packet = new TelemetryPacket();

        while (opMode.opModeIsActive() && action.run(packet)) {
            drive.updatePoseEstimate();
        }

        // Final pose update
        drive.updatePoseEstimate();
    }

    /**
     * Wait for specified time (in milliseconds)
     *
     * @param milliseconds Time to wait
     */
    public void waitBro(long milliseconds) {
        opMode.telemetry.addData("Waiting", "%d ms", milliseconds);
        opMode.telemetry.update();

        try {
            Thread.sleep(milliseconds);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /**
     * Get current robot position X
     */
    public double getCurrentX() {
        return drive.localizer.getPose().position.x;
    }

    /**
     * Get current robot position Y
     */
    public double getCurrentY() {
        return drive.localizer.getPose().position.y;
    }

    /**
     * Get current robot heading in degrees
     */
    public double getCurrentHeadingDegrees() {
        return Math.toDegrees(drive.localizer.getPose().heading.toDouble());
    }

    /**
     * Get current robot heading in radians
     */
    public double getCurrentHeadingRadians() {
        return drive.localizer.getPose().heading.toDouble();
    }

    /**
     * Print current pose to telemetry
     */
    public void printCurrentPose() {
        opMode.telemetry.addLine("\n=== CURRENT POSE ===");
        opMode.telemetry.addData("X", "%.2f inches", getCurrentX());
        opMode.telemetry.addData("Y", "%.2f inches", getCurrentY());
        opMode.telemetry.addData("Heading", "%.2f° (%.4f rad)", getCurrentHeadingDegrees(), getCurrentHeadingRadians());
        opMode.telemetry.update();
    }
}