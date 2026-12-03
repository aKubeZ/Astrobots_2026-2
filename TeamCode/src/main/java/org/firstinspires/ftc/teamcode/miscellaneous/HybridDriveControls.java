package org.firstinspires.ftc.teamcode.miscellaneous;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.commands.HybridDrive;

/*
 * Drive controls:
 *     copilot BACK, when released, 'resets the gyroscope' using copilot right joystick
 *
 *     pilot left joystick = translational movement
 *         disabled by copilot BACK
 *         pilot RT can lower the magnitude
 *         pilot LT can raise the magnitude for diagonals (?)
 *
 *     pilot right joystick = rotational movement:
 *         disabled by copilot BACK
 *
 *         if pilot LB
 *             where the joystick points is where the robot points to
 *             e.g., joystick right = robot points to right
 *             pilot RT CAN'T lower the magnitude (how would that even work)
 *         if not pilot LB
 *             joystick right = spin right;
 *             joystick left = spin left
 *             pilot RT can lower the magnitude
 *             pilot LT can raise the magnitude
 *
 *         if pilot RB
 *             the robot does not try to maintain its orientation,
 *             i.e., when joystick released, the robot continues 'drifting' rotationally,
 *             and if the robot is forced against a wall, the robot aligns itself with the wall
 *         if not pilot RB
 *             the robot tries to maintain its orientation,
 *             i.e., when joystick released, the robot does not 'drift' rotationally,
 *             and if the robot is forced against a wall, the robot does not align itself with the wall
 */

/**
 * Manages the controls for the DriveHeadingPID class
 * Using DoubleSuppliers for everything is honestly fun
 */
public class HybridDriveControls {
    private GamepadEx pilot;
    private GamepadEx copilot;

    private double previousTimestamp;
    private double deltaT = 0;
    private boolean initialized = false;
    private double movementScale = 0;
    private boolean gyroscopeCalibrating = false;
    private boolean spinning = false;
    private Runnable resetGyroscope;

    public HybridDriveControls(GamepadEx pilot, GamepadEx copilot) {
        this.pilot = pilot;
        this.copilot = copilot;
    }

    /**
     * Sets the runnable called when the gyroscope is reset.
     * Only run this once.
     * THIS IS SO STUPID WHY AM I DOING THIS
     * @param runnable
     */
    public void setResetGyroscope(Runnable runnable) {
        this.resetGyroscope = runnable;
        copilot.getGamepadButton(GamepadKeys.Button.BACK).whenReleased(() -> {
            double currentHeading = Math.atan2(
                    -copilot.getRightY(),
                    copilot.getRightX()
            ) - Math.PI / 2; // 0 now means facing forwards so

            Gyroscope.getInstance().setCurrentHeading(currentHeading);
            resetGyroscope.run();
        }); // reset gyro when B is released
    }

    /**
     * Run this function before you access the suppliers.
     */
    public void update() {
        // previous timestamp
        if (!initialized) {
            previousTimestamp = BotContainer.timestamp();
            initialized = true;
        } else {
            deltaT = BotContainer.timestamp() - previousTimestamp;
            previousTimestamp = BotContainer.timestamp();
        }

        movementScale = 1
                - 0.75 * pilot.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)
                + pilot.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER); // bro if this works :sob:

        gyroscopeCalibrating = copilot.getGamepadButton(GamepadKeys.Button.BACK).get();
        spinning = !pilot.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).get();
    }

    public double x() {
        if (gyroscopeCalibrating) return 0;
        return movementScale * pilot.getLeftX();
    }

    public double y() {
        if (gyroscopeCalibrating) return 0;
        return movementScale * pilot.getLeftY();
    }

    public double cos() {
        if (spinning || gyroscopeCalibrating) return 0;
        return pilot.getRightX();
    }

    public double sin() {
        if (spinning || gyroscopeCalibrating) return 0;
        return -pilot.getRightY();
    }

    public double turn() {
        if (!spinning || gyroscopeCalibrating || deltaT == 0) return 0;
        return movementScale * Constants.Drive.turnSpeed * deltaT * -pilot.getRightX();
    }

    public boolean sustainHeading() {
        if (gyroscopeCalibrating) return false;
        return !pilot.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).get();
    }
}
