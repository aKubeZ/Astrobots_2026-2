package org.firstinspires.ftc.teamcode.miscellaneous;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import org.firstinspires.ftc.teamcode.BotContainer;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * Manages the controls for the DriveHeadingPID class
 * Using DoubleSuppliers for everything is honestly fun
 */
public class HybridDriveControls {
    private final GamepadEx pilot;
    private final GamepadEx copilot;

    private double previousTimestamp;
    private double deltaT = 0;
    private boolean initialized = false;
    private double movementScale = 0;
    private boolean gyroscopeCalibrating = false;
    private boolean spinning = false;

    public HybridDriveControls(GamepadEx pilot, GamepadEx copilot) {
        this.pilot = pilot;
        this.copilot = copilot;

        copilot.getGamepadButton(GamepadKeys.Button.BACK).whenReleased(() -> {
            double currentHeading = Math.atan2(
                    -copilot.getRightY(),
                    copilot.getRightX()
            ) - Math.PI / 2; // 0 now means facing forwards so

            Gyroscope.getInstance().setCurrentHeading(currentHeading);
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
        return movementScale * Constants.scaleQuad(pilot.getLeftX());
    }

    public double y() {
        if (gyroscopeCalibrating) return 0;
        return movementScale * Constants.scaleQuad(pilot.getLeftY());
    }

    public double cos() {
        if (spinning || gyroscopeCalibrating) return 0;
        return pilot.getRightX();
    }

    public double sin() {
        if (spinning || gyroscopeCalibrating) return 0;
        return -pilot.getRightY();
    }

    public double heading() {
        if (spinning || gyroscopeCalibrating) return 67;
        double sin = sin();
        double cos = cos();
        return Math.atan2(sin, cos) - Math.PI / 2;
    }

    public double turn() {
        if (!spinning || gyroscopeCalibrating || deltaT == 0) return 0;
        return movementScale * Constants.Drive.turnSpeed * Constants.scaleQuad(-pilot.getRightX());
    }

    public enum Mode {
        NONE,
        TURNING,
        HEADING
    }

    public Mode mode() {
        return spinning ? Mode.TURNING
                : Math.hypot(sin(), cos()) > 0.8
                ? Mode.HEADING
                : Mode.NONE;
    }
}
