package org.firstinspires.ftc.teamcode.miscellaneous;

import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * Gyroscope.
 * By standard, a heading of 0 should mean the robot is facing forwards,
 * and an increase in heading (except when it wraps)
 */
public class Gyroscope {
    private static Gyroscope instance = null;

    /**
     * Returns the gyroscope instance.
     * Use this instead of creating a new instance.
     * @return the gyroscope instance.
     */
    public static synchronized Gyroscope getInstance() {
        if (instance == null) instance = new Gyroscope();
        return instance;
    }

    private final IMU gyro;
    private double headingOrigin = 0;
    private Runnable calibrationListener = () -> {};

    private Gyroscope() {
        gyro = Constants.hardwareMap.get(IMU.class, "imu");
    }

    /**
     * Sets the heading origin to be such that getHeading()
     * currently returns the given heading.
     */
    public void setCurrentHeading(double heading) {
        headingOrigin = getRawHeading() - heading;
        calibrationListener.run();
    }

    /**
     * This sets the runnable that runs every time setCurrentHeading is called after
     * the heading is set. This is used to reset HybridDrive's desired heading when
     * the gyroscope offset changes.
     * @param runnable the runnable that runs when the heading offset changes.
     */
    public void setCalibrationListener(Runnable runnable) {
        calibrationListener = runnable;
    }

    /**
     * Returns the heading of the gyroscope, offset with the set value.
     * By standard, a heading of 0 should mean the robot is facing forwards,
     * and an increase in heading (except when it wraps)
     * @return heading
     */
    public double getHeading() {
        return Constants.boundCyclic(getRawHeading() - headingOrigin, -Math.PI);
    }

    /**
     * Returns the reading of the gyroscope.
     * @return gyroscope reading
     */
    public double getRawHeading() {
        return gyro.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }
}