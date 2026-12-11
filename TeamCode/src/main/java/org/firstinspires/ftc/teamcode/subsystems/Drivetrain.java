package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Drivetrain subsystem.
 */
public class Drivetrain extends SubsystemBase {
    /**
     * A data class that stores 4 pairs of doubles corresponding to each motor.
     */
    public static class DriveState {
        public final double flEncoding;
        public final double frEncoding;
        public final double blEncoding;
        public final double brEncoding;
        public final double flPower;
        public final double frPower;
        public final double blPower;
        public final double brPower;
        public DriveState(
                double flEncoding, double frEncoding, double blEncoding, double brEncoding,
                double flPower, double frPower, double blPower, double brPower
        ) {
            this.flEncoding = flEncoding;
            this.frEncoding = frEncoding;
            this.blEncoding = blEncoding;
            this.brEncoding = brEncoding;
            this.flPower = flPower;
            this.frPower = frPower;
            this.blPower = blPower;
            this.brPower = brPower;
        }
    }


    private static Drivetrain instance = null;

    /**
     * Returns the instance of the drivetrain subsystem,
     * use this instead of constructing an instance.
     * @return the drivetrain instance.
     */
    public static synchronized Drivetrain getInstance() {
        if (instance == null) instance = new Drivetrain();
        return instance;
    }

    private final DcMotorEx motorFL;
    private final DcMotorEx motorFR;
    private final DcMotorEx motorBL;
    private final DcMotorEx motorBR;
    private final boolean disabled = !Constants.Subsystems.drivetrain;

    private Drivetrain() {
        motorFL = disabled ? null : Constants.hardwareMap.get(DcMotorEx.class, "fl");
        motorFR = disabled ? null : Constants.hardwareMap.get(DcMotorEx.class, "fr");
        motorBL = disabled ? null : Constants.hardwareMap.get(DcMotorEx.class, "bl");
        motorBR = disabled ? null : Constants.hardwareMap.get(DcMotorEx.class, "br");
        if (disabled) return;
        resetZeroPowerBehavior();
    }

    /**
     * Sets the drivetrain motors to brake or to just float based on
     * Constants.AutoConstants.neutralDrivetrain.
     */
    public void resetZeroPowerBehavior() {
        if (disabled) return;
        if (Constants.Drive.neutralDrivetrain) {
            motorFL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorFR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorBL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorBR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } else {
            motorFL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motorFR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motorBL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motorBR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /**
     * Drives the robot using robot centric.
     * @param x positive moves it right, negative moves it left
     * @param y positive moves it forwards, negative moves it backwards
     * @param rot positive spins it counter-clockwise, negative spins it clockwise
     */
    public void driveRobotCentric(double x, double y, double rot) {
        if (disabled) return;

        double denominator = Math.abs(y) + Math.abs(x) + Math.abs(rot); // if this works
        double magnitude = Math.hypot(x, y);
        x /= magnitude;
        y /= magnitude;

//        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rot), 1);
        motorFL.setPower(Constants.voltageComp(magnitude * (
                Constants.Drive.Coeffs.flY * y
                + Constants.Drive.Coeffs.flX * x
                + Constants.Drive.Coeffs.flRot * rot
        ) / denominator));
        motorFR.setPower(Constants.voltageComp(magnitude * (
                Constants.Drive.Coeffs.frY * y
                        + Constants.Drive.Coeffs.frX * x
                        + Constants.Drive.Coeffs.frRot * rot
        ) / denominator));
        motorBL.setPower(Constants.voltageComp(magnitude * (
                Constants.Drive.Coeffs.blY * y
                        + Constants.Drive.Coeffs.blX * x
                        + Constants.Drive.Coeffs.blRot * rot
        ) / denominator));
        motorBR.setPower(Constants.voltageComp(magnitude * (
                Constants.Drive.Coeffs.brY * y
                        + Constants.Drive.Coeffs.brX * x
                        + Constants.Drive.Coeffs.brRot * rot
        ) / denominator));
    }

     /**
     * Drives the robot using field centric
     * @param x positive moves it right, negative moves it left
     * @param y positive moves it forwards, negative moves it backwards
     * @param rot positive spins it counter-clockwise, negative spins it clockwise
     * @param heading the absolute heading; origin is set by headingOrigin
     */
    public void driveFieldCentric(double x, double y, double rot, double heading) {
        if (disabled) return;
        /*
            [ cos   -sin ] [ x ] = [ x cos - y sin ]
            [ sin    cos ] [ y ] = [ x sin + y cos ]
         */
        double angle = -heading; // why the hell did i unflip it before
        double sin = Math.sin(angle);
        double cos = Math.cos(angle);
        double robotX = x * cos - y * sin;
        double robotY = x * sin + y * cos;
        driveRobotCentric(robotX, robotY, rot);
    }

    /**
     * Drives the robot using field centric, but with each input bounded by the constant,
     * and the field centric is relative to the gyroscope zero.
     * @param x positive moves it right, negative moves it left
     * @param y positive moves it forwards, negative moves it backwards
     * @param rot positive spins it counter-clockwise, negative spins it clockwise
     * @param heading the where the robot thinks it's heading
     */
    public void driveFieldAuto(double x, double y, double rot, double heading) {
        if (disabled) return;
        double bound = Constants.Drive.driveMax;
        double boundedX = Math.max(Math.min(x, bound), -bound);
        double boundedY = Math.max(Math.min(y, bound), -bound);
        double boundedRot = Math.max(Math.min(rot, bound), -bound);
        driveFieldCentric(boundedX, boundedY, boundedRot, heading);
    }

    /**
     * Halts every motor.
     */
    public void brake() {
        if (disabled) return;
        motorFL.setPower(0);
        motorFR.setPower(0);
        motorBL.setPower(0);
        motorBR.setPower(0);
    }

    public void setFLPower(double power) {
        if (disabled) return;
        motorFL.setPower(Constants.voltageComp(power));
    }

    public void setFRPower(double power) {
        if (disabled) return;
        motorFR.setPower(Constants.voltageComp(power));
    }

    public void setBLPower(double power) {
        if (disabled) return;
        motorBL.setPower(Constants.voltageComp(power));
    }

    public void setBRPower(double power) {
        if (disabled) return;
        motorBR.setPower(Constants.voltageComp(power));
    }

    /**
     * Returns the current drive state with each motor's position.
     * @return the drive state.
     */
    public DriveState getDriveState() {
        if (disabled) return new DriveState(0, 0, 0, 0, 0, 0, 0, 0);
        return new DriveState(
                motorFL.getCurrentPosition(),
                motorFR.getCurrentPosition(),
                motorBL.getCurrentPosition(),
                motorBR.getCurrentPosition(),
                motorFL.getPower(),
                motorFR.getPower(),
                motorBL.getPower(),
                motorBR.getPower()
        );
    }
}