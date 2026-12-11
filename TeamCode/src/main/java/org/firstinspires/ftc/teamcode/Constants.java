package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.Logger;
import org.firstinspires.ftc.teamcode.pid.PIDData;

public class Constants {
    public static HardwareMap hardwareMap = null;
    public static Telemetry telemetry = null;
    public static GamepadEx pilot = null;
    public static GamepadEx copilot = null;
    public static double shooterRPM = 1320; // wha the ffff is a feed
    public static PIDData shooterPID = new PIDData(0.01, 0, -0.01, 0);
    public static double intakePower = -1;
    public static double indexPower = -1;
    public static Logger logger;

    /**
     * adds/remove 2*n*pi until boundStart <= angle < boundStart + 2pi
     * also literally where else am i meant to put this
     */
    public static double boundCyclic(double angle, double boundStart) {
        double difference = Math.floor((angle - boundStart) / (2 * Math.PI));
        return angle - difference * 2 * Math.PI; // this works somehow
    }

    public static double clamp(double x, double lowerBound, double upperBound) {
        if (x <= lowerBound) return lowerBound;
        if (x >= upperBound) return upperBound;
        return x;
    }

    public static double voltageComp(double input) {
        VoltageSensor sensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        return clamp(12 * input / sensor.getVoltage(), -1, 1);
    }

    public static double scaleQuad(double input) {
        return (input > 0) ? input * input : -input * input;
    }

    public static class Subsystems {
        public static boolean drivetrain = true;
        public static boolean intake = true;
        public static boolean verity = true;
        public static boolean shooter = true;
        public static boolean indexer = true;
    }

    public static class Verity {
        public static double up = 0.3;
        public static double down = 0.6;
    }

    public static class Drive {
        public static boolean neutralDrivetrain = false;
        public final static double driveMax = 0.7;
        public static PIDData xyPID = new PIDData(0.2, 0, 0);

        // a bang bang would be fine for this but im lazy
        public static PIDData headingPID = new PIDData(0.67, 0, 0);
        public static double teleStartHeading = Math.PI / 2;
        public static double turnSpeed = 0.75;

        public static class Coeffs {
            public static double flY = 1;
            public static double frY = -1;
            public static double blY = 1;
            public static double brY = 1;
            public static double flX = 1;
            public static double frX = 1;
            public static double blX = -1;
            public static double brX = 1;
            public static double flRot = -1;
            public static double frRot = -1;
            public static double blRot = -1;
            public static double brRot = 1;
        }
    }

    public static class Localizer {
        public final static double freeInchesPerTickFL = 0.0223371251293;
        public final static double deadInchesPerTickFL = 0.0591497227357;
        public final static double freeInchesPerTickFR = 0.0231288146482;
        public final static double deadInchesPerTickFR = 0.0591497227357;
        public final static double freeInchesPerTickBL = 0.0230991337825;
        public final static double deadInchesPerTickBL = 0.0591497227357;
        public final static double freeInchesPerTickBR = 0.0226130653266;
        public final static double deadInchesPerTickBR = 0.0591497227357;
        public final static double localizeYScale = 0.972972972972;
        public final static double localizeXScale = 0.944262295082;
    }
}