package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.Logger;
import org.firstinspires.ftc.teamcode.pid.PIDData;

/*
    lwk I'm just here to set some standards:
    - Units are ALWAYS inch & rad
    - 0 rad means facing away from the drivers
    - + rad means counter-clockwise
    - (0, 0) means frontmost & leftmost
      - not necessarily (0, 0), but the lowest of the values
    - + x means rightwards
    - + y means away from the drivers
 */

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

    public static class Odometry {
        /*
        For some reason the pod that tracks front & back is labeled X,
        and the pod that tracks left & right is labeled Y,
        so I'm just gonna use "forward" and "strafe",
        because I, for the love of god, can't keep track of things.
         */

        // how leftwards the forward pod is in inches (left is positive; right negative).
        public static double forwardPodOffset = 0;

        // how forwards the strafe pod is in inches (forwards is positive; backwards negative).
        public static double strafePodOffset = 0;


    }
}