package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * A shooter subsystem.
 */
public class Indexer extends SubsystemBase {
    private static Indexer instance;
    public static synchronized Indexer getInstance() {
        if (instance == null) instance = new Indexer();
        return instance;
    }

    private final DcMotorEx motor;
    private final boolean disabled = !Constants.Subsystems.indexer;
    private Indexer() {
        motor = disabled ? null : Constants.hardwareMap.get(DcMotorEx.class, "ix");
        if (disabled) return;
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void run(double power) {
        if (disabled) return;
        motor.setPower(Constants.voltageComp(power));
    }

    public void brake() {
        if (disabled) return;
        motor.setPower(0);
    }

    public double getRPM() {
        if (disabled) return 0;
        return motor.getVelocity();
    }
}
