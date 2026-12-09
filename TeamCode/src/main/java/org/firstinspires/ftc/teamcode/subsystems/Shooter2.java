package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.util.MathUtils;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Constants;

public class Shooter2 extends SubsystemBase {
    private DcMotorEx shooter;
    private static Shooter2 instance;
    public static synchronized Shooter2 getInstance() {
        if(instance == null) instance = new Shooter2();
        return instance;
    }
    private static double kP = 0.0;
    private static double kI = 0.0;
    private static double kD = 0.0;
    private static double MAX_VELOCITY = 0.0; // tune this laterh
    private double targetVel = 0.0;
    private double integral = 0.0;
    private double lastError = 0.0;
    private long lastTime = System.nanoTime();
    public Shooter2() {
        shooter = Constants.hardwareMap.get(DcMotorEx.class,"sh");
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    public void updatePIDCoefs(double p, double i, double d){
        kP = p;
        kI = i;
        kD = d;
    }

        public void setVelocity(double rpm){
        this.targetVel = rpm;
    }
    @Override
    public void periodic(){
        long now = System.nanoTime();
        double dt = (now - lastTime) / 1e9;
        lastTime = now;
        if(dt <=0){ return;}
        double currentVel = shooter.getVelocity();
        double error = targetVel - currentVel;
        integral += error * dt;
        double derivative = (error - lastError) / dt;
        lastError = error;
        double output = (kP * error) + (kI * integral) + (kD * derivative);
        output = MathUtils.clamp(output, -0.1,0.1);
        shooter.setPower(output*12 / Constants.hardwareMap.get(VoltageSensor.class,"Control Hub").getVoltage());


    }}
