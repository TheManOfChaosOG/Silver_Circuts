package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;


public class RobotCore {
    public DcMotor LeftFront = null;
    public DcMotor LeftBack = null;
    public DcMotor RightFront = null;
    public DcMotor RightBack = null;


    //stores robot hardware configuration
    private HardwareMap hwMap = null;
    private ElapsedTime runtime = new ElapsedTime();


    public RobotCore(){}


    public void init(HardwareMap ahwMap) {
        hwMap = ahwMap;
        LeftFront = hwMap.get(DcMotor.class, "LeftFront");
        LeftBack = hwMap.get(DcMotor.class, "LeftBack");
        RightFront = hwMap.get(DcMotor.class, "RightFront");
        RightBack = hwMap.get(DcMotor.class, "RightBack");


        LeftFront.setDirection(DcMotor.Direction.REVERSE);
        LeftBack.setDirection(DcMotor.Direction.REVERSE);
        RightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        RightBack.setDirection(DcMotorSimple.Direction.FORWARD);


        LeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        LeftFront.setPower(0);
        LeftBack.setPower(0);
        RightFront.setPower(0);
        RightBack.setPower(0);


        LeftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        LeftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        RightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        RightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    public void setDrivePower(double lf, double rf, double lb, double rb) {
        LeftFront.setPower(lf);
        RightFront.setPower(rf);
        LeftBack.setPower(lb);
        RightBack.setPower(rb);
    }
}
