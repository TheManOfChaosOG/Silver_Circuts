package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.logging.Filter;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="single",group="Linear OpMode")
public class Single_Driver extends LinearOpMode{


    private RobotCore robot = new RobotCore();
    private ElapsedTime runtime = new ElapsedTime();

    private DcMotorEx shooterMotor;
    public DcMotorEx Intake=null;
    private CRServo Shooter_servo;
    public DcMotor Filter;
    private Servo FlowerLeft;
    private Servo FlowerRight;

    public void runOpMode(){
        robot.init(hardwareMap);
        shooterMotor = hardwareMap.get(DcMotorEx.class,"shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Filter = hardwareMap.get(DcMotor.class,"Filter");
        Intake = hardwareMap.get(DcMotorEx.class,"Intake");
        Intake.setDirection(DcMotor.Direction.REVERSE);
        FlowerLeft = hardwareMap.get(Servo.class,"FlowerLeft");
        FlowerRight = hardwareMap.get(Servo.class,"FlowerRight");
        Shooter_servo = hardwareMap.get(CRServo.class, "Shooter_servo");
        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();


        while (opModeIsActive()){
            double max;
            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;


            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;


            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));


            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }
            robot.setDrivePower(frontLeftPower,frontRightPower,backLeftPower,backRightPower);
            if (gamepad1.y){shooterMotor.setVelocity(1700);}
            else {shooterMotor.setVelocity(0);}
            if (shooterMotor.getVelocity()>=1680){Filter.setPower(-1.0);} else {Filter.setPower(0.0);}
            if(gamepad1.x){Shooter_servo.setPower(1.0); Intake.setPower(1.0);}
            else {Shooter_servo.setPower(0.0); Intake.setPower(0.0);}
            if(gamepad1.right_bumper){FlowerLeft.setPosition(1); FlowerRight.setPosition(1);}
            if(gamepad1.left_bumper){FlowerLeft.setPosition(0); FlowerRight.setPosition(0);}


            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Target Velocity",1000);
            telemetry.addData("Acutal Velocity", shooterMotor.getVelocity());
            telemetry.update();
        }
    }
}