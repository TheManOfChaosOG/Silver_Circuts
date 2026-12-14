package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {
    private ElapsedTime actionTimer= new ElapsedTime();
    private DcMotorEx shooterMotor;
    public DcMotorEx Intake=null;
    private CRServo Shooter_servo;
    public DcMotor Filter;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60.3798, 5.3048, 270);
    private final Pose path1 = poseFactory.of(18.831, 87.8968, 270);
    private final Pose path1Control1 = poseFactory.of(8.928, 47.938, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        shooterMotor = hardwareMap.get(DcMotorEx.class,"shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Filter = hardwareMap.get(DcMotor.class,"Filter");
        Intake = hardwareMap.get(DcMotorEx.class,"Intake");
        Intake.setDirection(DcMotor.Direction.REVERSE);
        Shooter_servo = hardwareMap.get(CRServo.class, "Shooter_servo");

        waitForStart();
        shooterMotor.setVelocity(1700);
        boolean feedStarted=false;
        boolean shootingFinished=false;

        while (opModeIsActive()) {
            follower.update();
            if (!shootingFinished){
                if (!feedStarted && shooterMotor.getVelocity()>=1680){
                    Filter.setPower(-1.0);
                    Shooter_servo.setPower(1.0);
                    Intake.setVelocity(2500);
                    actionTimer.reset();
                    feedStarted=true;
                }
                if(feedStarted && actionTimer.seconds()>=7){
                    shooterMotor.setVelocity(0);
                    Filter.setPower(0);
                    Shooter_servo.setPower(0);
                    Intake.setVelocity(0);
                    schedule(autoRoutine());
                    shootingFinished=true;
                }
            else{Scheduler.execute();}
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}


