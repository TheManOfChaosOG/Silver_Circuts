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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "redAll", group = "Autonomous")
public class redTip extends LinearOpMode {
    private ElapsedTime actionTimer= new ElapsedTime();
    private DcMotorEx shooterMotor;
    public DcMotorEx Intake=null;
    private CRServo Shooter_servo;
    public DcMotor Filter;
    private Servo FlowerLeft;
    private Servo FlowerRight;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(63.6738, 4.9343, 270);
    private final Pose point1 = poseFactory.of(22.1155, 41.83, 180);
    private final Pose point2Start = poseFactory.of(22.1155, 41.83, 180);
    private final Pose point2 = poseFactory.of(5.5761, 43.2117, 180);
    private final Pose point3Start = poseFactory.of(5.5761, 43.2117, 180);
    private final Pose point3 = poseFactory.of(24.6245, 42.0154, 180);
    private final Pose point4Start = poseFactory.of(24.6245, 42.0154, 180);
    private final Pose point4 = poseFactory.of(36.9919, 93.8189, 270);
    private final Pose point4Control1 = poseFactory.of(17.9557, 52.0306, 0);
    private final Pose point5Start = poseFactory.of(36.9919, 93.8189, 270);
    private final Pose point5 = poseFactory.of(59.6037, 136.4526, 90);
    private final Pose point6Start = poseFactory.of(59.6037, 136.4526, 90);
    private final Pose point6 = poseFactory.of(42.5615, 129.5785, 90);
    private final Pose point6Control1 = poseFactory.of(15.725, 83.0819, 0);
    private final Pose point7Start = poseFactory.of(42.5615, 129.5785, 90);
    private final Pose point7 = poseFactory.of(43.398, 135.0403, 90);
    private final Pose point8Start = poseFactory.of(43.398, 135.0403, 90);
    private final Pose point8 = poseFactory.of(59.3504, 136.8051, 90);
    private final Pose point8Control1 = poseFactory.of(67.2639, 92.7992, 0);
    private final Pose point9Start = poseFactory.of(59.3504, 136.8051, 90);
    private final Pose point9 = poseFactory.of(9.6229, 127.4506, 90);
    private final Pose point9Control1 = poseFactory.of(38.3087, 103.2504, 0);


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9())
        );
    }
    public Command shotpos() {
        return sequential(
                follow(follower, path3()),
                follow(follower, path4())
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
        FlowerRight = hardwareMap.get(Servo.class,"FlowerRight");
        Shooter_servo = hardwareMap.get(CRServo.class, "Shooter_servo");

        waitForStart();
        shooterMotor.setVelocity(1700);
        boolean feedStarted=false;
        boolean shootingFinished=false;
        boolean phaseOne=false;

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
                if(feedStarted && actionTimer.seconds()>=6 && !phaseOne){
                    shooterMotor.setVelocity(0);
                    Filter.setPower(0);
                    Shooter_servo.setPower(0);
                    Intake.setVelocity(0);
                    schedule(follow(follower, path1()));
                    shootingFinished=true;
                }
                else{Scheduler.execute();
                phaseOne=true;}

                //SECOND PHASE SEPERATE SEPRATE
            if(phaseOne){
                Scheduler.reset();
                FlowerLeft.setPosition(1); FlowerRight.setPosition(1);
                Filter.setPower(-1.0);
                Intake.setVelocity(2500);
                FlowerLeft.setPosition(1); FlowerRight.setPosition(1);
                schedule(follow(follower, path2()));
                Scheduler.execute();
                actionTimer.reset();

                //moving to shot agian
                if(phaseOne && actionTimer.seconds()>=4){
                    Scheduler.reset();
                    schedule(shotpos());
                    Scheduler.execute();
                    FlowerLeft.setPosition(0); FlowerRight.setPosition(0);
                    Scheduler.reset();
                    shooterMotor.setVelocity(1700);
                    schedule(follow(follower, path5()));
                    Scheduler.execute();
                }}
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
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9).linear(point9Start, point9);
    }
}
