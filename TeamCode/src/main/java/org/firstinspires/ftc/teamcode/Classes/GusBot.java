package org.firstinspires.ftc.teamcode.Classes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class GusBot {

    // CONSTANTS
    public static double POLLEN_GATE_OPEN_POS = 0;
    public static double NECTAR_GATE_OPEN_POS = 0.3;
    public static double POLLEN_GATE_CLOSED_POS = 0.4;
    public static double NECTAR_GATE_CLOSED_POS = 0;
    public static double INTAKE_FORWARD_PWR = 0.8;
    public static double INTAKE_BACKWARD_PWR = -0.8;
    public static double POLLEN_SHOOTER_ON_VELOCITY = 1600;
    public static double NECTAR_SHOOTER_ON_VELOCITY = 1585;
    public static double POLLEN_P = 200;
    public static double POLLEN_F = 13;
    public static double NECTAR_P = 200;
    public static double NECTAR_F = 10;
    public static double BLOCKER_POS_TIME = 10;
    public static double INDICATOR_BLACK = 0;
    public static double INDICATOR_RED = 0.279;
    public static double INDICATOR_ORANGE = 0.333;
    public static double INDICATOR_GOLD = 0.357;
    public static double INDICATOR_YELLOW = 0.388;
    public static double INDICATOR_SAGE = 0.444;
    public static double INDICATOR_GREEN = 0.500;
    public static double INDICATOR_AZURE = 0.555;
    public static double INDICATOR_BLUE = 0.611;
    public static double INDICATOR_INDIGO = 0.666;
    public static double INDICATOR_VIOLET = 0.722;
    public static double INDICATOR_WHITE = 1;



    private DcMotor intakeTop;
    private DcMotor intakeBottom;
    private DcMotorEx pollen;
    private DcMotorEx nectar;
    private Servo pollenGate;
    private Servo nectarGate;
    private CRServo blocker;
    private Servo indicator = null;
    private boolean shootersOn = false;



    public void init(HardwareMap hardwareMap) {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.

        intakeTop = hardwareMap.get(DcMotor.class, "IntakeT");
        intakeBottom = hardwareMap.get(DcMotor.class, "IntakeB");
        //Hehe --> (Vineeth made the change) Respect to Digital Dinos
        pollenGate = hardwareMap.get(Servo.class, "PollenGate");
        nectarGate = hardwareMap.get(Servo.class, "NectarGate");
        pollen = hardwareMap.get(DcMotorEx.class, "Pollen");
        nectar = hardwareMap.get(DcMotorEx.class, "Nectar");
        blocker = hardwareMap.get(CRServo.class, "Blocker");
        indicator = hardwareMap.get(Servo.class, "Indicator Light");

        intakeTop.setDirection(DcMotor.Direction.REVERSE);
        intakeBottom.setDirection(DcMotor.Direction.REVERSE);
        nectar.setDirection(DcMotor.Direction.REVERSE);
        nectarGate.setDirection(Servo.Direction.REVERSE);
        blocker.setDirection(CRServo.Direction.REVERSE);


        PIDFCoefficients pidfPollen = new PIDFCoefficients(POLLEN_P, 0, 0, POLLEN_F);
        pollen.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfPollen);

        PIDFCoefficients pidfNectar = new PIDFCoefficients(NECTAR_P, 0, 0, NECTAR_F);
        nectar.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfNectar);


        intakeTop.setPower(0);
        intakeBottom.setPower(0);
        pollen.setPower(0);
        nectar.setPower(0);
        pollenGate.setPosition(POLLEN_GATE_CLOSED_POS);
        nectarGate.setPosition(NECTAR_GATE_CLOSED_POS);
        pollen.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        nectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void shoot() {
        pollenGate.setPosition(POLLEN_GATE_OPEN_POS);
        nectarGate.setPosition(NECTAR_GATE_OPEN_POS);
    }

    public void closeGates() {
        pollenGate.setPosition(POLLEN_GATE_CLOSED_POS);
        nectarGate.setPosition(NECTAR_GATE_CLOSED_POS);
    }

    public void openPollen() {
        pollenGate.setPosition(POLLEN_GATE_OPEN_POS);
    }

    public void closePollen() {
        pollenGate.setPosition(POLLEN_GATE_CLOSED_POS);
    }

    public void openNectar() {
        nectarGate.setPosition(NECTAR_GATE_OPEN_POS);
    }

    public void closeNectar() {
        nectarGate.setPosition(NECTAR_GATE_CLOSED_POS);
    }

    public void blockerUp() {
        blocker.setPower(1);
    }

    public void blockerDown() {
        blocker.setPower(-1);
    }

    public void blockerOff() {
        blocker.setPower(0);
    }

    public void intake() {
        intakeTop.setPower(INTAKE_FORWARD_PWR);
        intakeBottom.setPower(INTAKE_FORWARD_PWR);
    }

    public void outtake() {
        intakeTop.setPower(INTAKE_BACKWARD_PWR);
        intakeBottom.setPower(INTAKE_BACKWARD_PWR);
    }

    public void intakeOff() {
        intakeTop.setPower(0);
        intakeBottom.setPower(0);
    }

    public void setValueShootersOn() {
        pollen.setVelocity(POLLEN_SHOOTER_ON_VELOCITY);
        nectar.setVelocity(NECTAR_SHOOTER_ON_VELOCITY);
    }

    public void setValueShootersOff() {
        pollen.setVelocity(0);
        nectar.setVelocity(0);
    }

    public void shootersOn() {
        shootersOn = true;
    }

    public void shootersOff() {
        shootersOn = false;
    }
    public void adjustShooterVelocity(double distance) {
        if (shootersOn) {
            double target_pollen_velocity = 10.4 * distance + 1110;
            pollen.setVelocity(target_pollen_velocity);
            nectar.setVelocity(NECTAR_SHOOTER_ON_VELOCITY);
        } else {
            pollen.setVelocity(0);
            nectar.setVelocity(0);
        }
    }

    public double getPollenVelocity() {
        return pollen.getVelocity();
    }

    public double getNectarVelocity() {
        return nectar.getVelocity();
    }

    public void indcatorSetBlack() {
        indicator.setPosition(INDICATOR_BLACK);
    }

    public void indcatorSetRed() {
        indicator.setPosition(INDICATOR_RED);
    }

    public void indcatorSetOrange() {
        indicator.setPosition(INDICATOR_ORANGE);
    }

    public void indcatorSetGold() {
        indicator.setPosition(INDICATOR_GOLD);
    }

    public void indcatorSetYellow() {
        indicator.setPosition(INDICATOR_YELLOW);
    }

    public void indcatorSetSage() {
        indicator.setPosition(INDICATOR_SAGE);
    }

    public void indcatorSetGreen() {
        indicator.setPosition(INDICATOR_GREEN);
    }

    public void indcatorSetAzure() {
        indicator.setPosition(INDICATOR_AZURE);
    }

    public void indcatorSetBlue() {
        indicator.setPosition(INDICATOR_BLUE);
    }

    public void indcatorSetIndigo() {
        indicator.setPosition(INDICATOR_INDIGO);
    }

    public void indcatorSetViolet() {
        indicator.setPosition(INDICATOR_VIOLET);
    }

    public void indcatorSetWhite() {
        indicator.setPosition(INDICATOR_WHITE);
    }

}