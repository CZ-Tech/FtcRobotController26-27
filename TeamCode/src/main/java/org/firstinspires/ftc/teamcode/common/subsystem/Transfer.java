package org.firstinspires.ftc.teamcode.common.subsystem;

import static org.firstinspires.ftc.teamcode.common.Globals.ShooterD;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterF;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterI;
import static org.firstinspires.ftc.teamcode.common.Globals.ShooterP;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;

import java.util.Objects;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;


public class Transfer implements SubsystemLifecycle{
    private final DcMotorEx transferItself;
    double TransferPower = 0;
    public Transfer(Robot robot){
        transferItself = robot.hardwareMap.get(DcMotorEx.class, Globals.transfer);
        setTransferPower(0);

    }

    public void setTransferPower(double power){
        transferItself.setPower(power);
    }

    public void stopTransfer(){
        setTransferPower(0);
    }

    public void startTransfer(){
        setTransferPower(TransferPower);
    }
}
