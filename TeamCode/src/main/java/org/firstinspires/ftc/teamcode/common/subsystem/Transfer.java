package org.firstinspires.ftc.teamcode.common.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;


public class Transfer implements SubsystemLifecycle{
    private final DcMotorEx transferItself;
    double transferRunningPower = 0;
    private volatile DcMotor.RunMode transferMode;
    static final double COUNTS_PER_MOTOR_REV = 28.0;
    public Transfer(Robot robot){
        transferItself = robot.hardwareMap.get(DcMotorEx.class, Globals.transfer);
        setTransferPower(0);

    }

    private void setTransferMode(DcMotor.RunMode mode) {
        if (transferMode != mode) {
            transferItself.setMode(mode);
            transferMode = mode;
        }
    }

    @RemoteCommand
    public void setTransferPower(@Param("power") double power){
        setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (power != 0) transferRunningPower = power;
        transferItself.setPower(power);
    }

    @RemoteCommand
    public void stopTransfer(){
        setTransferPower(0);
    }

    @RemoteCommand
    public void startTransfer(){
        setTransferPower(transferRunningPower);
    }

    @RemoteCommand
    public void transferTurnReversed(@Param("power") double power){
        transferItself.setPower(power);
    }

    @RemoteCommand
    public void transferTurnReversed(){
        transferItself.setPower(-1 * transferRunningPower);
    }

    @RemoteCommand
    public void setTransferVelocity(@Param("transferRPM") double tranferRPM){
        setTransferMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferItself.setVelocity(tranferRPM / 60.0 * COUNTS_PER_MOTOR_REV);
    }

    public void onShutdown(){
        stopTransfer();
    }

}
