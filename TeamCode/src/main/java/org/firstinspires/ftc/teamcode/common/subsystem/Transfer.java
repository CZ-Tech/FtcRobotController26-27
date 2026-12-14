package org.firstinspires.ftc.teamcode.common.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.common.Globals;
import org.firstinspires.ftc.teamcode.common.Robot;
import org.firstinspires.ftc.teamcode.common.network.RemoteCommand;
import org.firstinspires.ftc.teamcode.common.util.Param;


public class Transfer implements SubsystemLifecycle{

    private final DcMotorEx transferItself;
    public static final double transferRunningPower = 0; //FIXME 这里的数字需要根据实际的测试情况更改
    private volatile DcMotor.RunMode transferMode;
    static final double COUNTS_PER_MOTOR_REV = 28.0;
    private Robot robot;

    public Transfer(Robot robot){
        transferItself = robot.hardwareMap.get(DcMotorEx.class, Globals.transfer);
        setPower(0);
        transferItself.setMotorEnable();
        this.robot = robot;
        transferMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
    }

    private void setTransferMode(DcMotor.RunMode mode) {
        if (transferMode != mode) {
            transferItself.setMode(mode);
            transferMode = mode;

        }
    }

    @RemoteCommand
    public void setPower(@Param("power") double power){
        setTransferMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferItself.setPower(power);
    }

    @RemoteCommand
    public void stopTransfer(){
        setPower(0);
    }

    @RemoteCommand
    public void startTransfer(){
        setPower(transferRunningPower);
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
