package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Arm extends SubsystemBase {
    private ArmIO io;
    private ArmInputsAutoLogged inputs = new ArmInputsAutoLogged();

    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Arm", inputs);
    }

    public Arm(ArmIO io) {
        this.io = io;
    }

    public Command setVoltageCommand(double voltage) {
        return Commands.runOnce(() -> io.setVoltage(voltage), this);
    }

    public Command SetAngleCommand(double angleRads) {
        return Commands.runOnce(() -> io.setPosition(angleRads), this);
    }

    public Command stopCommand() {
        return Commands.runOnce(() -> io.stop(), this);
    }


}