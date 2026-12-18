// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOSparkMax;

public class RobotContainer {
  CommandXboxController xbox = new CommandXboxController(0);
  private Arm arm;

  public RobotContainer() {
    if (RobotBase.isSimulation()) {
      this.arm = new Arm(new ArmIOSim());
    } else {
      this.arm = new Arm(new ArmIOSparkMax());
    }
    configureBindings();
  }

  private void configureBindings() {
    xbox.a().onTrue(arm.SetAngleCommand(Math.PI / 2));
    xbox.b().onTrue(arm.SetAngleCommand(0));
    xbox.x().onTrue(arm.setVoltageCommand(1));
    xbox.x().onFalse(arm.stopCommand());
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
