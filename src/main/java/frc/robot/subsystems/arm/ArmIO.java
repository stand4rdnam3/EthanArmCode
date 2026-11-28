package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;

public interface ArmIO {
    
    @AutoLog
    public class ArmInputs {
        public Rotation2d armAngle = Rotation2d.kZero;
        public double armAngleRads = 0.0;
        public double armVelocity = 0.0;
        public double armSetpoint = 0.0;
        public double testSetpoint = 0.0;
        public double testPosition = 0.0;

        public double motorStatorCurrent = 0.0;
        public double motorSupplyCurrent = 0.0;
        public double motorVoltage = 0.0;
    }

    public default void updateInputs(ArmInputs inputs) {}

    public default void setPosition(double setpointRads) {}

    public default void setVoltage(double volts) {}

    public default void stop() {}
}
