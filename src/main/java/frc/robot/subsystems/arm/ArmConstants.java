package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;

public class ArmConstants {
    public static final double gearing = 39.85;
    public static final boolean isInverted = true;
    public static final double tolerance = 0.02;
    public static final Distance armLength = Meters.of(Units.inchesToMeters(28));
    public static final Mass armMass = Kilograms.of(10);
    public static final int armMotorID = 50;

    public static final int maxSupply = 60;
    public static final int maxStator = 90;
    public static final int peakCurrent = 120;
    public static final double maxVelocity = 2.0;
    public static final double maxAcceleration = 2.0;
    public static final double maxVoltage = 12.0;
    public static final double minVoltage = -12.0;
    public static final double maxAngle = Math.PI / 2;
    public static final double minAngle = - Math.PI / 2;


    public static final double kP = 0.8; 
    public static final double kI = 0.0; 
    public static final double kD = 0.005; 
    public static final double kG = 4.036151;
    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kA = 0.0;
}