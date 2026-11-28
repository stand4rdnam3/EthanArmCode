package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Kilogram;
import static edu.wpi.first.units.Units.Meter;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;


public class ArmIOSim implements ArmIO {
    private static final LoggedNetworkNumber kP = new LoggedNetworkNumber("/Tuning/kP", 0.8); 
    private static final LoggedNetworkNumber kI = new LoggedNetworkNumber("/Tuning/kI", 0.0); 
    private static final LoggedNetworkNumber kD = new LoggedNetworkNumber("/Tuning/kD", 0.001); 
    private static final LoggedNetworkNumber kG = new LoggedNetworkNumber("/Tuning/kG", 4.036151); 

    private SingleJointedArmSim sim;
    private final PIDController PIDController;
    private ArmFeedforward feedforward = new ArmFeedforward(0.0, kG.getAsDouble(), 0.0, 0.0);

    private double setpoint = 0.0;
    private double appliedvoltage = 0.0;
    private boolean isVoltageMode = false;
    

    public ArmIOSim() {
        sim = new SingleJointedArmSim(DCMotor.getNEO(1), ArmConstants.gearing, SingleJointedArmSim.estimateMOI(ArmConstants.armLength.in(Meter), ArmConstants.armMass.in(Kilogram)), ArmConstants.armLength.in(Meter), Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY, true, 0.0);
        PIDController = new PIDController(kP.getAsDouble(), kI.getAsDouble(), kD.getAsDouble());
        PIDController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ArmInputs inputs) {
        sim.update(0.02);
        PIDController.setPID(kP.getAsDouble(), kI.getAsDouble(), kD.getAsDouble());
        feedforward.setKg(kG.getAsDouble());

        if (isVoltageMode) {
            sim.setInputVoltage(appliedvoltage);
        } else {
            PIDController.setSetpoint(setpoint);
            appliedvoltage = MathUtil.clamp(PIDController.calculate(sim.getAngleRads()) + feedforward.calculate(sim.getAngleRads(), sim.getVelocityRadPerSec()), ArmConstants.minVoltage, ArmConstants.maxVoltage);
            sim.setInputVoltage(appliedvoltage);
        }

        inputs.armAngle = Rotation2d.fromRadians(sim.getAngleRads());
        inputs.armAngleRads = sim.getAngleRads();
        inputs.testPosition = inputs.armAngle.getRadians();
        inputs.armVelocity = sim.getVelocityRadPerSec();
        inputs.motorSupplyCurrent = sim.getCurrentDrawAmps();
        inputs.motorVoltage = appliedvoltage;
        inputs.armSetpoint = setpoint;
        inputs.testSetpoint = PIDController.getSetpoint();
    }

    @Override
    public void setPosition(double setpointRads) {
        if (isVoltageMode) {
            isVoltageMode = false;
        }
        setpoint = setpointRads;
    }

    @Override
    public void setVoltage(double volts) {
        if (!isVoltageMode) {
            isVoltageMode = true;
        }
        appliedvoltage = volts;
    }

    @Override
    public void stop() {
        isVoltageMode = true;
        appliedvoltage = 0.0;
    }
}
