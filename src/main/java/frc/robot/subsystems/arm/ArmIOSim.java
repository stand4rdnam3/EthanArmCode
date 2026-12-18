package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Kilogram;
import static edu.wpi.first.units.Units.Meter;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;


public class ArmIOSim implements ArmIO {

    private SingleJointedArmSim sim;
    private final ProfiledPIDController PIDController;
    private ArmFeedforward feedforward = new ArmFeedforward(ArmConstants.kS, ArmConstants.kG, ArmConstants.kV, ArmConstants.kA);

    private double setpoint = 0.0;
    private double appliedvoltage = 0.0;
    private boolean isVoltageMode = false;
    

    public ArmIOSim() {
        sim = new SingleJointedArmSim(DCMotor.getNEO(1), ArmConstants.gearing, SingleJointedArmSim.estimateMOI(ArmConstants.armLength.in(Meter), ArmConstants.armMass.in(Kilogram)), ArmConstants.armLength.in(Meter), Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY, true, 0.0);
        PIDController = new ProfiledPIDController(ArmConstants.kP, ArmConstants.kI, ArmConstants.kD, new TrapezoidProfile.Constraints(ArmConstants.maxVelocity, ArmConstants.maxAcceleration));
        PIDController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ArmInputs inputs) {
        PIDController.setPID(ArmConstants.kP, ArmConstants.kI, ArmConstants.kD);
        feedforward.setKg(ArmConstants.kG);

        if (isVoltageMode) {
            sim.setInputVoltage(appliedvoltage);
        } else {
            PIDController.setGoal(setpoint);
            appliedvoltage = MathUtil.clamp(PIDController.calculate(sim.getAngleRads()) + feedforward.calculate(sim.getAngleRads(), sim.getVelocityRadPerSec()), ArmConstants.minVoltage, ArmConstants.maxVoltage);
            sim.setInputVoltage(appliedvoltage);
        }

        sim.update(0.02);

        inputs.armAngle = Radians.of(sim.getAngleRads());
        inputs.armVelocity = sim.getVelocityRadPerSec();
        inputs.motorSupplyCurrent = sim.getCurrentDrawAmps();
        inputs.motorVoltage = appliedvoltage;
        inputs.armSetpoint = setpoint;
    }

    @Override
    public void setPosition(double setpointRads) {
        if (isVoltageMode) {
            PIDController.reset(sim.getAngleRads(), sim.getVelocityRadPerSec());
        }
        isVoltageMode = false;
        setpoint = MathUtil.clamp(setpointRads, ArmConstants.minAngle, ArmConstants.maxAngle);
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
