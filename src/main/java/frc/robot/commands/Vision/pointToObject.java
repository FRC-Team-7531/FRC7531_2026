//copied from driveToObject at point when it only had horizontal align. Literally exact same thing, just will rotate
//since both jsut go until it is centered on the camera

//look for all .setControl to find where it moves with chassis
//okay there is literally a .withRotationalRate to add in addition to the x and y. so dont need to change much

package frc.robot.commands.Vision;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.LimelightHelpers;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.SS_Drivetrain;
import frc.robot.subsystems.SS_Vision;

public class pointToObject extends Command {
  private static final String CAMERA = "limelight-antigua";
  private static final int DETECTOR_PIPELINE = 5;

  // Set to false to skip the "camera must be on pipeline 5" check (see notes below)
  private static final boolean REQUIRE_DETECTOR_PIPELINE = true;

  private static final double TOP_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  //increase these numbers later so robot go zoom
  private static final double MIN_SPEED = 0.15 * TOP_SPEED; // enough voltage to actually move
  private static final double MAX_SPEED = 0.30 * TOP_SPEED;

  //change this later with a better model
  private static final double TOLERANCE_DEG = 2.0;          // done when within 2 degrees
  private static final double KP = MAX_SPEED / 20.0;        // full speed at 20 degrees of error

  private final SS_Drivetrain drivetrain;
  private final SS_Vision vision;
  private final SwerveRequest.RobotCentric drive =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final PIDController pid = new PIDController(KP, 0, 0);
  private Debouncer doneDebouncer = new Debouncer(0.2);
  //; = ;

  public pointToObject(SS_Drivetrain drivetrain, SS_Vision vision) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    addRequirements(drivetrain); // add vision too if SS_Vision is a real Subsystem
  }

  @Override
  public void initialize() {
    LimelightHelpers.setPipelineIndex(CAMERA, DETECTOR_PIPELINE);
    pid.reset();
    doneDebouncer = new Debouncer(0.2); // fresh state each run
  }

  private boolean onDetectorPipeline() {
    return !REQUIRE_DETECTOR_PIPELINE
        || LimelightHelpers.getCurrentPipelineIndex(CAMERA) == DETECTOR_PIPELINE;
  }

  /** True only once the camera is on the detector pipeline and sees an object. */
  private boolean hasValidTarget() {
    return onDetectorPipeline() && vision.hasObject();
  }

  @Override
  public void execute() {
    // keep asking for pipeline 5 until the camera reports it
    if (!onDetectorPipeline()) {
      LimelightHelpers.setPipelineIndex(CAMERA, DETECTOR_PIPELINE);
    }

    if (!hasValidTarget()) {
      drivetrain.setControl(drive.withRotationalRate(0)); // wait / lost it: stop
      return;
    }

    double tx = vision.getXDegree(); // + = object is to the right

    // pid.calculate(tx, 0) = kP * (0 - tx), so an object on the right gives a
    // negative output, which is already "move right" (robot +Y is left).
    double vy = pid.calculate(tx, 0);

    // outside the tolerance, never command less than MIN_SPEED
    if (Math.abs(tx) > TOLERANCE_DEG) {
      vy = Math.copySign(Math.max(Math.abs(vy), MIN_SPEED), vy);
    }
    vy = MathUtil.clamp(vy, -MAX_SPEED, MAX_SPEED);

    drivetrain.setControl(drive.withRotationalRate(-vy));
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setControl(drive.withRotationalRate(0));
    LimelightHelpers.setPipelineIndex(CAMERA, 0); // back to idle pipeline
  }

  @Override
  public boolean isFinished() {
    boolean aligned = hasValidTarget() && Math.abs(vision.getXDegree()) < TOLERANCE_DEG;
    return doneDebouncer.calculate(aligned); // must stay aligned for 0.2 s
  }
}