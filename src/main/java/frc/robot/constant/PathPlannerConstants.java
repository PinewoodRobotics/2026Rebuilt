package frc.robot.constant;

import java.util.Optional;
import java.util.function.BooleanSupplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Distance;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

import frc.robot.util.PathedAuto;

public class PathPlannerConstants {
  /**
   * Holds the currently selected autonomous routine and its paths. The
   * selection changes only through {@link #select(String)}.
   */
  public static class SelectedAuto {
    private static final String kNoneSelection = "NONE";

    private String name;
    private Optional<PathedAuto> currentAuto;

    private final BooleanSupplier shouldFlip;

    public SelectedAuto(BooleanSupplier shouldFlip) {
      this.shouldFlip = shouldFlip;
      this.name = kNoneSelection;
      this.currentAuto = Optional.empty();
    }

    public void select(String selected) {
      if (selected == null || selected.isEmpty() || kNoneSelection.equalsIgnoreCase(selected)) {
        name = kNoneSelection;
        currentAuto = Optional.empty();
        return;
      }

      if (selected.equals(name))
        return;

      name = selected;
      currentAuto = Optional.of(new PathedAuto(name));
    }

    public Pose2d[] getPathPoses(int index) {
      if (!currentAuto.isPresent()) {
        return new Pose2d[0];
      }

      if (index < 0 || index >= currentAuto.get().getPaths().size()) {
        return new Pose2d[0];
      }

      var path = currentAuto.get().getPaths().get(index);
      if (shouldFlip.getAsBoolean()) {
        path = path.flipPath();
      }

      return path.getPathPoses().toArray(new Pose2d[0]);
    }

    public Pose2d[] getAllPathPoses() {
      return getPathPoses(0);
    }

    public String getName() {
      return name;
    }

    public Optional<PathedAuto> getCurrentAuto() {
      return currentAuto;
    }
  }

  public static final PPHolonomicDriveController defaultPathfindingController = new PPHolonomicDriveController(
      new PIDConstants(3.0, 0.0, 0.1),
      new PIDConstants(0.5, 0.0, 0.3));

  public static final PathConstraints defaultPathfindingConstraints = new PathConstraints(1.0, 1.0,
      Units.degreesToRadians(360), Units.degreesToRadians(720));

  public static final Distance distanceConsideredOffTarget = org.wpilib.units.Units.Meters.of(1.0);
}
