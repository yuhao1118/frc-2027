// 提供已选地图的只读通行查询，不假定原点、场地尺寸或障碍类型。
// 规划和跟随共用同一套线段距离计算。
package frc.robot.pathplanning.input;

import org.wpilib.math.geometry.Translation2d;

public interface NavigationGrid {
  boolean ready();

  boolean matches(String layout);

  int rows();

  int columns();

  Translation2d cellCenter(int column, int row);

  boolean sharesGridCell(Translation2d a, Translation2d b);

  boolean isCellFree(int column, int row);

  boolean isCellFree(Translation2d point);

  boolean isSegmentFree(Translation2d a, Translation2d b);

  /** 点到有限线段的最短距离。两端几乎重合时直接用起点，避免除以极小的长度平方。 */
  public static double distanceToSegment(Translation2d point, Translation2d a, Translation2d b) {
    double dx = b.getX() - a.getX();
    double dy = b.getY() - a.getY();
    double lenSq = dx * dx + dy * dy;

    if (lenSq <= 1e-6) {
      return point.getDistance(a);
    }

    double t = ((point.getX() - a.getX()) * dx + (point.getY() - a.getY()) * dy) / lenSq;
    t = Math.clamp(t, 0, 1);
    var closest = new Translation2d(a.getX() + t * dx, a.getY() + t * dy);

    return point.getDistance(closest);
  }
}
