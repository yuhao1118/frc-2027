// 单次启动的标线裁判。车心决定过门和绕数，旋转保险杠决定出界与触桩。
// 只消费真实运动。可直接在线计时，也可从源日志按时间重算，不依赖控制器的路线进度。
package org.frcsim.course;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.EnumSet;
import java.util.List;
import org.frcsim.course.Course.Direction;
import org.frcsim.course.Course.Gate;
import org.frcsim.course.Course.Point;
import org.frcsim.course.Section.Pass;

public final class Lap {
  public record Split(Gate gate, Frame at, double headingError) {}

  public record Failure(String reason, Frame at) {}

  private final Course course;
  private final Footprint footprint;
  private final List<Section> sections = new ArrayList<>();
  private final List<Split> splits = new ArrayList<>();
  private final List<Pass> crossings = new ArrayList<>();
  private final Winding winding;
  private final Section finish;
  private Frame last;
  private Frame stop;
  private Frame line;
  private Frame turning;
  private boolean approach;
  private double start = Double.NaN;
  private double lastSlow = Double.NEGATIVE_INFINITY;
  private double firstHome = Double.NEGATIVE_INFINITY;
  private double parkedSince = Double.NaN;
  private int[] turns = {};
  private Failure failure;

  public Lap(Course course, double length, double width, Frame initial, boolean automatic) {
    this.course = course;
    last = initial;
    if (automatic) start = initial.time();
    footprint = new Footprint(course, length, width);
    footprint.sweep(initial, initial);
    if (initial.distance(course.start()) > .05
        || Math.abs(Frame.angle(initial.yaw())) > Math.toRadians(2)
        || initial.speed() >= .10
        || Math.abs(initial.omega()) >= .15
        || footprint.boundary() < 0) fail("START", initial);
    var points = EnumSet.noneOf(Point.class);
    for (Gate gate : course.gates()) {
      if (gate.direction() != Direction.TURN && points.add(gate.point()))
        sections.add(new Section(gate.point(), gate.verticalLine(), 0, .30, initial));
    }
    if (course.finishDirection() == Direction.NORTH)
      finish = new Section(course.start(), false, -.35, .5, initial);
    else finish = new Section(course.start(), true, .35, .5, initial);
    if (course == Course.DOUBLE_EIGHT) winding = new Winding(initial);
    else winding = null;
  }

  public void observe(Frame p) {
    if (p.time() <= last.time()) throw new IllegalArgumentException("赛道时间未前进");
    if (stop != null) return;
    Frame a = last;
    last = p;
    footprint.sweep(a, p);
    if (footprint.boundary() < -1e-9) fail("OUT", p);
    if (Double.isNaN(start)) {
      if (p.distance(course.start()) <= .05) return;
      start = departure(a, p);
    }
    if (course != Course.SLALOM && Math.abs(Frame.angle(p.yaw())) > Math.toRadians(10))
      fail("HEADING", p);
    if (winding != null) {
      winding.advance(a, p);
      if (p.speed() <= .10) {
        lastSlow = p.time();
        if (Math.abs(p.time() - firstHome) <= .1) fail("STOP_AT_FIRST_HOME", p);
      }
    }
    crossings.clear();
    for (var gate : sections) {
      var hit = gate.observe(a, p);
      if (hit != null) crossings.add(hit);
    }
    if (crossings.size() > 1) crossings.sort(Comparator.comparingDouble(h -> h.frame().time()));
    for (var hit : crossings) pass(hit);
    checkTurn(a, p);
    var hit = finish.observe(a, p);
    if (hit != null
        && hit.direction() == course.finishDirection()
        && next() == null
        && line == null) line = hit.frame();
    checkStop(p);
  }

  // 二分求车心第一次离开半径 5 cm 起点圆的时刻，手动等待不占成绩时间。
  private double departure(Frame a, Frame b) {
    for (int i = 0; i < 16; i++) {
      var mid = a.between(b, .5);
      if (mid.distance(course.start()) < .05) a = mid;
      else b = mid;
    }
    return b.time();
  }

  private void pass(Pass actual) {
    var gate = next();
    if (gate == null && actual.point() == course.start() && actual.direction() == Direction.WEST)
      return;
    if (gate == null || gate.point() != actual.point() || gate.direction() != actual.direction()) {
      String expected = "FINISH";
      if (gate != null) expected = gate.point() + "_" + gate.direction();
      fail(
          "EXPECTED_" + expected + "_GOT_" + actual.point() + "_" + actual.direction(),
          actual.frame());
      return;
    }
    var at = actual.frame();
    if (winding != null && gate.point() == Point.S) {
      firstHome = at.time();
      if (lastSlow >= firstHome - .1) fail("STOP_AT_FIRST_HOME", at);
      checkWinding(last, 1, -1, 0);
    }
    record(gate, at);
  }

  // Q、R 正好是零速点。允许停在中心前方几厘米，不能要求冲过再退回来。
  private void checkTurn(Frame a, Frame b) {
    var gate = next();
    if (gate == null || gate.direction() != Direction.TURN) return;
    if (b.vx() > .20) {
      approach = true;
      turning = null;
    }
    if (!approach) return;
    if (a.vx() > 0 && b.vx() <= 0) turning = a.between(b, a.vx() / (a.vx() - b.vx()));
    if (turning != null && b.vx() < -.20) {
      if (turning.distance(gate.point()) > .10) fail("TURN_" + gate.point(), turning);
      record(gate, turning);
    }
  }

  private void record(Gate gate, Frame at) {
    double error = Frame.angle(at.yaw() - Math.toRadians(gate.headingDegrees()));
    if (Math.abs(error) > Math.toRadians(10)) fail("HEADING_" + gate.point(), at);
    splits.add(new Split(gate, at, error));
  }

  private void checkStop(Frame p) {
    if (line == null
        || p.distance(course.start()) > .10
        || Math.abs(Frame.angle(p.yaw())) > Math.toRadians(3)
        || p.speed() >= .10
        || Math.abs(p.omega()) >= .15) {
      parkedSince = Double.NaN;
      return;
    }
    if (Double.isNaN(parkedSince)) parkedSince = p.time();
    if (p.time() - parkedSince >= .30 - 1e-9) {
      if (winding != null) checkWinding(p, 1, -2, 1);
      stop = p;
    }
  }

  private void checkWinding(Frame p, int a, int b, int c) {
    turns = winding.close(p);
    if (!Arrays.equals(turns, new int[] {a, b, c})) fail("WINDING", p);
  }

  public void end() {
    if (stop != null) return;
    if (next() != null) fail("MISSING_" + next().point(), last);
    else if (line == null) fail("NO_FINISH_LINE", last);
    else fail("NOT_PARKED", last);
  }

  private void fail(String reason, Frame p) {
    if (failure == null) failure = new Failure(reason, p);
  }

  public Gate next() {
    if (splits.size() == course.gates().size()) return null;
    return course.gates().get(splits.size());
  }

  public double elapsed(Frame p) {
    if (Double.isNaN(start) || p == null) return -1;
    return p.time() - start;
  }

  public double elapsed() {
    return elapsed(last);
  }

  public double finishSeconds() {
    return elapsed(line);
  }

  public double stoppedSeconds() {
    return elapsed(stop);
  }

  public Footprint footprint() {
    return footprint;
  }

  public Failure failure() {
    return failure;
  }

  public int[] turns() {
    return turns.clone();
  }

  public int passed() {
    return splits.size();
  }

  public List<Split> splits() {
    return List.copyOf(splits);
  }

  public double penalty() {
    return 5.0 * footprint.touches();
  }

  public boolean completed() {
    return failure == null && stop != null;
  }

  public double score() {
    if (!completed()) return -1;
    return stoppedSeconds() + penalty();
  }
}
