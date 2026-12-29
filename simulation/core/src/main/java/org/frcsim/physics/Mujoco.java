// 仅供物理库使用的 MuJoCo 原生入口。只在打开世界时加载，普通模型不依赖本机动态库。
// 一个实例独占模型与数据，关停后拒绝后续调用，C 端不调用 Java 或 FRC 设备。
package org.frcsim.physics;

import java.lang.annotation.Native;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.DoubleBuffer;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;

final class Mujoco implements AutoCloseable {
  static {
    String location = System.getProperty("frcsim.native");

    if (location == null) {
      throw new IllegalStateException("缺少 frcsim.native，请用 Gradle 启动 SIM");
    }

    Path dir = Path.of(location).toAbsolutePath();

    try {
      if (System.getProperty("os.name").startsWith("Windows")) {
        System.load(dir.resolve("mujoco.dll").toString());
      }

      System.load(dir.resolve(System.mapLibraryName("frcsim")).toString());
    } catch (UnsatisfiedLinkError e) {
      throw new IllegalStateException(
          "MuJoCo 3.11.0 加载失败 " + System.getProperty("os.arch") + " " + dir, e);
    }
  }

  // 这些行宽通过 javac -h 一起导出。一个接触点对应一行，轮地接触与普通接触共享下标。
  @Native static final int TIRE = 11; // 轮序、预求轮载、纵横滑速、纵横有效质量、纵横力、回正力矩、试算法向力、预求纵向加速度
  @Native static final int CONTACT = 11; // 两个几何体、接触点、法向、穿入、法向和切向力
  @Native static final int BODY = 40; // 原点和四元数、速度和角速、质心和速度、角动量、八轴、质量、偏航惯量
  @Native static final int MAX_CONTACTS = 256;

  private long handle;
  long nativeNanos;
  final DoubleBuffer tires = buffer(TIRE * MAX_CONTACTS);
  final DoubleBuffer contacts = buffer(CONTACT * MAX_CONTACTS);
  private DoubleBuffer body;
  private DoubleBuffer gaps;
  private DoubleBuffer controls;
  private DoubleBuffer joints;
  private int[] wheels;
  private int[] drives;

  record Binding(int car, String name, String parent, JointSpec joint) {}

  private static DoubleBuffer buffer(int size) {
    return ByteBuffer.allocateDirect(size * Double.BYTES)
        .order(ByteOrder.nativeOrder())
        .asDoubleBuffer();
  }

  Mujoco(String xml) {
    handle = create(xml);
  }

  private long open() {
    if (handle == 0) {
      throw new IllegalStateException("物理世界已关闭");
    }

    return handle;
  }

  void bind(double[] initial) {
    bind(initial, List.of());
  }

  void bind(double[] initial, List<Binding> axes) {
    if (initial.length == 0 || initial.length % 3 != 0 || body != null) {
      throw new IllegalArgumentException("初速度需按车给出一次");
    }

    int cars = initial.length / 3;
    var layout = configure(open(), cars, axes.size());
    gaps = buffer(layout[0]);
    controls = buffer(layout[1]);
    wheels = Arrays.copyOfRange(layout, 2, layout.length);
    body = buffer(cars * BODY);
    drives = new int[axes.size()];
    joints = buffer(2 * axes.size());
    for (int i = 0; i < axes.size(); i++) {
      var b = axes.get(i);
      var j = b.joint();
      drives[i] =
          bindJoint(
              open(),
              b.car(),
              b.name(),
              b.parent(),
              j.kind() == JointSpec.Kind.SLIDE,
              j.driven(),
              j.initial());
    }
    initialize(open(), initial);
    sample();
  }

  int geometry(String name) {
    return lookup(open(), name);
  }

  int geomCount() {
    return gaps.capacity();
  }

  double gap(int id) {
    return gaps.get(id);
  }

  DoubleBuffer car(int car) {
    return body.slice(car * BODY, BODY);
  }

  void torque(int axis, double drive, double steer) {
    controls.put(wheels[2 * axis], drive);
    controls.put(wheels[2 * axis + 1], steer);
  }

  void effort(int index, double value) {
    controls.put(drives[index], value);
  }

  double position(int index) {
    return joints.get(2 * index);
  }

  double velocity(int index) {
    return joints.get(2 * index + 1);
  }

  int prepare() {
    long start = System.nanoTime();
    int count = forward(open(), controls, tires);
    nativeNanos += System.nanoTime() - start;

    return count;
  }

  void tryForces() {
    long start = System.nanoTime();
    preview(open(), tires);
    nativeNanos += System.nanoTime() - start;
  }

  void sample() {
    long start = System.nanoTime();
    read(open(), body, gaps, joints);
    nativeNanos += System.nanoTime() - start;
  }

  double step() {
    long start = System.nanoTime();
    double time = advance(open(), contacts);
    nativeNanos += System.nanoTime() - start;

    return time;
  }

  static native String version();

  private static native long create(String xml);

  private static native int[] configure(long instance, int cars, int jointCount);

  private static native int bindJoint(
      long instance,
      int car,
      String name,
      String parent,
      boolean slide,
      boolean driven,
      double initial);

  private static native void initialize(long instance, double[] initial);

  private static native int lookup(long instance, String name);

  private static native int forward(long instance, DoubleBuffer controls, DoubleBuffer tires);

  private static native void preview(long instance, DoubleBuffer tires);

  private static native double advance(long instance, DoubleBuffer contacts);

  private static native void read(
      long instance, DoubleBuffer body, DoubleBuffer gaps, DoubleBuffer joints);

  private static native void destroy(long instance);

  @Override
  public void close() {
    if (handle == 0) {
      return;
    }

    destroy(handle);
    handle = 0;
  }
}
