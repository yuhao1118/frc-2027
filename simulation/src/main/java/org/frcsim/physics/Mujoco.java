// 仅供物理库使用的 MuJoCo 原生入口。只在打开世界时加载，普通模型不依赖本机动态库。
// 一个实例独占模型与数据，关停后拒绝后续调用，C 端不调用 Java 或 FRC 设备。
package org.frcsim.physics;

import java.nio.file.Path;

final class Mujoco implements AutoCloseable {
  static {
    String location = System.getProperty("frcsim.native");
    if (location == null) throw new IllegalStateException("缺少 frcsim.native，请用 Gradle 启动 SIM");
    Path dir = Path.of(location).toAbsolutePath();
    try {
      if (System.getProperty("os.name").startsWith("Windows"))
        System.load(dir.resolve("mujoco.dll").toString());
      System.load(dir.resolve(System.mapLibraryName("frcsim")).toString());
    } catch (UnsatisfiedLinkError e) {
      throw new IllegalStateException(
          "MuJoCo 3.11.0 加载失败 " + System.getProperty("os.arch") + " " + dir, e);
    }
  }

  private long handle;

  Mujoco(String xml) {
    handle = create(xml);
  }

  private long open() {
    if (handle == 0) throw new IllegalStateException("物理世界已关闭");
    return handle;
  }

  double step() {
    return advance(open());
  }

  static native String version();

  private static native long create(String xml);

  private static native double advance(long instance);

  private static native void destroy(long instance);

  @Override
  public void close() {
    if (handle == 0) return;
    destroy(handle);
    handle = 0;
  }
}
