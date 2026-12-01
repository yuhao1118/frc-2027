// 提供 SHA-256 摘要，供各模块配置在日志边界校验完整性。
// 纯工具，不读配置或设备。
package frc.robot.util;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;

/** 配置校验和工具；各模块配置的 json/checksum 与回放边界共用。 */
public final class Checksums {
  private Checksums() {}

  public static String sha256(String data) {
    try {
      return HexFormat.of()
          .formatHex(
              MessageDigest.getInstance("SHA-256").digest(data.getBytes(StandardCharsets.UTF_8)));
    } catch (NoSuchAlgorithmException e) {
      throw new IllegalStateException("Required SHA-256 algorithm unavailable", e);
    }
  }
}
