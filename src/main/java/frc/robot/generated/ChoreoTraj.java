// 导出标定轨迹索引与模型参数，供自动加载及资产校验使用。
// 由 tools/generate_trajectories.py 生成；修改模型后重生成，禁止手改。
package frc.robot.generated;

import java.util.List;
import java.util.Map;

public final class ChoreoTraj {
  private ChoreoTraj() {}
  public static final List<String> CALIBRATION_PATHS = List.of("straight", "arc", "figure8", "rotateTranslate", "return", "continuous");
  public record Asset(String sha256, String modelSHA256) {}
  public static final Map<String, Asset> ASSETS = Map.ofEntries(
      Map.entry("6766-A-straight", new Asset("108e1d053242c516d479a4c13346c5ec720b6b5e0d89f55f0f658cf0ad68a724", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-arc", new Asset("2d212ac648c3e21c9c0dfed38300862ee50c0d572dbc3454325dc7d5ab0f6d72", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-figure8", new Asset("047c0a8edbe9bfc8d112fe32b71c0ed986ec9822fb18d5f50cedbae5bcec5a8d", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-rotateTranslate", new Asset("c7bb214887ba5a65c556247a567dbaa6485aa68a663d388da43409b8773ae990", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-return", new Asset("528a105ed4cbb743a09813abc4854412f62295dbe7acc82f08cc939937be490e", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-continuous", new Asset("75a4dcf6cc4fff64ffbbd4982c4f16175edfba863c22e6de05085888500c7cde", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("6766-A-visionBlindSpot", new Asset("dc196868ea19579efc5261793aef10bb8a63f707d677f0153c7a3221463684f3", "5e44a93fcef921f27d519a41780f0aed1ca39b146272d7f9c311d84eff3529af")),
      Map.entry("secondary-B-straight", new Asset("673a4b0edcade887e35c9c3f6edddea7b8683787209df51a97ea14dbf3d0a516", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-arc", new Asset("20f211e0403ae4c88bda2ba119088875f1f04d4d695d010eebf77f21702e5989", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-figure8", new Asset("29a5c6874008883404dea3d7d4baa9bba3be18264b67f5aee7223ddde64e1c76", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-rotateTranslate", new Asset("ecd827b4eb77c6247b828787b1a234e2fd71511a5945739c2a8b33701bb23154", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-return", new Asset("2da6046f2312490283d27073a2b8ad666ea9e9ef676572902cf64141d894d3d2", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-continuous", new Asset("2ba1ae63020aefa33eda22ff8e5805a072ffb0b3290b6f61b06a17c08fd35aae", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")),
      Map.entry("secondary-B-visionBlindSpot", new Asset("6fd15ea8335ea7b57bb36bbfbb5144e40f051272908f802f6281109b5a3fdd99", "43098a9a29fad2250575a60d4f3596b461b4ffb752e1d45afa8bd56336c859d6")));
}
