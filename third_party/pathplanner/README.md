# PathPlanner Java 开发构建

这里保留 [PR 1193 的固定提交](https://github.com/mjansen4857/pathplanner/tree/404adf9b00f75e2d989228d23501eb82675a832a) 对应的 [Actions 工件 dev-1437](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425/artifacts/18099882768) 中的原版 Core 和 Commands v3 Java 包。工件有保留期限，团队和 CI 可以直接用仓库内的最小 Maven 目录构建。

- 每个模块保留同一版本的 JAR、POM 和 Gradle Module Metadata。用 [官方许可](LICENSE)，不修改二进制。两份对应的 vendor 清单放在 [vendordeps](../../vendordeps/)。
- [build.gradle](../../build.gradle) 只从这里解析 `com.pathplanner.lib`。WPILib 和其余依赖继续使用各自的仓库。
- 对应来源、校验值和实验见[调研记录](../../specs/20261230-native-pathplanner/research.md)。升级时同时核对两份清单和两份包的版本。采用正式发布的 Maven 版本后，可移除本目录、专用仓库配置、备份和忽略例外。
