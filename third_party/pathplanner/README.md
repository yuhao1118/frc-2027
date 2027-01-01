# PathPlanner Java 源码

基线是 [mjansen4857/pathplanner@404adf9b00f75e2d989228d23501eb82675a832a](https://github.com/mjansen4857/pathplanner/tree/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib)，对应此前的 [dev-1437 工件](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425/artifacts/18099882768)。保留[原 MIT 许可](LICENSE)。[版本核对](../../specs/20261230-native-pathplanner/research.md)记录了工件与源码的对应关系。

[根构建](../../build.gradle)直接编译 `pathplannerlib/{core,commandsV3}/src/main/java`。不再安装这两个模块的 vendor 包。WPILib、Commands v3 和 Gson 由机器人项目提供。机器人包原有的源码备份包含此目录。

## 升级与检查

1. 从上游指定提交提取上述两个 Java 目录和 `pathplannerlib/LICENSE`，替换对应快照。独立提交原样导入，记录仓库、完整提交号和许可，便于查历史。这里不保存完整的上游 Git 历史。
2. 单独复核 [动态终点改动](../../specs/20270101-pathfind-dynamic-goal/plan.md)。库内只需看 Core 的 `SwerveDriveConfig`、`PathFollower`、`MotionResult` 与 Commands v3 的 `PathPlannerCommands`。在上游已支持同等语义时移除本地补丁。库提交可用 `git show --relative=third_party/pathplanner <commit>` 查看相对于上游根目录的差异。
3. 核对上游依赖和包名，执行 `./gradlew build :simChecks` 和[寻路验收](../../specs/20270101-pathfind-dynamic-goal/test-plan.md)。不要同时提供相同类名的 JAR。
