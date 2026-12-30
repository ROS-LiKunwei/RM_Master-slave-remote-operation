# 天空端 RML63-III-6FB 基线 v1.0

2026-12-30 从天空端 RK3588 取回源码和现场配置。配套地面仓库为 `motor_can_ros2` 的 `v1.0`。

## 2026-12-29 联调记录

现场反馈为相机未拉流时遥操作正常。以下时间来自板卡日志，均为北京时间。

| 时间 | 节点记录 |
| --- | --- |
| 20:21:29 | 主臂对齐完成，开始发布从臂目标 |
| 20:22:29 至 20:22:35 | 确认接触，启动导纳回撤，恢复 Ruckig 跟踪，随后释放接触 |
| 20:24:49 | `rm_physical_master` 报告 `master stream interrupted` 并锁存故障，`rm_teleop_bridge` 同时触发 `SAFETY TRIP` |

日志未记录相机拉流状态，无法据此确定中断原因。此基线记录已测工况和一次保护事件，未验证拉流工况的稳定性。

## 运行配置

- `rml63_rk3588_physical_teleop.launch.py` 默认从 `/home/cat/rm_ws/.deployment` 读取本目录中的主臂现场 YAML 和工具负载 JSON。主臂文件中 `sync_only` 为 true，一键启动入口默认覆盖为 false。对齐和硬件使能仍需手动触发。
- 主臂到位要求每轴误差连续 100 ms 不超过 0.10 rad，对齐期间从臂漂移上限为 0.01 rad。主从映射零偏均为 0，主臂 J6 模型零偏为 +1.57 rad。
- 工具辨识质量约 0.15495 kg，测量原点平移按零偏移处理。默认配置 `rml63_iii_admittance_50_8.yaml` 设定接触确认和释放为 10 N、3 N，受限推进起点为 20 N，导纳启动和退出为 50 N、8 N。
- 本目录的 `rt_fastdds_profile.xml` 来自天空端 `/home/cat`。保留文件供核对，实际生效情况取决于启动进程的环境变量。

## 离线还原板卡源码

**模型差异影响碰撞检测。** 天空端仍有旧机型文件，且没有本机新增的 `tool0` 碰撞几何。本机主分支保留精简后的 RML63 模型和工具碰撞检测。要复现板卡版本，在本仓库根目录用 Bash 执行以下命令。它从同一仓库的历史提交恢复板卡模型、驱动配置目录和通用启动入口，只写入新目录，不启动节点。

```bash
set -e -o pipefail
out="$(mktemp -d)"
ws="$out/rm_ws"
mkdir -p "$ws/src" "$ws/.deployment"
git archive v1.0 -- . ':!deploy' ':!MUJOCO_LOG.TXT' ':!ros2_rm_robot/rm_description' |
  tar -xf - -C "$ws/src"
git archive 5124440063ec228c7f3e9e3fed1893fa5a1fb4a3 -- \
  ros2_rm_robot/rm_description ros2_rm_robot/rm_driver/config \
  ros2_rm_robot/rm_master_slave_teleop/launch/rm65_master_slave.launch.py \
  ros2_rm_robot/rm_moveit2_config/rm_63_config/config/rml_63_description.srdf |
  tar -xf - -C "$ws/src"
for file in rml63_physical_master_site.yaml rml63_tool_payload.json; do
  git show "v1.0:deploy/rk3588/$file" > "$ws/.deployment/$file"
done
chmod 600 "$ws/.deployment/rml63_tool_payload.json"
git show v1.0:deploy/rk3588/rt_fastdds_profile.xml > "$out/rt_fastdds_profile.xml"
printf '%s\n' "$out"
(cd "$ws" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum)
```

导出的 `rm_ws` 包含 995 个源码目录内文件和 2 份现场配置。文件清单的 SHA-256 应为 `33b60c5d4f99458bfcf206de210de719ce01dd5da272b9dd5f993a4f4846698b`。家目录中的 DDS 配置单独保存，不参与该值计算。
