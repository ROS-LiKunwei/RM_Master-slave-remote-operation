# 地面主臂 RK3588 基线 v1.0

2026-12-30 从地面板卡取回源码及配置。配套版本为天空端仓库的 `v1.0`。现场反馈为 2026-12-29 相机未拉流时遥操作正常。地面日志显示 20:21:53 进入拖动模式，20:25:15 退出。天空端 20:24:49 记录过一次主臂数据流中断，详见配套仓库的基线说明。

## 配置与模型

- 本目录的 `motor_config.yaml` 是板卡原件，工作空间为 `/home/cat/teleop_master_ws`。包内 `config/motor_config.yaml` 仅将模型路径换成本机的 `/home/likunwei/ws_master_arm`。两份文件都开启重力补偿，渐入时间为 0 s。
- 关节行程为 J1 ±2.9 rad、J2 至 J6 ±3.0 rad。J2、J3 补偿系数分别为 0.755、0.8，其他轴为 1.0。J6 模型零偏为 +1.57 rad，主从角度映射零偏仍为 0。
- 地面端和天空端共用同一份 `rm_ground_master_description`，由天空端仓库管理。地面工作空间中它与 `motor_can_ros2` 同级。
- `setup_teleop_master.bash` 与 `record_gravity_j23.sh` 位于板卡工作空间根目录。环境脚本依赖板卡另行安装的 `.deps`。Fast DDS 配置原件来自地面端 `/home/cat/rt_fastdds_profile.xml`，只供该端核对。

## 离线还原

在本仓库根目录用 Bash 执行。命令从两个本地标签导出到新目录，不覆盖工作空间，也不启动节点。导出范围为源码、现场参数和辅助脚本，不含构建产物、外部依赖和录包。

```bash
set -e -o pipefail
sky_repo=/home/likunwei/rm_ws/src
out="$(mktemp -d)"
ws="$out/teleop_master_ws"
mkdir -p "$ws/src/motor_can_ros2/include"
git archive v1.0 -- . ':!deploy' | tar -xf - -C "$ws/src/motor_can_ros2"
git -C "$sky_repo" archive v1.0 -- rm_ground_master_description | tar -xf - -C "$ws/src"
git show v1.0:deploy/rk3588/motor_config.yaml > "$ws/src/motor_can_ros2/config/motor_config.yaml"
for file in setup_teleop_master.bash record_gravity_j23.sh; do
  git show "v1.0:deploy/rk3588/$file" > "$ws/$file"
done
git show v1.0:deploy/rk3588/rt_fastdds_profile.xml > "$out/rt_fastdds_profile.xml"
printf '%s\n' "$out"
(cd "$ws" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum)
```

导出的 `teleop_master_ws` 包含 34 个源码目录内文件和 2 个根目录脚本。文件清单的 SHA-256 应为 `f46fd71f1a1707bb6817344d07d6a472d005fa7cb0c206ca87a6c15f8e979608`。家目录中的 DDS 配置单独保存，不参与该值计算。
