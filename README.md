# pose_fusion

零外部依赖、0 秒动态冷启动、即插即用的纯算法多传感器位姿融合库（C++11）。

## 特点
- **零外部依赖**：完全移除 Eigen、Sophus、UTM 及硬件串口代码，仅依赖标准 C++11 STL（全栈静态矩阵，滤波更新零堆分配）。
- **0 秒动态初始化**：无需开机静止 3 秒等待；首帧 IMU 即刻启动（重力估计初始横滚/俯仰），首帧磁力计或运动轨迹自动锁定航向，陀螺/加计零偏与轮速比例在线自适应收敛。
- **双层融合架构**：
  - `LocalState()`：IMU + 轮速/NHC + 重力 + ZUPT/ZARU，绝对连续无跳变，适合底盘控制。
  - `GlobalState()`：叠加 WGS84→ENU RTK GNSS、三层无量纲抗干扰磁力计、2D Procrustes 曲线/直线航向对齐、RA-EKF 残差自适应噪声。
- **长时遮挡与抗漂移/多径**：
  - `RtkConsistencyGuard` 双窗口局部里程计一致性校验（拦截 `status=4` 慢速斜坡漂移、静止慢漂与多径振荡），真实失锁（静默 `> 8 s`）后启用 `max_pos_step = 0.25 m` 平滑恢复。
  - RTK 航向锁定后 15 分钟内挂起磁力计融合（仅保留干扰监测），显著降低长时间失锁航向拖拽。
- **即插即用**：通过 CMake `add_subdirectory` 直接链接 `pose_fusion` 静态库，或使用 C ABI (`pose_fusion_c.h`) 嵌入任意语言/平台。

## 目录结构
```text
include/pose_fusion/
  math.hpp            # 零依赖 Vec/Mat/SO3 与 WGS84->ENU
  types.hpp           # 纯数据结构体、Config 与 FilterOptions
  riekf.hpp           # 15维 SE_2(3) x R^6 右不变 EKF
  guards.hpp          # 6个解耦健康/抗干扰/标定模块
  pose_fusion.hpp     # 双层融合引擎主接口
  pose_fusion_c.h     # 精简 C ABI 封装
src/
  riekf.cpp
  guards.cpp
  pose_fusion.cpp
  pose_fusion_c.cpp
examples/
  run_dataset.cpp     # 命令行评测/压测工具
data/
  manifest.csv        # 32 组数据集索引与元信息（类别、时长、帧数、天线杆臂）
  rtk_mower/          # 10 组室外 RTK 割草机 CSV 数据集
  indoor_no_gnss/     # 4 组室内无 GNSS CSV 数据集
  vehicle_100hz/      # 1 组 100Hz 车载跨平台 CSV 数据集
  field_mower_rtk/    # 13 组实车割草机 RTK 融合 CSV 数据集（含状态切换/打滑/filt254）
  field_mower_odom/   # 4 组实车割草机无 GNSS ODOM+IMU CSV 数据集
eval_fusion.py        # 全量基准测试（Suite A/B/C1/C2/C2b/C3/C4/D/E/F/G）
```

## 标准 CSV 数据格式
统一 8 列 RFC-4180 CSV（表头 `type,t,v1,v2,v3,v4,v5,v6`，SI 单位 / WGS84 角度 / 单调秒，CLI 同时兼容旧版空格分隔输入）：
- `IMU,t,gx,gy,gz,ax,ay,az`
- `ODOM,t,vx,vw,,,,`
- `GNSS,t,status,lat,lon,alt[,ve,vn]`（可选 `v5=ve, v6=vn` 为 ENU 多普勒地速 `m/s`，缺失时留空 `,,`；`pose_fusion_cli` 检测到后会默认解析并融合，可通过 `--no-gnss-vel` 关闭）
- `MAG,t,mx,my,mz,,,`

`data/field_mower_rtk/*.csv` 额外包含 5 列接收机遥测元数据（表头扩展为 13 列：`type,t,v1,v2,v3,v4,v5,v6,rtk_sat,rtk_age,rtk_hacc,rtk_vacc,rtk_fstat`），并向后完全兼容 8 列 CSV：
- `rtk_sat`：搜星数
- `rtk_age`：差分电台/基站账龄（秒）
- `rtk_hacc` / `rtk_vacc`：厂商 0–100 信号质量评分（非米级标准差，老款模块不支持时留空）
- `rtk_fstat`：厂商 RTK 滤波/基站状态码（如 `0` / `254` / `255`）

## 编译与运行
```bash
./build.sh
./output/bin/pose_fusion_cli data/rtk_mower/6-25-2.csv output/6-25-2_out.csv
python3 eval_fusion.py
```

## CMake 集成示例
```cmake
add_subdirectory(pose_fusion)
target_link_libraries(your_app PRIVATE pose_fusion)
```

```cpp
#include "pose_fusion/pose_fusion.hpp"

pose_fusion::Config cfg;
cfg.gnss_lever_arm = pose_fusion::Vec3(-0.05, 0.14, 0.0);
pose_fusion::PoseFusion engine(cfg);

// 无需预静止等待，直接喂入传感器数据：
engine.ProcessImu(imu);
engine.ProcessOdom(odom);
engine.ProcessGnss(gnss);
engine.ProcessMag(mag);

const auto& global = engine.GlobalState();
const auto& local  = engine.LocalState();
```
