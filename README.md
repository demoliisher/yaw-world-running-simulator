# yaw-world-running-simulator

《运动世界校园》拟真模型库（**Rust**）：接收一个 school mod（路网 / 围栏 / 规则）+ 模拟参数（内置默认值表，可逐项覆盖）+ 一个随机种子，产出一条可上传的跑步记录（`RunRecord`）。

**纯库**：无网络、无配置文件、无 GUI。mod 的拉取（manifest 解析、CDN 下载、缓存）由调用方完成，把 JSON 整体交给 `SchoolMod::from_value` 即可。

## 打卡点的两种来源

打卡点信息在真实流程里由运动世界服务器下发（`v560/get/{key}/distance/{minDistance}` 的 `pointsResModels[]`）。本库对它的处理分两条路径：

| 入口 | 打卡点来源 | 用途 |
| --- | --- | --- |
| `simulate_with_points` / CLI `--points` | **调用方传入**：服务器响应解析后的 `SimCheckpoint` 数组（GCJ-02，恰一个 `is_fixed`） | 正式路径，产物可上传 |
| `simulate` / CLI 缺省 | **库内 RNG 随机撒点**（台架行为） | 离线检视台架：产物形状正确，但携带服务器从未下发的点，**不可上传** |

`SimCheckpoint` 字段：`id / name / gcj02: (lng, lat) / radius_m / is_fixed`，与安卓客户端解析产物 `RunCheckpoint`（`data/runarea/CampusZone.kt`）逐字段对应。原始响应的两套坐标（`lon/lat` 与 `glon/glat`）的换算坑在客户端解析层解决，本库只收 GCJ-02 一份。`is_fixed` 的点排在跑程最后（终点打卡点）。

## 交付形态

| 产物 | 用途 |
| --- | --- |
| `simulator` lib crate | Rust 程序直接 `cargo` 依赖（如桌面端 yaw-world-windows） |
| `libsimulator.so` + 安卓端 `NativeSimulator` | 安卓客户端 yaw-world-android：`--features jni-bridge` 编出的 JNI 门，入口 `simRun` 与 `version`，请求与应答文档见 `src/ffi.rs` |
| `yaw-world-running-simulator-cli` 二进制 | 脚本调用：`--mod + --start + --seed` 进，RunRecord JSON 出 |

## CLI 用法

```bash
# 台架模式（打卡点本地随机，不可上传）
yaw-world-running-simulator-cli --mod collected/73d8d63.json \
             --start "113.4127166,22.47571269" \
             --seed 42 --gender male \
             --out record.json

# 正式模式（打卡点来自服务器，可上传）
yaw-world-running-simulator-cli --mod collected/73d8d63.json \
             --start "113.4127166,22.47571269" \
             --points points.json \
             --seed 42 --gender male \
             --out record.json
```

`points.json` 是 `SimCheckpoint` 数组：

```json
[
  {"id": 1, "name": "打卡点 1", "gcj02": [113.4127, 22.4757], "radius_m": 25.0, "is_fixed": false},
  {"id": 2, "name": "打卡点 2", "gcj02": [113.4201, 22.4802], "radius_m": 25.0, "is_fixed": true}
]
```

release 构建单条记录 < 0.4 s（8.2 km / 78 min / 935 个 5 s fix）。

## 库用法（Rust）

```rust
use simulator::{SchoolMod, SimParams, SimCheckpoint, simulate_with_points};

let m = SchoolMod::from_path("collected/73d8d63.json")?;
let points = vec![
    SimCheckpoint { id: 1, name: "打卡点 1".into(), gcj02: (113.4127, 22.4757), radius_m: 25.0, is_fixed: false },
    SimCheckpoint { id: 2, name: "打卡点 2".into(), gcj02: (113.4201, 22.4802), radius_m: 25.0, is_fixed: true },
];
let record = simulate_with_points(&m, &SimParams::default(),
                      (113.4127166, 22.47571269), &points, 42, "male", true)?;
println!("{} m, {:.2} min/km", record.total_m, record.pace_min_per_km());
```

同一个 `(mod, params, points, start, seed)` 组合完整复现同一条记录——打卡点之外的随机性（漫步、加减速、徘徊时长、收尾截断）由单种子派生；正式路径里打卡点本身是服务器下发的事实，不再参与随机。注意：Rust 与 Python 的 RNG 流不同，跨语言同 seed 不逐位一致；对拍走统计形状（距离/时长/配速分布）。

## 模块对照（Python 参照实现 → Rust）

| Python（原 `src/yaww_sim/`，已删） | Rust（`src/`） | 内容 |
| --- | --- | --- |
| `geo/` | `geo/` | 投影、多边形测试、折线工具 |
| `routing/models.py` | `models.rs` | Edge / Area / RouteResult / PointRun |
| `routing/dijkstra.py` | `dijkstra.rs` | 最短路（单行道约束） |
| `routing/campus_map.py` | `campus_map.rs` | 建图、路由、打卡点、跑圈（`plan_point_run` 未移植：已退役模式） |
| `routing/stroll.py` | `stroll.rs` | 右侧车道漫步、拐弯圆弧、跑道分道 |
| `routing/pacing.py` | `pacing.rs` | 速度调度、耐力、加减速、步频 |
| `routing/altitude.py` | `altitude.rs` | 海拔剖面 + 设备抖动 + 路拱 |
| `routing/immersive.py` | `immersive.rs` | 逐点揭示的评分跑状态机（`start` 台架随机撒点 / `start_from_points` 服务器点集注入） |
| `pipeline.py` | `pipeline.rs` | `simulate` 门面 + `RunRecord` |
| `mod.py` / `params.py` | `moddata.rs` / `params.rs` | mod 契约、参数默认值表 |

模型全部行为常量（速度、耐力、加减速带、慢点、跑道分道等）集中在 `pacing.rs` / `stroll.rs` 常量区，与已删除的 campus-nav-alg 仓库 `docs/model-constants.md`（交付要点清单）同源，该文档随仓库退役；常量出处见工作区根 TODO「台架」节。

## 与其他仓库的关系

- **yaw-world-school-modules**：mod 数据源（jsDelivr 交付），本库只消费其解析结果。
- **yaw-world-protocol**：两个仓库各自出一个 `.so`，互不依赖。打卡点由它的网络层向服务器请求，安卓客户端解析后经 `simRun` 的请求文档喂进来。

## 开发

```bash
cargo test          # 48 项：单元 + 真实 mod 集成
cargo build --release

# 安卓产物（工作目录：本仓库），产物契约与版本串同步见 yaw-world-android 的 .agents/knowledge/core-artifact-contract.md
cargo ndk -t arm64-v8a \
  -o <yaw-world-android>/app/src/main/jniLibs build --release --features jni-bridge
```

集成测试读取工作区 `yaw-world-school-modules/collected/73d8d63.json`，缺文件时自动跳过。`--features jni-bridge` 不是默认特性，漏掉时编出的 `.so` 没有任何 `NativeSimulator_` 符号。
