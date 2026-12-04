# yaww-sim

《运动世界校园》拟真模型库（**Rust**）：接收一个 school mod（路网 / 围栏 / 规则）+ 模拟参数（内置默认值表，可逐项覆盖）+ 一个随机种子，产出一条可上传的跑步记录（`RunRecord`）。

**纯库**：无网络、无配置文件、无 GUI。mod 的拉取（manifest 解析、CDN 下载、缓存）由调用方完成，把 JSON 整体交给 `SchoolMod::from_value` 即可。

## 交付形态

| 产物 | 用途 |
| --- | --- |
| `yaww_sim` lib crate | Rust 客户端（yaww-core）直接 `cargo` 依赖；算法与判定共库 |
| `yaww-sim-cli` 二进制 | Python GUI / 脚本调用：`--mod + --start + --seed` 进，RunRecord JSON 出 |

## CLI 用法

```bash
yaww-sim-cli --mod collected/73d8d63.json \
             --start "113.4127166,22.47571269" \
             --seed 42 --gender male \
             --out record.json
```

release 构建单条记录 < 0.4 s（8.2 km / 78 min / 935 个 5 s fix）。

## 库用法（Rust）

```rust
use yaww_sim::{SchoolMod, SimParams, simulate};

let m = SchoolMod::from_path("collected/73d8d63.json")?;
let record = simulate(&m, &SimParams::default(),
                      (113.4127166, 22.47571269), 42, "male", true)?;
println!("{} m, {:.2} min/km", record.total_m, record.pace_min_per_km());
```

同一个 `(mod, params, start, seed)` 组合完整复现同一条记录——全部随机性（打卡点、漫步、加减速、徘徊时长、收尾截断）由单种子派生。注意：Rust 与 Python 的 RNG 流不同，跨语言同 seed 不逐位一致；对拍走统计形状（距离/时长/配速分布）。

## 模块对照（Python 参照实现 → Rust）

| Python（`src/yaww_sim/`） | Rust（`src/`） | 内容 |
| --- | --- | --- |
| `geo/` | `geo/` | 投影、多边形测试、折线工具 |
| `routing/models.py` | `models.rs` | Edge / Area / RouteResult / PointRun |
| `routing/dijkstra.py` | `dijkstra.rs` | 最短路（单行道约束） |
| `routing/campus_map.py` | `campus_map.rs` | 建图、路由、打卡点、跑圈（`plan_point_run` 未移植：已退役模式） |
| `routing/stroll.py` | `stroll.rs` | 右侧车道漫步、拐弯圆弧、跑道分道 |
| `routing/pacing.py` | `pacing.rs` | 速度调度、耐力、加减速、步频 |
| `routing/altitude.py` | `altitude.rs` | 海拔剖面 + 设备抖动 + 路拱 |
| `routing/immersive.py` | `immersive.rs` | 逐点揭示的评分跑状态机 |
| `pipeline.py` | `pipeline.rs` | `simulate` 门面 + `RunRecord` |
| `mod.py` / `params.py` | `moddata.rs` / `params.rs` | mod 契约、参数默认值表 |

模型全部行为常量（速度、耐力、加减速带、慢点、跑道分道等）集中在 `pacing.rs` / `stroll.rs` 常量区，与 campus-nav-alg 仓库 `docs/model-constants.md` 一一对应（交付要点清单）。

## 与其他仓库的关系

- **yaw-world-school-mods**：mod 数据源（jsDelivr 交付），本库只消费其解析结果。
- **yaw-world-core（ywc）**：本 crate 即算法本体，ywc 依赖或收编此 crate，「移植」这一步不存在。
- **campus-nav-alg**：Python 参照实现 + GUI（薄壳，调 CLI 或经 PyO3 嵌入）。Python 版保留作对拍参照。

## 开发

```bash
cargo test          # 20 项：单元 + 真实 mod 集成
cargo build --release
```

集成测试读取工作区 `yaw-world-school-mods/collected/73d8d63.json`，缺文件时自动跳过。
