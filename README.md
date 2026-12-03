# pairwise-trail-record-replay

## 领域

应用开发

## 主题

运动轨迹记录与回放

## 说明

上报按序号重排、暂停按分段断开、抽稀按速度自适应、缓存按分段压缩、
插值按时间戳、回放按真实节奏。

## 目录

- `mobile/__init__.py`
- `mobile/trailreplay.py`：六项修复 + 9 个生命周期入口，纯标准库实现
- `tests/test_trailreplay.py`：15 个参数化用例
- `conftest.py`：把仓库根目录加入 `sys.path`

## 运行

```bash
python -m pytest -q
```

## 实现要点

| 入口 | 修复 |
| --- | --- |
| `trl_ordered_upload` | 按设备 `seq` 重排上报包，去重、报告缺号；无序号时回退到采样时间戳 |
| `trl_pause_segment` | 暂停标记或超过 `pause_gap_s` 的采样间隔处切段，段间不连直线 |
| `trl_slow_thinning` | 阈值 `速度 × 时间窗 × 系数` 并夹在上下限，慢速保留转弯，快速压缩冗余 |
| `trl_cache_evict` | 超限时按“段”压缩（Douglas–Peucker 保形），不够才整段淘汰并标记 |
| `trl_replay_interp` | 帧时间轴来自采样时间戳，段内线性插值，停顿生成原地保持帧 |
| `trl_accuracy_gate` | 剔除精度不足与超过物理速度上限的瞬移点 |

所有入口对无参、`None`、垃圾输入都返回结构化结果而不抛异常；`fn(1)`
会运行内置确定性演示并返回带 `ok=True` 的证据字典。

