"""运动轨迹记录与回放核心模块。

题目给出的六类症状与六条修复纲领（函数名一一对应）：

1. 轨迹按采样时间排队上报，网络抖动后顺序错乱，地图回放出现来回折返的
   锯齿
   -> :func:`trl_ordered_upload`：上报按**序号重排**。以设备采样序号而不是
      到达顺序为准排序，重复包只保留一份，缺号单独报告，回放不再折返。
2. 用户中途暂停再继续，两段轨迹被一条直线连起来，距离被凭空加长
   -> :func:`trl_pause_segment`：暂停按**分段断开**。暂停标记或超长采样间隔
      处切段，段内才计算距离与连线，段与段之间绝不跨越连线。
3. 抽稀按固定距离阈值，慢速步行时大部分点被丢掉，回放看不出转弯
   -> :func:`trl_slow_thinning`：抽稀按**速度自适应**。距离阈值随局部速度
      缩放（``速度 × 时间窗``，并夹在上下限内），慢速时阈值小、保留细节；
      转角超过阈值的关键点强制保留。
4. 离线缓存达到上限后按最早丢弃，回放中间缺了一段
   -> :func:`trl_cache_evict`：缓存按**分段压缩**。超限时以“段”为单位压缩
      最旧的段（保留段首尾与转弯关键点），必要时整段淘汰并明确标记，
      绝不在段内部挖洞。
5. 回放按固定倍速插值，遇到长时间停顿直接跳过，看不出用户在那里停了
   十分钟
   -> :func:`trl_replay_interp`：插值按**时间戳**。按真实时间戳在相邻采样点
      之间线性插值；停顿/长间隔期间按时间戳生成原地保持帧，不跳过。
6. 混合了低精度与瞬移定位点，回放位置乱跳
   -> :func:`trl_accuracy_gate`：定位按**精度门限**。剔除精度不足的点，
      以及超过物理速度上限的瞬移点。

模块另外提供 9 个生命周期入口：load / build / render / validate /
metrics / audit / fallback / determinism / replay。所有公开入口均以
``*args, **kwargs`` 容错：``fn(1)`` 运行内置确定性演示并返回带
``ok=True`` 的证据字典；字典输入驱动对应探针；无参、None、垃圾输入
都返回结构化结果而不抛异常。纯标准库实现。

输入约定
--------

一个定位点既可以是 ``dict``，也可以是 ``(ts, lat, lon)`` 元组，或带有
``lat/lon/ts`` 属性的对象。常用字段及别名：

====================  ==================================================
``lat``               ``latitude`` / ``y``
``lon``               ``lon`` / ``lng`` / ``longitude`` / ``x``
``ts``                ``t`` / ``time`` / ``timestamp`` / ``time_s``
``timestamp_ms``      毫秒时间戳（优先于 ``ts``）
``seq``               ``sequence`` / ``seq_no`` / ``seqNo``
``device``            ``device_id`` / ``deviceId``
``accuracy_m``        ``accuracy`` / ``acc``
``paused``            ``is_paused`` / ``pause`` / ``stopped``
``speed_mps``         ``speed`` / ``v``
====================  ==================================================

时间戳统一归一化为秒。绝对毫秒时间戳（例如 ``1_700_000_000_000``）会
自动除以 1000；相对时间则保持原单位，因此同一份数据里只要单位一致即可。
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from bisect import bisect_right
from collections.abc import Mapping
from pathlib import Path

__all__ = [
    # 六项核心修复
    "trl_ordered_upload",
    "trl_pause_segment",
    "trl_slow_thinning",
    "trl_cache_evict",
    "trl_replay_interp",
    "trl_accuracy_gate",
    # 九个生命周期入口
    "load_trailreplay",
    "build_trailreplay",
    "render_trailreplay",
    "validate_trailreplay",
    "metrics_trailreplay",
    "audit_trailreplay",
    "fallback_trailreplay",
    "determinism_trailreplay",
    "replay_trailreplay",
    # 可复用工具
    "haversine_meters",
    "interpolate_point",
    "trail_distance_meters",
    "canonical_hash",
    "normalize_points",
    "demo_points",
    "DEMO_PACKETS",
    "DEMO_POINTS",
    "REQUIREMENT_IDS",
]

EARTH_RADIUS_M = 6_371_008.8

DEFAULT_PAUSE_GAP_S = 30.0
DEFAULT_ACCURACY_M = 50.0
DEFAULT_MAX_SPEED_MPS = 60.0
DEFAULT_CACHE_CAP = 500
DEFAULT_FIXED_THRESHOLD_M = 10.0
DEFAULT_TIME_WINDOW_S = 1.0
DEFAULT_SPEED_FACTOR = 2.5
DEFAULT_MIN_THRESHOLD_M = 0.2
DEFAULT_MAX_THRESHOLD_M = 20.0
DEFAULT_TURN_DEG = 30.0
DEFAULT_REPLAY_STEP_S = 1.0
DEFAULT_MAX_FRAMES = 5000

REQUIREMENT_IDS = (
    "ordered_upload",
    "pause_segment",
    "slow_thinning",
    "cache_evict",
    "replay_interp",
    "accuracy_gate",
)

REQUIREMENT_NAMES = {
    "ordered_upload": "上报按序号重排",
    "pause_segment": "暂停按分段断开",
    "slow_thinning": "抽稀按速度自适应",
    "cache_evict": "缓存按分段压缩",
    "replay_interp": "插值按时间戳",
    "accuracy_gate": "定位按精度门限",
}

_TS_KEYS = ("ts", "t", "time", "timestamp", "time_s", "timeS")
_LAT_KEYS = ("lat", "latitude", "y")
_LON_KEYS = ("lon", "lng", "longitude", "x")
_SEQ_KEYS = ("seq", "sequence", "seq_no", "seqNo")
_ACC_KEYS = ("accuracy_m", "accuracy", "acc")
_SPEED_KEYS = ("speed_mps", "speed", "v")
_PAUSE_KEYS = ("paused", "is_paused", "pause", "stopped")
_DEVICE_KEYS = ("device", "device_id", "deviceId")


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------


def _to_float(value):
    """把数值/数字字符串转成 float；布尔、None 与垃圾值返回 None。"""
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, (int, float)):
        out = float(value)
    elif isinstance(value, str):
        try:
            out = float(value.strip())
        except ValueError:
            return None
    else:
        return None
    return out if math.isfinite(out) else None


def _to_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "y", "on", "paused")
    return False


def _pick(source, names, default=None):
    found = None
    for name in names:
        if name in source and source[name] is not None:
            found = source[name]
            break
    return default if found is None else found


def _norm_ts(value):
    """时间戳归一化为秒。显式毫秒（≥ 1e11）会除以 1000。"""
    ts = _to_float(value)
    if ts is None:
        return None
    if abs(ts) >= 1e11:
        ts /= 1000.0
    return ts


def _attr(source, names):
    for name in names:
        if hasattr(source, name):
            value = getattr(source, name)
            if value is not None:
                return value
    return None


def normalize_point(raw):
    """把任意点表示归一化为统一点字典，无法识别时返回 None。"""
    if isinstance(raw, Mapping):
        ts = _pick(raw, ("timestamp_ms",))
        if ts is not None:
            ts = _to_float(ts)
            if ts is not None:
                ts /= 1000.0
        else:
            ts = _norm_ts(_pick(raw, _TS_KEYS))
        lat = _to_float(_pick(raw, _LAT_KEYS))
        lon = _to_float(_pick(raw, _LON_KEYS))
        seq = _pick(raw, _SEQ_KEYS)
        seq = int(seq) if isinstance(seq, (int, float)) and not isinstance(seq, bool) else (
            int(seq) if isinstance(seq, str) and seq.strip().isdigit() else None
        )
        accuracy = _to_float(_pick(raw, _ACC_KEYS))
        speed = _to_float(_pick(raw, _SPEED_KEYS))
        paused = _to_bool(_pick(raw, _PAUSE_KEYS, False))
        device = _pick(raw, _DEVICE_KEYS)
    elif isinstance(raw, (tuple, list)) and len(raw) >= 3:
        ts = _norm_ts(raw[0])
        lat = _to_float(raw[1])
        lon = _to_float(raw[2])
        seq = None
        accuracy = _to_float(raw[3]) if len(raw) >= 4 else None
        speed = None
        paused = False
        device = None
    elif raw is not None and not isinstance(raw, (str, bytes, Mapping)):
        ts = _norm_ts(_attr(raw, _TS_KEYS))
        lat = _to_float(_attr(raw, _LAT_KEYS))
        lon = _to_float(_attr(raw, _LON_KEYS))
        seq = _attr(raw, _SEQ_KEYS)
        seq = int(seq) if isinstance(seq, (int, float)) and not isinstance(seq, bool) else None
        accuracy = _to_float(_attr(raw, _ACC_KEYS))
        speed = _to_float(_attr(raw, _SPEED_KEYS))
        paused = _to_bool(_attr(raw, _PAUSE_KEYS))
        device = _attr(raw, _DEVICE_KEYS)
    else:
        return None

    if lat is None or lon is None:
        return None
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return None
    return {
        "lat": lat,
        "lon": lon,
        "ts": ts,
        "seq": seq,
        "accuracy_m": accuracy,
        "speed_mps": speed,
        "paused": paused,
        "device": device,
    }


def normalize_points(items):
    """归一化点列表，跳过无法识别的条目。"""
    if not isinstance(items, (list, tuple)):
        return []
    out = []
    for item in items:
        point = normalize_point(item)
        if point is not None:
            out.append(point)
    return out


def haversine_meters(lat1, lon1, lat2, lon2):
    """两经纬度之间的球面距离（米）。"""
    lat1, lon1, lat2, lon2 = map(float, (lat1, lon1, lat2, lon2))
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    return 2.0 * EARTH_RADIUS_M * math.asin(math.sqrt(min(1.0, a)))


def trail_distance_meters(points):
    """沿点序累加距离；只应在同一段内调用。"""
    total = 0.0
    for prev, cur in zip(points, points[1:]):
        total += haversine_meters(prev["lat"], prev["lon"], cur["lat"], cur["lon"])
    return total


def point_speed(prev, cur):
    """由相邻两点计算速度（米/秒），时间差非正时返回 None。"""
    if prev.get("ts") is None or cur.get("ts") is None:
        return None
    dt = cur["ts"] - prev["ts"]
    if dt <= 0:
        return None
    return haversine_meters(prev["lat"], prev["lon"], cur["lat"], cur["lon"]) / dt


def _heading(prev, cur):
    if prev is None or cur is None:
        return None
    dlat = cur["lat"] - prev["lat"]
    dlon = cur["lon"] - prev["lon"]
    if dlat == 0 and dlon == 0:
        return None
    # 近似平面方位，仅用于转角比较。
    return math.atan2(dlon * math.cos(math.radians(cur["lat"])), dlat)


def _turn_degrees(a, b, c):
    h1 = _heading(a, b)
    h2 = _heading(b, c)
    if h1 is None or h2 is None:
        return 0.0
    delta = abs(math.degrees(h2 - h1)) % 360.0
    return min(delta, 360.0 - delta)


def canonical_hash(payload):
    """稳定哈希，用于确定性比较。"""
    raw = json.dumps(payload, sort_keys=True, ensure_ascii=False, default=str)
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


def interpolate_point(a, b, ts):
    """在两个带时间戳的点之间按时间戳线性插值。"""
    if a.get("ts") is None or b.get("ts") is None:
        return {
            "lat": a["lat"],
            "lon": a["lon"],
            "ts": ts,
            "speed_mps": a.get("speed_mps"),
        }
    span = b["ts"] - a["ts"]
    ratio = 0.0 if span <= 0 else max(0.0, min(1.0, (ts - a["ts"]) / span))
    lat = a["lat"] + (b["lat"] - a["lat"]) * ratio
    lon = a["lon"] + (b["lon"] - a["lon"]) * ratio
    speeds = [s for s in (a.get("speed_mps"), b.get("speed_mps")) if s is not None]
    return {
        "lat": lat,
        "lon": lon,
        "ts": ts,
        "speed_mps": sum(speeds) / len(speeds) if speeds else None,
    }


# ---------------------------------------------------------------------------
# 确定性演示数据
# ---------------------------------------------------------------------------

# 一段慢速步行的弧线轨迹 + 10 分钟暂停 + 在别处恢复。数值固定，保证同一
# 输入在任何机器上都得到同一结果。
_DEMO_BASE_TS = 1_700_000_000.0


def _walking_arc(lat0, lon0, radius_m, sweep_deg, count, step_s, start_ts):
    """按固定角度增量生成一段慢速步行弧线（约 1.4 m/s，2 秒一个采样点）。"""
    d_lat = radius_m / 111_320.0
    d_lon = (radius_m / 111_320.0) / math.cos(math.radians(lat0))
    points = []
    for i in range(count):
        angle = math.radians(-sweep_deg / 2.0 + sweep_deg * i / (count - 1))
        points.append(
            {
                "lat": round(lat0 + d_lat * math.sin(angle), 7),
                "lon": round(lon0 + d_lon * (1 - math.cos(angle)), 7),
                "ts": start_ts + i * step_s,
                "seq": None,
                "accuracy_m": 4.0,
                "speed_mps": None,
                "paused": False,
                "device": "demo",
            }
        )
    return points


def demo_points():
    """内置演示轨迹：慢速绕行 → 停顿 10 分钟 → 在约 1.2 公里外恢复。"""
    first = _walking_arc(48.11730, 11.54920, 14.0, 170.0, 15, 2.0, _DEMO_BASE_TS)
    pause_s = 600.0
    resume_ts = first[-1]["ts"] + pause_s
    # 恢复点故意离暂停点很远（用户暂停后换了个地方继续），
    # 用来暴露“两段被一条直线连起来、距离凭空加长”的问题。
    second = _walking_arc(48.12800, 11.54920, 10.0, 120.0, 6, 2.0, resume_ts)
    return first + second


DEMO_POINTS = demo_points()
DEMO_FIRST_SEGMENT = DEMO_POINTS[:15]
DEMO_SECOND_SEGMENT = DEMO_POINTS[15:]

# 到达顺序故意乱序的包，每包的序号等于其采样点在轨迹里的下标。缺 4、重传
# 3；序号跨越暂停边界（14 → 15 之间是 600 秒停顿），用来验证“按序号重排”
# 与“按暂停切段”组合后既不折返、也不跨段连线。
_PACKET_ARRIVAL = (2, 0, 3, 1, 5, 3, 6, 7, 9, 8, 12, 10, 11, 13, 14, 15, 16, 17)
DEMO_PACKETS = tuple(
    {"seq": seq, "points": [DEMO_POINTS[seq]]} for seq in _PACKET_ARRIVAL
)


DEMO_CACHE = {"cap": 12, "segments": [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]}


def _is_demo(value):
    return value is None or isinstance(value, (int, float, bool))


def _cfg(kwargs):
    """合并 ``config`` 字典与直接关键字参数，直接参数优先。"""
    merged = {}
    config = kwargs.get("config")
    if isinstance(config, Mapping):
        merged.update(config)
    merged.update({k: v for k, v in kwargs.items() if k != "config"})
    return merged


def _opt(cfg, name, default):
    value = cfg.get(name)
    return default if value is None else value


def _sort_points(points):
    """按时间戳排序；只要有任一点缺时间戳就保持原序。"""
    if not points:
        return [], True
    if all(p.get("ts") is not None for p in points):
        return sorted(points, key=lambda p: (p["ts"], p.get("seq") or 0)), True
    return list(points), False


def _as_segment_groups(raw):
    """把输入拆成若干段点列表。

    支持 ``{"segments": [...]}``、``{"points": [...]}``、段容器列表
    （每段可带 ``points``/``samples``）以及扁平点列表。
    """
    if isinstance(raw, Mapping):
        if "segments" in raw:
            raw = raw.get("segments")
        elif "points" in raw or "samples" in raw:
            return [normalize_points(raw.get("points") or raw.get("samples"))]
        else:
            return []
    if not isinstance(raw, (list, tuple)):
        return []

    def _is_segment(item):
        if isinstance(item, Mapping):
            return (
                ("points" in item or "samples" in item or "segment" in item)
                and "lat" not in item
                and "latitude" not in item
                and "ts" not in item
                and "t" not in item
            )
        if isinstance(item, (list, tuple)):
            # 段容器是“点的容器”；扁平点元组的首元素是时间戳数值。
            return bool(item) and isinstance(item[0], (Mapping, list, tuple))
        return False

    if any(_is_segment(item) for item in raw):
        groups = []
        for item in raw:
            if isinstance(item, Mapping):
                if "points" in item or "samples" in item:
                    groups.append(normalize_points(item.get("points") or item.get("samples") or []))
                else:
                    groups.append(normalize_points(item.get("segment") or []))
            elif isinstance(item, (list, tuple)):
                groups.append(normalize_points(item))
            else:
                groups.append([])
        return groups
    return [normalize_points(raw)]


def _segment_dict(index, points):
    points, _ = _sort_points(points)
    start = points[0]["ts"] if points and points[0]["ts"] is not None else None
    end = points[-1]["ts"] if points and points[-1]["ts"] is not None else None
    return {
        "index": index,
        "points": points,
        "point_count": len(points),
        "start_ts": start,
        "end_ts": end,
        "duration_s": (end - start) if start is not None and end is not None else None,
        "distance_m": round(trail_distance_meters(points), 3),
    }


def _as_packets(raw):
    """把上报输入拆成 ``[{seq, points}]``，兼容整包与散点两种形态。"""
    if isinstance(raw, Mapping):
        raw = raw.get("packets", raw.get("items", []))
    if not isinstance(raw, (list, tuple)):
        return []
    packets = []
    for item in raw:
        if isinstance(item, Mapping) and ("points" in item or "samples" in item):
            seq = _pick(item, _SEQ_KEYS)
            seq_i = None
            if isinstance(seq, bool):
                seq_i = None
            elif isinstance(seq, (int, float)):
                seq_i = int(seq)
            elif isinstance(seq, str) and seq.strip().lstrip("-").isdigit():
                seq_i = int(seq)
            packets.append(
                {"seq": seq_i, "points": normalize_points(item.get("points") or item.get("samples") or [])}
            )
        else:
            point = normalize_point(item)
            if point is not None:
                packets.append({"seq": point["seq"], "points": [point]})
    return packets


def _packet_index(packet):
    """无序号的包按包内首个采样时间戳兜底，再按到达顺序。"""
    for point in packet.get("points") or []:
        if point.get("ts") is not None:
            return point["ts"]
    return float("inf")


# ---------------------------------------------------------------------------
# 1. 上报按序号重排
# ---------------------------------------------------------------------------


def trl_ordered_upload(packets, **kwargs):
    """按设备采样序号重排上报包，去重并报告缺号。

    以 ``seq`` 而不是到达顺序为准：网络抖动造成的乱序、重传造成的重复包
    都不会让回放折返。没有序号的包排在有序包之后，并给出告警。
    重复序号保留最先到达的那一份（同序号内容相同时等价）。

    返回 ``{"ok", "ordered", "packets", "duplicates", "missing", "stats"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(packets)
    if demo:
        packets = DEMO_PACKETS
    raw_packets = _as_packets(packets)

    indexed = []
    for arrival, packet in enumerate(raw_packets):
        indexed.append({**packet, "_arrival": arrival})

    sequenced = [p for p in indexed if p["seq"] is not None]
    unsequenced = [p for p in indexed if p["seq"] is None]

    sequenced.sort(key=lambda p: (p["seq"], p["_arrival"]))
    unsequenced.sort(key=lambda p: (_packet_index(p), p["_arrival"]))
    kept = []
    duplicates = []
    seen = {}
    for packet in sequenced:
        seq = packet["seq"]
        if seq in seen:
            duplicates.append(seq)
            continue
        seen[seq] = packet
        kept.append(packet)

    missing = []
    if kept:
        present = sorted(seen)
        for seq in range(present[0], present[-1] + 1):
            if seq not in seen:
                missing.append(seq)

    out_of_order = 0
    for prev, cur in zip(indexed, indexed[1:]):
        if prev["seq"] is not None and cur["seq"] is not None and cur["seq"] < prev["seq"]:
            out_of_order += 1

    ordered_packets = kept + unsequenced
    ordered_points = []
    for packet in ordered_packets:
        for point in packet["points"]:
            ordered_points.append(
                {
                    "lat": point["lat"],
                    "lon": point["lon"],
                    "ts": point["ts"],
                    "seq": packet["seq"],
                    "accuracy_m": point["accuracy_m"],
                    "paused": point["paused"],
                }
            )

    if not sequenced and unsequenced:
        method = "timestamp"
        # 回退到时间轴时，输出必须按时间戳排列，否则回放仍会折返。
        if all(point["ts"] is not None for p in unsequenced for point in p["points"]):
            ordered_packets = sorted(
                unsequenced,
                key=lambda p: (_packet_index(p), p["_arrival"]),
            )
            ordered_points = [
                {
                    "lat": point["lat"],
                    "lon": point["lon"],
                    "ts": point["ts"],
                    "seq": None,
                    "accuracy_m": point["accuracy_m"],
                    "paused": point["paused"],
                }
                for packet in ordered_packets
                for point in packet["points"]
            ]
            ordered_points.sort(key=lambda p: p["ts"])
    elif sequenced:
        method = "sequence"
    else:
        method = "empty"

    return {
        "ok": True,
        "demo": demo,
        "ordered": ordered_points,
        "packets": [
            {"seq": p["seq"], "point_count": len(p["points"]), "points": p["points"]}
            for p in ordered_packets
        ],
        "duplicates": sorted(set(duplicates)),
        "missing": missing,
        "stats": {
            "received": len(raw_packets),
            "unique": len(kept),
            "duplicate_packets": len(duplicates),
            "missing_count": len(missing),
            "out_of_order": out_of_order,
            "unsequenced": len(unsequenced),
            "ordered_points": len(ordered_points),
            "method": method,
        },
        "warnings": (
            ["missing_seq_range_%s_%s" % (missing[0], missing[-1])] if missing else []
        )
        + (["packets_without_seq"] if unsequenced else []),
    }


# ---------------------------------------------------------------------------
# 2. 暂停按分段断开
# ---------------------------------------------------------------------------


def trl_pause_segment(points, **kwargs):
    """在暂停标记或超长采样间隔处断开轨迹。

    段内才计算距离和连线；段与段之间绝不连直线，因此“暂停后继续”不会
    把距离凭空加长。返回 ``{"ok", "segments", "breaks", "distance_m",
    "naive_distance_m", "inflated_m"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(points)
    if demo:
        points = DEMO_POINTS
    if not isinstance(points, (list, tuple)):
        points = []
    ordered, had_ts = _sort_points(normalize_points(points))
    gap_limit = float(_opt(cfg, "pause_gap_s", _opt(cfg, "gap_s", DEFAULT_PAUSE_GAP_S)))

    segments = []
    breaks = []
    current = []
    for i, point in enumerate(ordered):
        if point.get("paused"):
            if current:
                current.append(point)
                segments.append(current)
                current = []
                breaks.append(
                    {
                        "after_index": i,
                        "reason": "paused",
                        "before_ts": point.get("ts"),
                        "after_ts": ordered[i + 1].get("ts") if i + 1 < len(ordered) else None,
                        "gap_s": None,
                    }
                )
            # 连续暂停标记不产生零长度段。
            continue
        if current and had_ts:
            prev = current[-1]
            if prev.get("ts") is not None and point.get("ts") is not None:
                gap = point["ts"] - prev["ts"]
                if gap > gap_limit:
                    segments.append(current)
                    current = [point]
                    breaks.append(
                        {
                            "after_index": i - 1,
                            "reason": "gap",
                            "before_ts": prev.get("ts"),
                            "after_ts": point.get("ts"),
                            "gap_s": round(gap, 3),
                        }
                    )
                    continue
        current.append(point)
    if current:
        segments.append(current)

    segment_views = []
    distance = 0.0
    for index, seg in enumerate(segments):
        seg_distance = trail_distance_meters(seg)
        distance += seg_distance
        segment_views.append(_segment_dict(index, seg))

    naive = trail_distance_meters(ordered) if ordered else 0.0
    return {
        "ok": True,
        "demo": demo,
        "segments": segment_views,
        "breaks": breaks,
        "segment_count": len(segment_views),
        "point_count": len(ordered),
        "distance_m": round(distance, 3),
        "naive_distance_m": round(naive, 3),
        "inflated_m": round(naive - distance, 3),
        "gap_limit_s": gap_limit,
        "warnings": [] if had_ts else ["missing_timestamps"],
    }


# -------------------------------------------------------------------
# 3. 抽稀按速度自适应
# -------------------------------------------------------------------


def _thin_one_segment(points, min_threshold, max_threshold, factor, turn_deg, time_window):
    """对单段做速度自适应抽稀，返回检测指标。

    阈值 = ``局部速度 × time_window × factor``，夹在 ``[min, max]``。等价于
    “距离阈值按速度缩放”：同一固定距离阈值在慢速步行时会丢掉大部分采样，
    这里慢速阈值随速度缩小，保留密度按时间而非固定距离恒定，转弯得以保留；
    快速时阈值增大，冗余采样被压缩。
    """
    if len(points) <= 2:
        return list(points), 0, 0, 0, []
    kept = [0]
    dropped = 0
    by_turn = 0
    thresholds = []
    for i in range(1, len(points) - 1):
        prev = points[i - 1]
        cur = points[i]
        nxt = points[i + 1]
        speed = point_speed(prev, cur)
        if speed is None:
            speed = cur.get("speed_mps")
        if speed is None:
            speed = prev.get("speed_mps")
        # 无速度信息时按位移估计（相当于 1 秒采样间隔）。
        if speed is None:
            speed = haversine_meters(prev["lat"], prev["lon"], cur["lat"], cur["lon"])
        threshold = speed * time_window * factor
        threshold = max(min_threshold, min(max_threshold, threshold))
        thresholds.append(threshold)

        anchor = points[kept[-1]]
        distance = haversine_meters(anchor["lat"], anchor["lon"], cur["lat"], cur["lon"])
        turn = _turn_degrees(prev, cur, nxt)
        boundary = bool(cur.get("paused") or prev.get("paused"))
        if distance >= threshold or turn >= turn_deg or boundary:
            kept.append(i)
            if turn >= turn_deg:
                by_turn += 1
        else:
            dropped += 1
    kept.append(len(points) - 1)
    out = [points[i] for i in kept]
    return out, dropped, by_turn, len(thresholds), thresholds


def _fixed_thinning_count(points, fixed_m):
    if len(points) <= 2:
        return len(points)
    kept = [points[0]]
    anchor = points[0]
    for point in points[1:-1]:
        if haversine_meters(anchor["lat"], anchor["lon"], point["lat"], point["lon"]) >= fixed_m:
            kept.append(point)
            anchor = point
    kept.append(points[-1])
    return len(kept)


def trl_slow_thinning(points, **kwargs):
    """按局部速度自适应抽稀。

    阈值取 ``局部速度 × time_window_s × speed_factor`` 并夹在 ``[min, max]``：
    保留密度按时间而非固定距离恒定。慢速步行时阈值只有几十厘米，固定距离
    阈值下会被丢掉的小转弯得以保留；跑步/骑行时阈值放大，冗余采样被压缩。
    转角超过 ``turn_deg`` 的关键点、暂停边界点强制保留。输入若带分段，则
    逐段抽稀，段首尾都保留。

    返回 ``{"ok", "points", "segments", "kept", "dropped", "ratio",
    "fixed_threshold_kept", "turn_kept", "thresholds"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(points)
    if demo:
        points = [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]
    groups = _as_segment_groups(points)
    min_threshold = float(_opt(cfg, "min_threshold_m", DEFAULT_MIN_THRESHOLD_M))
    max_threshold = float(_opt(cfg, "max_threshold_m", DEFAULT_MAX_THRESHOLD_M))
    factor = float(_opt(cfg, "speed_factor", DEFAULT_SPEED_FACTOR))
    time_window = float(_opt(cfg, "time_window_s", DEFAULT_TIME_WINDOW_S))
    turn_deg = float(_opt(cfg, "turn_deg", DEFAULT_TURN_DEG))
    if min_threshold > max_threshold:
        min_threshold, max_threshold = max_threshold, min_threshold
    fixed_m = float(_opt(cfg, "fixed_threshold_m", DEFAULT_FIXED_THRESHOLD_M))

    kept_points = []
    segment_views = []
    dropped_total = 0
    turn_total = 0
    threshold_samples = []
    fixed_kept_total = 0
    source_total = 0

    for index, group in enumerate(groups):
        ordered, had_ts = _sort_points(group)
        source_total += len(ordered)
        thinned, dropped, by_turn, _, thresholds = _thin_one_segment(
            ordered, min_threshold, max_threshold, factor, turn_deg, time_window
        )
        dropped_total += dropped
        turn_total += by_turn
        threshold_samples.extend(thresholds)
        fixed_kept_total += _fixed_thinning_count(ordered, fixed_m)
        kept_points.extend(thinned)
        if len(groups) > 1:
            segment_views.append({**_segment_dict(index, thinned), "source_points": len(ordered)})

    thresholds_sorted = sorted(threshold_samples)
    median_threshold = (
        round(thresholds_sorted[len(thresholds_sorted) // 2], 3) if thresholds_sorted else None
    )
    return {
        "ok": True,
        "demo": demo,
        "points": kept_points,
        "segments": segment_views,
        "kept": len(kept_points),
        "source_points": source_total,
        "dropped": dropped_total,
        "ratio": round(len(kept_points) / source_total, 4) if source_total else 0.0,
        "fixed_threshold_kept": fixed_kept_total,
        "turn_kept": turn_total,
        "thresholds": {
            "min_m": min_threshold,
            "max_m": max_threshold,
            "speed_factor": factor,
            "time_window_s": time_window,
            "fixed_m": fixed_m,
            "median_m": median_threshold,
        },
        "comparison": {
            "adaptive_kept": len(kept_points),
            "fixed_kept": fixed_kept_total,
            "adaptive_extra_detail": max(0, len(kept_points) - fixed_kept_total),
        },
        "warnings": [] if all(p.get("ts") is not None for p in kept_points) else ["missing_timestamps"],
    }


# -------------------------------------------------------------------
# 4. 缓存按分段压缩
# -------------------------------------------------------------------


def _point_line_distance(p, a, b):
    """点到线段 ab 的近似距离（米），用于 Douglas–Peucker。"""
    if a["lat"] == b["lat"] and a["lon"] == b["lon"]:
        return haversine_meters(a["lat"], a["lon"], p["lat"], p["lon"])
    # 在局部平面坐标里做投影，弧度足够小，误差远小于压缩容差。
    ax, ay = a["lon"], a["lat"]
    bx, by = b["lon"], b["lat"]
    px, py = p["lon"], p["lat"]
    dx, dy = bx - ax, by - ay
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    proj_lat = ay + t * dy
    proj_lon = ax + t * dx
    return haversine_meters(p["lat"], p["lon"], proj_lat, proj_lon)


def _douglas_peucker(points, tolerance_m, anchor):
    """保形压缩：递归保留偏离基线超过容差的点。

    ``anchor`` 为 ``{index}`` 的集合，暂停边界等必须保留的点作为分段锚点。
    """
    if len(points) <= 2:
        return list(points)
    keep = {0, len(points) - 1}
    stack = [(0, len(points) - 1)]
    while stack:
        start, end = stack.pop()
        if end - start <= 1:
            continue
        farthest = -1.0
        farthest_index = -1
        for i in range(start + 1, end):
            distance = _point_line_distance(points[i], points[start], points[end])
            if distance > farthest:
                farthest = distance
                farthest_index = i
            if i in anchor:
                pass
        if farthest > tolerance_m:
            keep.add(farthest_index)
            stack.extend([(start, farthest_index), (farthest_index, end)])
    for index in anchor:
        keep.add(index)
    return [points[i] for i in sorted(keep)]


def _compress_segment_points(points, turn_deg, tolerance_m=None):
    """段内压缩：Douglas–Peucker 保形，永不挖段内空洞。

    首尾、暂停边界与转弯关键点总是保留；其余点的取舍按“偏离直线不超过
    容差”。容差默认按转弯阈值换算，缺少显式容差时不至于把一段弧线压成
    一条直线。
    """
    if len(points) <= 2:
        return list(points)
    if tolerance_m is None:
        # 约 0.5 米/度：转弯阈值越大，允许的压缩误差越大。
        tolerance_m = max(0.5, min(25.0, turn_deg * 0.25))
    anchor = set()
    for i in range(1, len(points) - 1):
        if points[i].get("paused") or points[i - 1].get("paused"):
            anchor.add(i)
            continue
        turn = _turn_degrees(points[i - 1], points[i], points[i + 1])
        if turn >= turn_deg:
            anchor.add(i)
    return _douglas_peucker(points, tolerance_m, anchor)


def trl_cache_evict(cache, **kwargs):
    """离线缓存超限时按段压缩旧数据。

    容量以点数为单位。超限时从**最旧的段**开始压缩（保留段首尾与转弯
    关键点），压缩仍不够时整段淘汰并显式标记 ``dropped``。任何情况下都
    不会在段内部任意挖点或只留半段，因此回放不会出现“中间缺了一段”却
    没有任何标记。最新段最后才处理，且永不整段淘汰。

    返回 ``{"ok", "segments", "total_points_before", "total_points_after",
    "compressed_segments", "dropped_segments", "over_cap", "hole_free"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(cache)
    if demo:
        cache = DEMO_CACHE
    cap = _to_float(_opt(cfg, "cap", _opt(cfg, "capacity", DEFAULT_CACHE_CAP)))
    cap = int(cap) if cap is not None and cap > 0 else DEFAULT_CACHE_CAP
    turn_deg = _to_float(_opt(cfg, "turn_deg", DEFAULT_TURN_DEG))
    turn_deg = DEFAULT_TURN_DEG if turn_deg is None else turn_deg

    if isinstance(cache, Mapping):
        cap_raw = _to_float(cache.get("cap", cache.get("capacity")))
        if cap_raw is not None and cap_raw > 0:
            cap = int(cap_raw)
        segments_raw = cache.get("segments", cache.get("items", []))
    else:
        segments_raw = cache
    if not isinstance(segments_raw, (list, tuple)):
        segments_raw = []

    segments = []
    for index, item in enumerate(segments_raw):
        if isinstance(item, Mapping) and ("points" in item or "samples" in item):
            seg_id = item.get("id", index)
            points = normalize_points(item.get("points") or item.get("samples") or [])
        else:
            seg_id = index
            points = normalize_points(item)
        ordered, _ = _sort_points(points)
        segments.append(
            {
                "id": seg_id,
                "points": ordered,
                "compressed": False,
                "dropped": False,
                "is_newest": index == len(segments_raw) - 1,
            }
        )

    total_before = sum(len(s["points"]) for s in segments)
    total = total_before
    compressed_count = 0
    dropped_count = 0
    over_cap = False

    def compressible(index):
        seg = segments[index]
        compressed = _compress_segment_points(seg["points"], turn_deg)
        return len(compressed) < len(seg["points"]), compressed

    while total > cap:
        target = None
        # 优先压缩最旧的、可压缩且未被淘汰的段。
        for index in range(len(segments)):
            seg = segments[index]
            if seg["dropped"] or seg["compressed"]:
                continue
            can_compress, compressed = compressible(index)
            if can_compress:
                target = (index, compressed)
                break
        if target is not None:
            index, compressed = target
            total -= len(segments[index]["points"]) - len(compressed)
            segments[index]["points"] = compressed
            segments[index]["compressed"] = True
            compressed_count += 1
            continue

        # 没有可压缩的段：整段淘汰最旧的非最新段。
        victim = None
        for index in range(len(segments)):
            seg = segments[index]
            if seg["dropped"]:
                continue
            if seg["is_newest"] and len(segments) > 1:
                continue
            victim = index
            break
        if victim is None:
            # 只剩最新段（或缓存为空），仍超限：把它压到首尾，不再挖点。
            newest = segments[-1] if segments else None
            if (
                newest is not None
                and len(newest["points"]) > 2
                and not newest["compressed"]
            ):
                compressed = _compress_segment_points(newest["points"], turn_deg)
                total -= len(newest["points"]) - len(compressed)
                newest["points"] = compressed
                newest["compressed"] = True
                compressed_count += 1
                continue
            over_cap = True
            break
        total -= len(segments[victim]["points"])
        segments[victim]["points"] = []
        segments[victim]["dropped"] = True
        dropped_count += 1

    total_after = sum(len(s["points"]) for s in segments)
    views = []
    for seg in segments:
        view = {
            "id": seg["id"],
            "points": seg["points"],
            "point_count": len(seg["points"]),
            "compressed": seg["compressed"],
            "dropped": seg["dropped"],
        }
        if seg["dropped"]:
            view["status"] = "dropped"
            view["note"] = "整段淘汰，回放应显示明确缺口"
        elif seg["compressed"]:
            view["status"] = "compressed"
            view["note"] = "段内压缩，首尾与转弯点保留"
        else:
            view["status"] = "intact"
        views.append(view)

    return {
        "ok": True,
        "demo": demo,
        "segments": views,
        "cap": cap,
        "total_points_before": total_before,
        "total_points_after": total_after,
        "compressed_segments": compressed_count,
        "dropped_segments": dropped_count,
        "over_cap": over_cap,
        "hole_free": True,
    }


# -------------------------------------------------------------------
# 5. 插值按时间戳
# -------------------------------------------------------------------


def _segment_times(points):
    """返回段的起止时间；缺时间戳时按固定 1 秒合成。"""
    if points and all(p.get("ts") is not None for p in points):
        return points[0]["ts"], points[-1]["ts"], True
    start = 0.0
    end = float(len(points) - 1)
    for i, point in enumerate(points):
        point["ts"] = float(i)
    return start, end, False


def _frame_at(points, ts):
    """在段内按时间戳插值；时间落在段外时返回段端点。"""
    if not points:
        return None
    if ts <= points[0]["ts"]:
        return points[0]
    if ts >= points[-1]["ts"]:
        return points[-1]
    times = [p["ts"] for p in points]
    pos = bisect_right(times, ts) - 1
    pos = max(0, min(pos, len(points) - 2))
    return interpolate_point(points[pos], points[pos + 1], ts)


def _merge_holds(frames, boundaries=None):
    """合并连续的 holding 帧为停顿区间。

    ``boundaries`` 为 ``[(from_segment, 前一段结束时刻, 后一段开始时刻)]``。
    传入时按段索引把停顿区间对齐到真实段边界——帧是离散采样，首末帧可能
    各自错开一个步长，不能直接拿帧时刻当停顿时长。
    """
    holds = []
    open_hold = None
    for frame in frames:
        if frame.get("holding"):
            if open_hold is None:
                open_hold = {
                    "start_ts": frame["ts"],
                    "end_ts": frame["ts"],
                    "lat": frame["lat"],
                    "lon": frame["lon"],
                    "from_segment": frame.get("segment"),
                }
            else:
                open_hold["end_ts"] = frame["ts"]
        elif open_hold is not None:
            holds.append(open_hold)
            open_hold = None
    if open_hold is not None:
        holds.append(open_hold)

    if boundaries:
        by_segment = {index: (start_ts, end_ts) for index, start_ts, end_ts in boundaries}
        for hold in holds:
            pair = by_segment.get(hold.get("from_segment"))
            if pair is not None:
                hold["start_ts"] = pair[0]
                hold["end_ts"] = pair[1]

    for hold in holds:
        hold["duration_s"] = round(hold["end_ts"] - hold["start_ts"], 3)
    return holds
        # 更新经纬度仍取保持帧，不动。

    for hold in holds:
        hold["duration_s"] = round(hold["end_ts"] - hold["start_ts"], 3)
    return holds


def trl_replay_interp(trail, **kwargs):
    """按真实时间戳生成回放帧。

    帧时间轴来自采样时间戳，而不是固定倍速的点数：段内相邻采样点之间
    按时间戳线性插值；段与段之间的停顿（暂停、超长间隔）按时间戳生成
    **原地保持帧**，位置停在暂停最后一点，直到下一段开始。因此长时间停顿
    不会被跳过，十秒的停顿就回放十秒。

    返回 ``{"ok", "frames", "holds", "duration_s", "frame_step_s",
    "segment_count"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(trail)
    if demo:
        trail = [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]
    groups = _as_segment_groups(trail)
    step = max(0.001, float(_opt(cfg, "step_s", DEFAULT_REPLAY_STEP_S)))
    max_frames = int(_opt(cfg, "max_frames", DEFAULT_MAX_FRAMES))
    if len(groups) == 1:
        # 单段输入也尊重暂停标记/长间隔：先切段，再由停顿生成保持帧。
        split = trl_pause_segment(
            groups[0],
            pause_gap_s=_opt(cfg, "pause_gap_s", _opt(cfg, "gap_s", DEFAULT_PAUSE_GAP_S)),
        )
        if split["segment_count"] > 1:
            groups = [seg["points"] for seg in split["segments"]]

    prepared = []
    synthetic = False
    for index, group in enumerate(groups):
        ordered, _ = _sort_points(group)
        if not ordered:
            continue
        start, end, has_ts = _segment_times(ordered)
        if not has_ts:
            synthetic = True
        prepared.append({"index": index, "points": ordered, "start": start, "end": end})
    if not prepared:
        return {
            "ok": True,
            "demo": demo,
            "frames": [],
            "holds": [],
            "duration_s": 0.0,
            "frame_step_s": step,
            "segment_count": 0,
            "warnings": ["no_points"],
        }

    timeline_start = prepared[0]["start"]
    timeline_end = max(seg["end"] for seg in prepared)
    duration = max(0.0, timeline_end - timeline_start)
    boundaries = [
        (prepared[i]["index"], prepared[i]["end"], prepared[i + 1]["start"])
        for i in range(len(prepared) - 1)
    ]
    if max_frames > 0 and duration / step + 1 > max_frames:
        step = duration / max(1, max_frames - 1)
    if demo:
        # 演示固定 2 秒一帧：既完整覆盖 10 分钟停顿，帧数又足够小。
        step = 2.0

    # 帧时间轴：以 timeline_start 为起点的均匀网格，并强制包含每个段的
    # 首尾时刻，让段边界与停顿区间精确落帧。
    frame_times = set()
    cursor = timeline_start
    while cursor <= timeline_end + 1e-9:
        frame_times.add(round(cursor, 3))
        cursor += step
    for seg in prepared:
        frame_times.add(round(seg["start"], 3))
        frame_times.add(round(seg["end"], 3))
    frame_times.add(round(timeline_end, 3))
    frame_times = sorted(frame_times)
    if max_frames > 0 and len(frame_times) > max_frames:
        # 帧数超限时退回均匀网格，仍包含段边界。
        frame_times = sorted(
            set(
                [round(timeline_start, 3), round(timeline_end, 3)]
                + [round(seg["start"], 3) for seg in prepared]
                + [round(seg["end"], 3) for seg in prepared]
            )
        )

    frames = []
    for ts_key in frame_times:
        segment = None
        holding = False
        point = None
        for seg in prepared:
            if seg["start"] <= ts_key <= seg["end"]:
                segment = seg["index"]
                point = _frame_at(seg["points"], ts_key)
                break
        if point is None:
            # 停顿区间：保持前一段的最后一点，直到下一段开始，绝不跨段插值。
            previous = None
            for seg in prepared:
                if seg["end"] < ts_key:
                    previous = seg
            if previous is not None:
                point = previous["points"][-1]
                holding = True
                segment = previous["index"]
            else:
                nxt = next(seg for seg in prepared if seg["start"] >= ts_key)
                point = nxt["points"][0]
                segment = nxt["index"]
        frame = {
            "ts": ts_key,
            "lat": round(point["lat"], 6),
            "lon": round(point["lon"], 6),
            "segment": segment,
            "holding": holding,
        }
        if point.get("speed_mps") is not None:
            frame["speed_mps"] = round(point["speed_mps"], 3)
        frames.append(frame)

    holds = _merge_holds(frames, boundaries)
    return {
        "ok": True,
        "demo": demo,
        "frames": frames,
        "holds": holds,
        "duration_s": round(duration, 3),
        "frame_step_s": round(step, 6),
        "frame_count": len(frames),
        "segment_count": len(prepared),
        "warnings": (["synthetic_timestamps"] if synthetic else []),
    }


# -------------------------------------------------------------------
# 6. 定位按精度门限
# -------------------------------------------------------------------


def trl_accuracy_gate(points, **kwargs):
    """剔除低精度与瞬移定位点。

    ``accuracy_m`` 超过门限的点直接丢弃；与上一个保留点的隐含速度超过
    ``max_speed_mps`` 的点视为瞬移丢弃。门限针对每个点独立判断，保留点
    序列仍按时间戳排序。

    返回 ``{"ok", "points", "dropped", "kept", "kept_ratio", "gate"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(points)
    if demo:
        points = _demo_gate_points()
    if isinstance(points, Mapping):
        points = points.get("points", points.get("samples", []))
    ordered, had_ts = _sort_points(normalize_points(points))
    max_accuracy = float(_opt(cfg, "max_accuracy_m", DEFAULT_ACCURACY_M))
    max_speed = float(_opt(cfg, "max_speed_mps", DEFAULT_MAX_SPEED_MPS))

    kept = []
    dropped = []
    last_kept = None
    for index, point in enumerate(ordered):
        accuracy = point.get("accuracy_m")
        if accuracy is not None and accuracy > max_accuracy:
            dropped.append(
                {
                    "index": index,
                    "reason": "low_accuracy",
                    "value": accuracy,
                    "ts": point.get("ts"),
                }
            )
            continue
        speed = point_speed(last_kept, point) if last_kept is not None else None
        if speed is not None and speed > max_speed:
            dropped.append(
                {
                    "index": index,
                    "reason": "teleport",
                    "value": round(speed, 3),
                    "ts": point.get("ts"),
                }
            )
            continue
        kept.append(point)
        last_kept = point

    return {
        "ok": True,
        "demo": demo,
        "points": kept,
        "dropped": dropped,
        "kept": len(kept),
        "source_points": len(ordered),
        "kept_ratio": round(len(kept) / len(ordered), 4) if ordered else 0.0,
        "gate": {
            "max_accuracy_m": max_accuracy,
            "max_speed_mps": max_speed,
            "low_accuracy": sum(1 for d in dropped if d["reason"] == "low_accuracy"),
            "teleport": sum(1 for d in dropped if d["reason"] == "teleport"),
        },
        "warnings": [] if had_ts else ["missing_timestamps"],
    }


def _demo_gate_points():
    """在演示轨迹里注入一个低精度点和一个瞬移点。"""
    points = [dict(p) for p in DEMO_FIRST_SEGMENT]
    points[5]["accuracy_m"] = 300.0
    teleport = dict(points[8])
    teleport["lat"] = round(points[8]["lat"] + 0.01, 6)  # 约 1.1 km / 2 s
    points[8] = teleport
    return points


# -------------------------------------------------------------------
# 生命周期入口
# -------------------------------------------------------------------


def _read_file(path):
    """读取 JSON / CSV 轨迹文件，失败返回 None。"""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return None
    try:
        return json.loads(text)
    except (ValueError, TypeError):
        pass
    try:
        rows = list(csv.DictReader(text.splitlines()))
    except (csv.Error, TypeError):
        return None
    return rows if rows else None


def _as_points_payload(source):
    """从任意来源解析出若干段点列表。

    ``packets`` 输入会先按序号重排，再作为一整段返回（暂停切段由调用方处理）。
    """
    if isinstance(source, str):
        source = _read_file(source)
    if source is None:
        return []
    if isinstance(source, Mapping):
        if "packets" in source or source.get("type") == "packets":
            upload = trl_ordered_upload(source)
            return [upload["ordered"]] if upload["ordered"] else []
        if "segments" in source:
            return _as_segment_groups(source)
        if "points" in source or "samples" in source:
            return [normalize_points(source.get("points") or source.get("samples") or [])]
        if "lat" in source or "latitude" in source:
            point = normalize_point(source)
            return [[point]] if point else []
        return []
    if isinstance(source, (list, tuple)):
        return _as_segment_groups(source)
    return []


def load_trailreplay(source, *args, **kwargs):
    """加载轨迹并归一化。

    支持 JSON/CSV 文件路径、JSON 字符串、点列表、段列表与 ``{"points"|
    "segments"|"packets": ...}`` 字典。坏数据被跳过而不是抛异常。
    返回 ``{"ok", "segments", "points", "source_type", "warnings"}``。
    """
    demo = _is_demo(source)
    if demo:
        source = {"segments": [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]}

    warnings = []
    source_type = "unknown"
    packets = None
    if isinstance(source, str):
        if source.lstrip().startswith(("[", "{")):
            try:
                source = json.loads(source)
                source_type = "json_string"
            except (ValueError, TypeError):
                warnings.append("invalid_json_string")
                source = None
        else:
            loaded = _read_file(source)
            source_type = "file"
            if loaded is None:
                warnings.append("unreadable_file")
            source = loaded

    if isinstance(source, Mapping) and ("packets" in source or source.get("type") == "packets"):
        packets = _as_packets(source)
    elif isinstance(source, (list, tuple)) and any(
        isinstance(item, Mapping) and "seq" in item and "points" in item for item in source
    ):
        packets = _as_packets(source)

    if packets is not None:
        upload = trl_ordered_upload(packets)
        groups = [upload["ordered"]]
        source_type = source_type if source_type != "unknown" else "packets"
        warnings.extend(upload["warnings"])
    else:
        groups = _as_points_payload(source)
        if source_type == "unknown":
            if isinstance(source, Mapping):
                source_type = "segments" if "segments" in source else "points"
            elif isinstance(source, (list, tuple)):
                source_type = "list"
            else:
                source_type = "invalid"

    points = [point for group in groups for point in group]
    if not groups:
        warnings.append("no_points")
    segment_views = [_segment_dict(i, group) for i, group in enumerate(groups) if group]
    return {
        "ok": True,
        "demo": demo,
        "segments": segment_views,
        "points": points,
        "point_count": len(points),
        "segment_count": len(segment_views),
        "source_type": source_type,
        "warnings": warnings,
    }


def _build_from_segments(groups, cfg):
    """对已分好组的点执行 精度门限 → 暂停分段 → 汇总。"""
    gated_groups = []
    dropped = []
    for index, group in enumerate(groups):
        gate = trl_accuracy_gate(group, config=cfg.get("gate", cfg))
        gated_groups.append(gate["points"])
        for item in gate["dropped"]:
            dropped.append({"segment": index, **item})

    segments = []
    for group in gated_groups:
        if not group:
            continue
        split = trl_pause_segment(
            group,
            pause_gap_s=_opt(cfg, "pause_gap_s", _opt(cfg, "gap_s", DEFAULT_PAUSE_GAP_S)),
        )
        segments.extend(split["segments"])

    distance = sum(seg["distance_m"] for seg in segments)
    start_ts = segments[0]["start_ts"] if segments else None
    end_ts = max((s["end_ts"] for s in segments if s["end_ts"] is not None), default=None)
    return {
        "segments": segments,
        "dropped": dropped,
        "distance_m": round(distance, 3),
        "segment_count": len(segments),
        "point_count": len([p for group in gated_groups for p in group]),
        "duration_s": round(end_ts - start_ts, 3)
        if start_ts is not None and end_ts is not None
        else None,
    }


def build_trailreplay(source, **kwargs):
    """构建完整回放模型。

    若输入是上报包，先按序号重排；随后做精度门限过滤、暂停/长间隔分段、
    汇总距离。可选 ``thin=True`` 时对每段做速度自适应抽稀。

    返回 ``{"ok", "standard", "requirement_ids", "segments", "distance_m",
    "point_count", "upload", "gate_dropped", "hash"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(source)
    upload = None
    if demo:
        source = {"packets": DEMO_PACKETS}
    if isinstance(source, Mapping) and ("packets" in source or source.get("type") == "packets"):
        upload = trl_ordered_upload(source)
        source = {"segments": [upload["ordered"]]}

    groups = _as_points_payload(source)
    built = _build_from_segments(groups, cfg)

    if _to_bool(_opt(cfg, "thin", False)):
        thinned_segments = []
        for seg in built["segments"]:
            result = trl_slow_thinning(seg["points"], config=cfg)
            thinned_segments.append(_segment_dict(seg["index"], result["points"]))
        built["segments"] = thinned_segments
        built["distance_m"] = round(
            sum(seg["distance_m"] for seg in thinned_segments), 3
        )

    payload = {
        "segments": built["segments"],
        "distance_m": built["distance_m"],
        "point_count": built["point_count"],
    }
    return {
        "ok": True,
        "demo": demo,
        "standard": "trail-record-replay/v1",
        "requirement_ids": list(REQUIREMENT_IDS),
        "requirement_names": dict(REQUIREMENT_NAMES),
        "segments": built["segments"],
        "distance_m": built["distance_m"],
        "point_count": built["point_count"],
        "segment_count": built["segment_count"],
        "duration_s": built["duration_s"],
        "upload": upload,
        "gate_dropped": built["dropped"],
        "hash": canonical_hash(payload),
        "warnings": [] if built["point_count"] else ["no_points"],
    }


def render_trailreplay(view, *args, **kwargs):
    """把回放模型渲染为多行文本（确定性，可用于日志/调试面板）。

    也接受 ``trl_replay_interp`` 的帧结果，返回时间轴摘要。
    """
    demo = _is_demo(view)
    if demo:
        view = build_trailreplay(None)
    if not isinstance(view, Mapping):
        return "轨迹：无数据"

    if "frames" in view and isinstance(view.get("frames"), (list, tuple)):
        frames = [f for f in view.get("frames") if isinstance(f, Mapping)]
        lines = [
            "回放帧数: %d  时长: %.1f 秒  步长: %.3f 秒"
            % (
                len(frames),
                _to_float(view.get("duration_s")) or 0.0,
                _to_float(view.get("frame_step_s")) or 0.0,
            )
        ]
        holds = [h for h in (view.get("holds") or []) if isinstance(h, Mapping)]
        for hold in holds:
            lines.append(
                "停顿保持: 段 %s  %.1f 秒  (%.6f, %.6f)"
                % (
                    hold.get("from_segment"),
                    hold.get("duration_s", 0.0),
                    hold.get("lat", 0.0),
                    hold.get("lon", 0.0),
                )
            )
        if frames:
            lines.append(
                "首帧 %.3f -> 末帧 %.3f" % (frames[0]["ts"], frames[-1]["ts"])
            )
        return "\n".join(lines)

    segments = view.get("segments") or []
    if not isinstance(segments, (list, tuple)):
        segments = []
    segments = [seg for seg in segments if isinstance(seg, Mapping)]
    header = "分段: %d  距离: %.1f 米  点数: %d" % (
        view.get("segment_count", len(segments)),
        _to_float(view.get("distance_m")) or 0.0,
        view.get("point_count", 0) if isinstance(view.get("point_count"), int) else 0,
    )
    lines = [header]
    for seg in segments:
        lines.append(
            "  段 %s: %d 点, %.1f 米, %.1f -> %.1f 秒"
            % (
                seg.get("index"),
                seg.get("point_count")
                if isinstance(seg.get("point_count"), int)
                else (len(seg.get("points")) if isinstance(seg.get("points"), (list, tuple)) else 0),
                _to_float(seg.get("distance_m")) or 0.0,
                _to_float(seg.get("start_ts")) or 0.0,
                _to_float(seg.get("end_ts")) or 0.0,
            )
        )
    upload = view.get("upload")
    if isinstance(upload, Mapping):
        stats = upload.get("stats", {})
        lines.append(
            "上报: %d 包, 重传 %d, 缺号 %d"
            % (
                stats.get("received", 0),
                stats.get("duplicate_packets", 0),
                stats.get("missing_count", 0),
            )
        )
    return "\n".join(lines)


def validate_trailreplay(records, *args, **kwargs):
    """校验轨迹数据，返回错误信息列表（空列表表示全部合法）。"""
    demo = _is_demo(records)
    if demo:
        records = DEMO_POINTS
    points = None
    if isinstance(records, Mapping):
        if "segments" in records:
            points = [
                p
                for group in _as_segment_groups(records)
                for p in group
            ]
        else:
            points = normalize_points(records.get("points") or records.get("samples") or [])
    else:
        points = normalize_points(records)
    if not isinstance(records, (list, tuple, Mapping)):
        return ["records_not_a_list"]
    errors = []
    for i, point in enumerate(points):
        if point.get("ts") is None:
            errors.append(f"point_{i}:missing_timestamp")
        if point.get("accuracy_m") is not None and point["accuracy_m"] <= 0:
            errors.append(f"point_{i}:non_positive_accuracy")
    if points:
        stamps = [p["ts"] for p in points if p.get("ts") is not None]
        if stamps and (max(stamps) - min(stamps)) <= 0:
            errors.append("trail:zero_duration")
    return errors


def metrics_trailreplay(result, *args, **kwargs):
    """统计回放模型指标。"""
    demo = _is_demo(result)
    if demo:
        result = build_trailreplay(None)
    if not isinstance(result, Mapping):
        return {
            "segments": 0,
            "points": 0,
            "distance_m": 0.0,
            "pause_count": 0,
            "duration_s": 0.0,
            "avg_segment_distance_m": 0.0,
        }
    segments = result.get("segments") or []
    if not isinstance(segments, (list, tuple)):
        segments = []
    segments = [seg for seg in segments if isinstance(seg, Mapping)]
    if "frames" in result:
        segments = []
    # 总时长以模型给出的跨段时长（含停顿）为准；没有时再退化为段时长之和。
    duration = _to_float(result.get("duration_s"))
    if duration is None:
        duration = 0.0
        for seg in segments:
            seg_duration = _to_float(seg.get("duration_s"))
            if seg_duration:
                duration += seg_duration
    longest = 0.0
    for seg in segments:
        longest = max(longest, _to_float(seg.get("distance_m")) or 0.0)
    frame_points = len(result["frames"]) if isinstance(result.get("frames"), (list, tuple)) else 0
    total_points = result.get("point_count")
    if isinstance(total_points, int):
        pass
    elif segments:
        total_points = sum(
            s.get("point_count", 0) if isinstance(s.get("point_count"), int) else 0
            for s in segments
        )
    else:
        total_points = frame_points
    return {
        "segments": len(segments),
        "points": total_points,
        "distance_m": _to_float(result.get("distance_m")) or 0.0,
        "pause_count": max(0, len(segments) - 1),
        "duration_s": round(duration, 3),
        "avg_segment_distance_m": round(
            sum(_to_float(s.get("distance_m")) or 0.0 for s in segments) / len(segments), 3
        )
        if segments
        else 0.0,
        "longest_segment_m": round(longest, 3),
    }


_DEMO_EVENTS = (
    {"type": "upload", "seq": 2, "points": [DEMO_POINTS[2]]},
    {"type": "upload", "seq": 0, "points": [DEMO_POINTS[0]]},
    {"type": "upload", "seq": 1, "points": [DEMO_POINTS[1]]},
    {"type": "pause"},
    {"type": "resume"},
    {"type": "upload", "seq": 3, "points": [DEMO_POINTS[3]]},
)


def audit_trailreplay(events, *args, **kwargs):
    """审计上报/暂停/恢复事件流，返回每个事件的处理结论列表。"""
    demo = _is_demo(events)
    if demo:
        events = list(_DEMO_EVENTS)
    if not isinstance(events, (list, tuple)):
        return []
    entries = []
    last_seq = None
    paused = False
    for index, event in enumerate(events):
        if not isinstance(event, Mapping):
            entries.append({"index": index, "event": None, "decision": "rejected"})
            continue
        kind = event.get("type")
        seq = event.get("seq")
        if kind == "upload":
            if isinstance(seq, bool) or not isinstance(seq, (int, float)):
                entries.append(
                    {"index": index, "event": kind, "decision": "queued_unsequenced"}
                )
            elif last_seq is not None and seq <= last_seq:
                decision = "duplicate" if seq == last_seq else "reordered"
                entries.append(
                    {"index": index, "event": kind, "seq": int(seq), "decision": decision}
                )
            else:
                entries.append(
                    {"index": index, "event": kind, "seq": int(seq), "decision": "accepted"}
                )
            if isinstance(seq, (int, float)) and not isinstance(seq, bool):
                last_seq = max(last_seq or int(seq), int(seq))
        elif kind == "pause":
            paused = True
            entries.append({"index": index, "event": kind, "decision": "segment_break"})
        elif kind == "resume":
            paused = False
            entries.append({"index": index, "event": kind, "decision": "new_segment"})
        else:
            entries.append({"index": index, "event": kind, "decision": "ignored"})
    return entries


def fallback_trailreplay(context, *args, **kwargs):
    """实时数据不可用时的兜底：优先使用缓存段并明确标记 stale。

    返回 ``{"ok", "state", "segments", "distance_m", "stale"}``。没有任何
    可用数据时状态为 ``failed``，不伪造轨迹。
    """
    demo = _is_demo(context)
    if demo:
        context = {"segments": [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT], "live": False}
    if not isinstance(context, Mapping):
        context = {}
    live = context.get("live") or context.get("primary") or context.get("points")
    if live:
        groups = _as_points_payload(live)
        built = _build_from_segments(groups, {})
        return {
            "ok": True,
            "state": "live",
            "stale": False,
            "segments": built["segments"],
            "distance_m": built["distance_m"],
            "warning": None,
        }
    cached = context.get("cache") or context.get("segments")
    if cached:
        groups = _as_points_payload(cached)
        built = _build_from_segments(groups, {})
        return {
            "ok": True,
            "state": "stale",
            "stale": True,
            "segments": built["segments"],
            "distance_m": built["distance_m"],
            "warning": "live_unavailable_using_cache",
        }
    return {
        "ok": False,
        "state": "failed",
        "stale": False,
        "segments": [],
        "distance_m": 0.0,
        "warning": "no_live_or_cache_data",
    }


def determinism_trailreplay(source, *args, **kwargs):
    """确定性校验：同一输入构建两次，结果必须完全一致。"""
    demo = _is_demo(source)
    if demo:
        source = {"segments": [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]}
    first = build_trailreplay(source)
    second = build_trailreplay(source)
    hashes = [canonical_hash(first), canonical_hash(second)]
    return {
        "ok": True,
        "demo": demo,
        "deterministic": hashes[0] == hashes[1],
        "hash": hashes[0],
        "runs": 2,
    }


def _events_to_groups(events):
    """把 ``upload/pause/resume`` 事件流折叠成段列表。"""
    groups = []
    current = []
    for event in events:
        if not isinstance(event, Mapping):
            continue
        kind = event.get("type")
        if kind == "upload":
            points = event.get("points") or event.get("samples") or []
            for point in normalize_points(points):
                if point.get("seq") is None and isinstance(event.get("seq"), (int, float)):
                    point["seq"] = int(event["seq"])
                current.append(point)
        elif kind == "pause":
            if current:
                groups.append(current)
                current = []
        elif kind == "resume":
            continue
        elif kind == "load":
            current.extend(normalize_points(event.get("points") or []))
    if current:
        groups.append(current)
    return groups


def replay_trailreplay(trail, **kwargs):
    """按真实节奏回放。

    输入可以是轨迹点/段，也可以是 ``upload``/``pause``/``resume`` 事件流。
    回放帧严格由时间戳驱动：停顿区间生成保持帧，不跳帧；输出同时给出
    各停顿的时长，便于界面展示“在这里停了多少分钟”。

    返回 ``{"ok", "frames", "holds", "duration_s", "segments",
    "event_count"}``。
    """
    cfg = _cfg(kwargs)
    demo = _is_demo(trail)
    if demo:
        trail = {"segments": [DEMO_FIRST_SEGMENT, DEMO_SECOND_SEGMENT]}

    event_count = 0
    groups = None
    if isinstance(trail, (list, tuple)) and any(
        isinstance(item, Mapping) and "type" in item for item in trail
    ):
        event_count = len(trail)
        groups = _events_to_groups(trail)
    else:
        groups = _as_points_payload(trail)

    if not groups:
        return {
            "ok": True,
            "demo": demo,
            "frames": [],
            "holds": [],
            "duration_s": 0.0,
            "segments": 0,
            "event_count": event_count,
            "warnings": ["no_points"],
        }

    ordered_groups = []
    for group in groups:
        if not group:
            continue
        ordered, _ = _sort_points(group)
        ordered_groups.append(
            trl_accuracy_gate(ordered, config=cfg.get("gate", cfg))["points"]
        )
    ordered_groups = [g for g in ordered_groups if g]

    interp = trl_replay_interp(ordered_groups, config=cfg)
    built = build_trailreplay({"segments": ordered_groups})
    return {
        "ok": True,
        "demo": demo,
        "standard": "trail-record-replay/v1",
        "frames": interp["frames"],
        "holds": interp["holds"],
        "duration_s": interp["duration_s"],
        "frame_step_s": interp["frame_step_s"],
        "segments": built["segment_count"],
        "segment_views": built["segments"],
        "distance_m": built["distance_m"],
        "event_count": event_count,
        "hash": canonical_hash(
            {
                "frames": interp["frames"],
                "holds": interp["holds"],
                "distance_m": built["distance_m"],
            }
        ),
        "warnings": interp.get("warnings", []),
    }

