# pairwise-trail-record-replay

## 领域

应用开发

## 主题

运动轨迹记录与回放

## 说明

上报按序号重排、暂停按分段断开、回放按真实节奏。

## 目录

- `mobile/__init__.py`
- `mobile/trailreplay.py`：15 个待实现函数，当前全部抛出 `NotImplementedError`
- `tests/test_trailreplay.py`：15 个参数化用例
- `conftest.py`：把仓库根目录加入 `sys.path`

## 运行

```bash
python -m pytest -q
```

初始状态：15 个用例全部失败。
