# 跑步伴随飞行机器人仿真原型（Running-Companion Blimp）

这是一个面向户外慢跑（`2.5–3.0 m/s`）免低头配速展示的轻型充氦飞艇仿真与结构设计草稿。核心想解决的问题是：用轻柔、低噪的充氦气囊替代噪音和风险较大的四旋翼，在保持安全伴飞距离的前提下，让跑者不用低头看手表就能在前方视野里读到配速信息。

![追跑对比动图](docs/running_follower_demo.gif)

![动力学与距离跟踪对比曲线](docs/running_benchmark.png)

## 为什么普通室内飞艇跑着追不上？

1. **球形气囊阻力偏大**：常见室内飞艇迎风阻力高（模型里 `drag_xy = 0.36`），推力只有约 `0.56 N` 时极速卡在 `~1.55 m/s`。
2. **底部悬吊电机一加速就抬头**：推进器装在浮心下方 `22 cm` 处，一旦加大油门，俯仰力矩会把机身压出 `10°` 以上的抬头角，前向相机朝天就容易丢目标。

## 这里尝试的物理与控制改动

* **流线型气囊 + 共线矢量倾转推进（`sim/runner_dynamics.py`）**  
  把气囊改成 `80 cm` 水滴/鱼雷流线造型降低阻力（`drag_xy = 0.17`），再用碳纤维侧臂把两颗矢量无刷涵道抬到接近浮心高度（垂直力臂 `l_t` 从 `22 cm` 缩到 `3 cm`），从而在 `2.8 m/s` 弯道加速时把抬头角压在 `3°` 以内。整机按 `420 g` 估算，其中约 `76%`（`320 g`）靠氦气浮起，剩余约 `100 g` 由矢量涵道微倾角托举。
* **$\alpha$-$\beta$ 速度估计 + 阻力前馈 + 急停刹车（`tracker/predictive_servo.py`）**  
  仅靠目标框大小做比例控制，人在加速跑步时会明显落后，人急停时又容易撞上。这里通过目标框尺度估算相对接近速度，结合非线性阻力前馈保持约 `1.80 m` 伴飞距离；当预测距离小于 `1.10 m` 时触发 `SAFETY_BRAKE` 主动反推刹车（`2.8 m/s` 跑者急停测试中最低间距保持在 `0.97 m`），并配合针对 `1.10 Hz` 固有频率的 ZV 脉冲整形抑制晃动。
* **3D 零件拆解与实时交互演示（[docs/interactive_runner.html](docs/interactive_runner.html)）**  
  用 WebGL 写了一个离线可打开的三维零部件拆解页面（共 12 组部件、合计 `420 g`）和 `2.8 m/s` 追跑小仿真，方便直观检查气囊、共线侧臂、矢量涵道、电调与电池的位置和重量分配。

## 目录与本地运行

* `sim/runner_dynamics.py`：常规漫步飞艇与流线矢量混动飞艇的 6-DOF 动力学模型
* `tracker/predictive_servo.py`：$\alpha$-$\beta$ 速度预测、阻力前馈、自适应 ZV 整形与急停保护
* `sim/generate_running_gif.py`：生成 `2.8 m/s` S 型弯道追跑对比动图与三联曲线图
* `tests/test_running_follower.py`：闭环追跑与急停防撞回归测试
* `docs/interactive_runner.html`：浏览器打开即可旋转拆解和交互测试的 3D 网页

```bash
pip install -r requirements.txt
python -m unittest discover -s tests -v
python sim/generate_running_gif.py
```

说明：目前手头暂无实体器材，以上部分均停留在动力学建模、Python 闭环仿真与结构/重量拆解阶段，还没有开展实机搭建测试。
