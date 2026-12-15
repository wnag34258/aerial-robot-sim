# 户外跑步伴随飞行机器人（递水补给 + 前飞路况探测）

这是一个围绕**户外跑步真实需求**设计的轻型混动气艇交互原型与物理仿真笔记。相比室内悬停展示，户外跑步时人真正希望飞行伙伴做到的事情有三件：**跑步途中顺手递水不打断步频、飞在前方实时探明路况隐患、以及抗住户外风扰跟上配速**。

![追跑对比动图](docs/running_follower_demo.gif)

![三维部件拆解动图](docs/runner_exploded_view.gif)

![动力学与距离跟踪对比曲线](docs/running_benchmark.png)

## 为什么选“软体混动气艇”，而不是四旋翼无人机？

1. **只有充氦气艇敢让跑者在奔跑中直接伸手取水**  
   四旋翼在 `2.8 m/s` 伴飞时高速外露桨叶、强下洗气流和噪音极大，人根本不敢近距离伸手接触；而带涵道保护、主体靠氦气悬浮的软体气囊即便发生轻触也不伤人，是少数能做近距离物理递物交互（Physical HRI）的空中平台。
2. **前飞领航（Leading Scout）探明前方路况**  
   如果飞在人身后只能纯跟拍；调整为领航位并在 `2.8 m/s` 弯道加速时通过共线侧臂（力臂从 `22 cm` 缩至 `3 cm`）把抬头角压在 `3°` 以内，前向相机和测距传感器就能稳定扫视前方积水、台阶、行人和障碍物，把警示反馈给后方跑者。

## 核心物理难题与验证思路

* **难题一：普通室内飞艇追不上跑者且加速仰头丢目标**（`sim/runner_dynamics.py`、`tracker/predictive_servo.py`）  
  把球形改为 `80 cm` 流线外形降低阻尼（`drag_xy: 0.36 -> 0.17`），采用共线矢量倾转无刷涵道（`1.85 N` 推力、`3 cm` 短力臂），并加入 $\alpha$-$\beta$ 速度预测前馈与 `1.10 m` 急停反推刹车。仿真中在 `2.8 m/s` S 型弯道与急停下，平均跟随距 `1.67 m`、最小安全间距 `0.97 m`、最大抬头角 `2.88°`。
* **难题二：跑者伸手取走水袋瞬间的“浮力突变弹飞”**（`tests/test_running_follower.py`）  
  如果按传统飞艇设计，挂着 `160 g` 软水袋能悬停，一旦跑者取走水袋瞬间失去 `1.57 N` 重力，飞艇会猛地向上窜起半米以上撞树或脱离视野。这里采用**空机近中性浮力 + 矢量涵道倾转托举水袋重量**的分配思路：平时水袋重量由涵道垂直升力承担，检测到挂载释放信号瞬间立即撤销升力偏置（仿真对比中把 `160 g` 取水瞬间高度跳变从 `0.51 m` 抑制到接近 `0.00 m`）。
* **三维部件拆解与互动页面**（[docs/interactive_runner.html](docs/interactive_runner.html)）  
  用 WebGL 整理了 12 组整机硬件结构拆解与 `2.8 m/s` 实时交互对比。

## 目录与本地运行

* `sim/runner_dynamics.py`：常规漫步构型与流线矢量混动构型的 6-DOF 动力学模型（支持外挂水袋质量步降 `extra_payload_kg`）
* `tracker/predictive_servo.py`：$\alpha$-$\beta$ 速度预测、阻力前馈、自适应 ZV 整形与急停刹车
* `sim/generate_running_gif.py`：生成 `2.8 m/s` 追跑动图与基准对比曲线
* `tests/test_running_follower.py`：包含“弯道追跑+急停”与“途中取水瞬态高度抑制”两项自动化测试
* `docs/interactive_runner.html`：离线浏览器交互 3D 拆解与参数仿真网页
* `architecture_works/`：本科大一建筑学时期的平面构成、立体切片模型与徒手钢笔画作业

```bash
pip install -r requirements.txt
python -m unittest discover -s tests -v
python sim/generate_running_gif.py
```

说明：目前手头暂无实体器材，以上部分均停留在物理建模、Python 闭环仿真与结构配重阶段；前方路况视觉识别、挂载释放机构实测以及户外真人跑步实验将在后续硬件阶段展开。

---

## 本科建筑学时期基础作品（空间构型与手工训练）

大一就读建筑学期间的空间构成、材质肌理表现与手工模型制作练习，也是后续考虑空中交互装置造型、比例与人机尺度感的起点：

1. **立体构成（瓦楞纸切片与木框空间模型）**  
   ![立体构成切片模型](architecture_works/3d_layered_spatial_model.jpg)
2. **平面构成（圣约翰·巴蒂斯塔教堂黑白空间对比分析）**  
   ![平面构成分析图](architecture_works/2d_composition_mario_botta.jpg)
3. **钢笔画徒手练习（线条排线、植物与空间透视肌理）**  
   ![钢笔画徒手练习](architecture_works/freehand_pen_sketching.jpg)
