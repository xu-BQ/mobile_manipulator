# 0019 · 阶段 5 第 4 小步：把抓取箱放进 MoveIt 规划场景

## 为什么必须做这一步

到 0018 为止，`--cart-drop` 的 `fraction=1.000` 只有一个含义：**机械臂自己不撞自己**。
MoveIt 的规划场景里从来没有那个箱子，所以"绕开物体去抓"这句话一次也没有被验证过 ——
它只是在 Gazebo 里物理存在，和 MoveIt 的碰撞世界毫无关系。

这一小步把箱子的位姿与尺寸以 `moveit_msgs/CollisionObject` 的形式写进规划场景，
并给出了一条**可证伪**的判据。

## 做法

`tools/scene_box.py`：

1. 从 `/perception/target_pose` 读箱心（`PoseStamped`，`frame_id=odom`）；
2. 复做 0018 的**面→心补偿**（沿相机→可见面方向推 `--obj-depth/2`）；
3. TF 变换到 `base_footprint`（MoveIt 的规划坐标系）；
4. 组 `PlanningScene(is_diff=True)` + 一个 `BOX`，调 `/apply_planning_scene` 服务；
   服务不在时退回 `/planning_scene` 话题（话题没有回执，只能用 `--check` 验证）；
5. `--check` 用 `/get_planning_scene` 的 `WORLD_OBJECT_GEOMETRY` 读回核对。

## 可证伪判据（实测）

同一个目标点 `tool0 = (0.450, 0.000, 0.170)`（箱子中心，物理上在箱体内部）：

| | IK | 规划 |
|---|---|---|
| 加场景**之前** | 第 3 次换种子得解 | `error_code=1`，28 点，0.03 s |
| 加场景**之后** | 第 1~6 次全部 `-31` | 根本没走到规划 |

结论成立：目标从"能到"翻转成"被拒"。但**拒绝发生在 IK 阶段，不是规划阶段** ——
我原先预期的是 `-12`（目标碰撞），实际是 `-31`（IK 无解）。原因是
`/compute_ik` 的 `PositionIKRequest.avoid_collisions` 默认为 `True`，
箱子占住目标点时，**每一个 IK 解都是碰撞解**，所以 IK 直接报 `-31`。

这个坑值得记住：**`-31` 不等于"够不到"**。它同时覆盖"运动学无解"和"有解但都碰撞"。

### 分辨方法（已做进工具）

拿同一个位姿，把 `avoid_collisions` 关掉再解一次：

* 忽略碰撞**能解** → 位置本身够得到，是场景里的物体占住了它；
* 忽略碰撞**也不能解** → 这个位姿在当前安装高度下真的到不了。

`arm_move_test.py` 现在在 6 次失败后自动做这个诊断，并新增 `--ik-ignore-collision`。
刻意要进到物体里（比如抓到箱心去夹）时，就需要带上这个开关。

## 两个坑

1. **argparse 的 `--from-topic` 必须给值**。第一次按"开关"的写法调用，
   直接报 `scene_box.py: error: argument --from-topic: expected one argument`，
   场景没进去。于是紧随其后的 `--plan-only` 仍返回 `1`（28 点），
   判据落空 —— 但这次落空反而给了我们加场景前的基线数据，也不算白跑。
   修法：`nargs="?"` + `const`，两种写法都吃。
2. **读回 `primitive_poses` 是 (0,0,0)**。MoveIt 把位姿存在物体级的
   `CollisionObject.pose` 上，原始形状被归到局部坐标系。第一次打印
   `primitive_poses` 时看到全 0，差点以为位置丢了；`dims=[0.0600, 0.0600, 0.1000]`
   和 `id` 都对，说明物体确实在。看 `obj.pose` 才是权威。

实测读回（写进场景后立刻 `--check`）：

```
场景里共 1 个物体：grasp_box
读回 grasp_box：frame=base_footprint  dims=[0.0600, 0.0600, 0.1000]  xyz=(0.4500, 0.0002, 0.1702)
```

## 局限（诚实边界）

* 箱子尺寸里"为 0 的那一维"检测拿不到，`--size 0.06,0.06,0.10` 是**先验**。
* 场景里只有箱子，**没有台子**。台子只存在于 Gazebo 物理世界，MoveIt 不知道它；
  所以 `tool0` 降到 0.22（箱顶）时"臂有没有压到台面"仍然是手算的 clearance，
  不是规划出来的。
* 箱子搬走后场景不会自动更新，下一次抓别的位置要重新 `--apply`（或用 `--remove`）。
