# 0021 阶段 5：终于把箱子抓起来了

> 结论先写：`tool0` 从 `z=0.2463` 提到 `z=0.3410`（+0.0947 m），箱子中心从
> `0.1702` 升到 `0.2444`（**+0.0742 m**），两指间隙恒为 `0.0600 m`（= 箱宽），
> 关节 `effort` 读数 `-30.00 N / -29.99 N`（= URDF `effort` 上限，接触力顶满）。
> 箱子离地 7.4 cm，仍在两指之间 —— 这是这台车第一次"真的抓起来"。

## 1. 这一小步之前，动作链是断的（三处断点，全是"看起来对"的错）

抓取失败排查了四轮，最后发现**不是机器人不够力，是三处工程缺陷叠在一起**。
把它们分开记录，因为它们各自都是可复用的教训：

### 断点一：直线下降从来没有执行过

`arm_move_test.py --cart-drop 0.095` 只调用 `/compute_cartesian_path` **算可行性**
（函数注释写着"不报告可行比例，不执行"），真正执行要另外调用 `/execute_trajectory`。

判据：日志里 `执行后 tool0 t=(0.4492, 0.0010, 0.3413)` —— 3.413 就是预抓取高度，
臂根本没下去。而下面的 `直线下降 0.095 m：fraction=1.000，9 点` 只是"这条路走得通"。

于是那几轮的 `gripper_test.py --close` 全是在离桌面 17 cm 的**空中**合拢，
间隙 0.0571 当然夹不到东西。**"算过"不等于"走过"**。

修法：新增 `--cart-exec`（走 `/execute_trajectory`，与 OMPL 段共用同一条执行链）
和 `--cart-only`（从当前末端位姿走直线，用于提起/平移）。

### 断点二：`error_code=1 + 规划轨迹 0 点` 被当成失败

臂已经停在预抓取位时，MoveGroup 返回"成功 + 空轨迹"（目标就是当前位姿，没有要走的点）。
工具把 `len(planned.points)==0` 归到失败分支 `exit(3)`，于是**后面的直线段一步都没跑**。

修法：`code==1 且 0 点` → 打印"臂已经在目标位姿上（不是失败）"，跳过执行继续往下走。
同时把 `names/last` 的默认值设成当前关节状态，避免后续偏差计算引用未定义变量。

### 断点三：SRDF 漏了"三层"的固定链

`wrist_3_link → flange → tool0 → gripper_base` 四段全是 fixed，几何上天然相交
（夹爪底座拧在法兰面上）。上一版 SRDF 只补到"祖父（距离 2）"，而 `gripper_base`
距 `wrist_3` 是**距离 3**，所以这一对从没被 disable → **任何状态都被判碰撞**
→ IK 六个种子全 `-31`，而"忽略碰撞"却能解。

修法：把规则从"按距离"换成"按**刚性连通块**" —— 用并查集把 fixed 关节串起来的
link 合成一个刚体，块内所有对一律 `disable_collisions`（reason=`RigidGroup`）。
同时**删掉盲 disable 所有"距离 2"**，因为肘—腕这类真的能相对运动，盲 disable
会把真实自碰撞藏起来（用玩具 URDF 验证过 `upper_arm↔wrist_1` 未被 disable）。

现在的 SRDF：`69 对 = RigidGroup 38 + SameParent 19 + Adjacent 12`，
三条自检 `wrist_3↔gripper_base` / `flange↔gripper_base` / `base_chassis↔base_link_inertia` 全部命中。

## 2. 真正剩下的那个问题：夹持力

动作链通了以后，现象变成：**贴上了（间隙 0.0600 = 箱宽），但提起 10 cm 时箱子原地落下**。

原因不在 URDF、不在摩擦（两边 `mu=1.0`），在 `gz_ros2_control` 的语义：
**position 指令接口不是"直接给位置"，而是先换成速度**

```
joint_velocity = position_proportional_gain × 位置误差 × controller_manager_update_rate
```

`position_proportional_gain` 默认 **0.1**。夹爪被箱面顶住时误差约 1.5 mm，
推进意愿只有 `0.1 × 0.0015 × 100 ≈ 15 mm/s` —— 接触冲量太小，法向力撑不起 0.15 kg
（摩擦需要 ≥1.5 N）。

修法：把该参数拉到文档给的稳定上界 **1.0**（10 倍），并给两指补
`<state_interface name="effort"/>` —— 不再靠猜"够不够力"，直接读数。

> 这个参数是**全局**的（臂的 6 个关节也用 position 接口），所以臂的跟踪也变紧了。
> 1.0 仍在文档的稳定区内（"不能大于 1 否则振荡"）。

## 3. 实测数据（一次完整抓取）

| 阶段 | 指令 | 实测 |
| --- | --- | --- |
| IK | 预抓取 `tool0 (0.45, 0, 0.34)` | 第 2 个种子出解；2π 折叠 `wrist_2 -4.7124 → 1.5708` |
| 规划 | OMPL RRTConnect | `error_code=1`，38 点，0.00 s |
| 执行 | /execute_trajectory | 到位 `(0.4494, 0.0021, 0.3413)`，位置误差 0.0022 m |
| 下降 | `--cart-to 0.2463` | `fraction=1.000`，9 点 → `error_code=1`，落到 `0.2530`，随后稳定在 `0.2463` |
| 合拢 | `--close`（目标 -0.002） | 停在 `-0.0005`，间隙 **0.0600**（=箱宽），**effort −30.00 / −30.00 N** |
| 提起 | `--cart-to 0.346` | `fraction=1.000` → `error_code=1`，`+0.0947 m` |
| 验证 | `scene_box --from-topic` | 箱心 `z 0.1702 → 0.2444`（**+0.0742**），间隙仍 `0.0600`，effort 仍 `−30 N` |

两个值得记住的细节：

- **effort 饱和 = 力已经顶满**。`30 N` 正好是 URDF 里 `<limit effort="30.0">` 的上限，
  说明接触力被按在了允许的最大值上，不是一个"测出来的小数字"。
- **箱体在指间滑了 20 mm**：tool0 抬 94.7 mm，箱心只升 74.2 mm。摩擦握持在起动瞬间
  会先滑一段，然后靠 30 N 的夹持重新咬住。这在真实夹爪上也一样（先滑后夹），
  但对"精确定位放置"是个隐患 —— 放置时不能假设"箱心相对 tool0 的偏移不变"。

## 4. 还没做的

- 横向搬运（`--cart-dx/--cart-dy` 已加）与放置（下降到台面 → 张开 → 抬走）
- 抓取时把箱子作为 **AttachedCollisionObject** 挂到 `gripper_base`（现在只是从场景里删掉）
- 整条链路仍然缺"底盘移动"：现在的搬运是臂在原地够，Nav2 只在前面的阶段验过

## 5. 复现命令

```bash
# 1) 接近（IK + 规划 + 执行）
python3 ~/tools/arm_move_test.py --from-topic --above 0.17 --obj-depth 0.06 \
    --ik --cart-to 0.2463 --cart-exec --plan-time 20
# 2) 合拢（看间隙与 effort）
python3 ~/tools/gripper_test.py --close
# 3) 提起（先把 ghost 箱子从规划场景删掉，否则贴着的指尖会被自己挡住）
python3 ~/tools/scene_box.py --remove
python3 ~/tools/arm_move_test.py --cart-only --cart-to 0.346 --cart-exec
# 4) 验证
python3 ~/tools/gripper_test.py --watch
python3 ~/tools/scene_box.py --from-topic --size 0.06,0.06,0.10
```
