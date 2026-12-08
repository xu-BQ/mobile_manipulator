#!/usr/bin/env python3
"""从【展开后的 URDF】生成 SRDF。

为什么必须自动生成而不是手写：
  SRDF 除了规划组，还要为每一对"相邻 link"写 disable_collisions。少写一对，
  MoveIt 就会认为这两个 link 永远在碰撞，然后拒绝任何规划（表现为"能起、能
  算 IK，但 plan 永远失败"）。这台车有 20 多个 link，手写必漏。
  脚本按 URDF 的 parent/child 关系直接枚举，不会漏。

用法（在 workspace 里）：
  xacro src/mobile_manipulator/mobile_manipulator_description/urdf/mobile_manipulator.urdf.xacro \
      > /tmp/mobile_manipulator.urdf
  python3 src/mobile_manipulator/tools/gen_srdf.py /tmp/mobile_manipulator.urdf \
      > src/mobile_manipulator/mobile_manipulator_moveit/srdf/mobile_manipulator.srdf

设计取舍：
  * 虚拟关节用 odom -> base_footprint（fixed），不用 world。
    底盘的速度控制器已经在发 odom -> base_footprint 的 TF，规划系就等于里程计系，
    不会和现有 TF 树冲突（用 world 的话会多出一个父节点，和 odom 抢 base_footprint）。
  * 规则只有三条：刚性连通块（fixed 串联的一律 disable）、相邻对、同父对。
    **不再**盲 disable 所有"距离 2"的对 —— 那些 link 之间真的能相对运动，
    盲 disable 会把肘—腕这类真实自碰撞藏起来。
"""
import argparse
import sys
import xml.etree.ElementTree as ET


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("--robot-root", default="base_footprint",
                    help="URDF 的根 link，虚拟关节的子 link")
    ap.add_argument("--parent-frame", default="odom")
    ap.add_argument("--chain-base", default="base_link",
                    help="臂链的起始 link")
    ap.add_argument("--tip", default="tool0")
    ap.add_argument("--group", default="ur_manipulator")
    args = ap.parse_args()

    root = ET.parse(args.urdf).getroot()
    links = [l.get("name") for l in root.findall("link")]
    parent_of, children = {}, {}
    for j in root.findall("joint"):
        p = j.find("parent").get("link")
        c = j.find("child").get("link")
        parent_of[c] = (p, j.get("name"))

    # --- 校验 1：URDF 只有一个根，且等于 --robot-root
    roots = [l for l in links if l not in parent_of]
    if roots != [args.robot_root]:
        sys.exit("URDF 根 link 是 %s，与 --robot-root=%s 不符" % (roots, args.robot_root))

    # --- 校验 2：从 chain-base 能走到 tip
    chain, cur = [], args.tip
    while cur != args.chain_base:
        if cur not in parent_of:
            sys.exit("%s 不在 %s 的祖先链上（走到了 %s 就断了）"
                     % (args.tip, args.chain_base, cur))
        p, jn = parent_of[cur]
        chain.append((jn, p, cur))
        cur = p
    chain.reverse()

    # --- 规则 A：刚性连通块（被 fixed 关节串起来的 link 视为一个刚体）
    # 为什么这条最重要：只要两个 link 之间是 fixed 关节，它们**永远不可能相对运动**。
    # 一旦它们几何上交叠（法兰面贴夹爪底座、底盘贴臂基座、雷达贴底盘），
    # 就是每个状态都碰撞，MoveIt 会拒绝一切 IK / 规划（表现为 -31 且“忽略碰撞就能解”）。
    # 而且这种交叠是设计使然、不可消除，只能 disable 掉。
    # 注意它天然覆盖了"三层"的固定链：wrist_3 -> flange -> tool0 -> gripper_base，
    # 只补"祖父（距离 2）"是漏的 —— gripper_base 距 wrist_3 是 3 层。
    jtype_of = {}
    for j in root.findall("joint"):
        jtype_of[j.find("child").get("link")] = j.get("type")

    comp = {l: l for l in links}

    def find(x):
        while comp[x] != x:
            comp[x] = comp[comp[x]]
            x = comp[x]
        return x

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            comp[ra] = rb

    for c, (p_, _jn) in parent_of.items():
        if jtype_of.get(c) == "fixed":
            union(p_, c)
    groups = {}
    for l in links:
        groups.setdefault(find(l), []).append(l)

    pairs = []
    for _, members in groups.items():
        for i in range(len(members)):
            for k in range(i + 1, len(members)):
                pairs.append((members[i], members[k], "RigidGroup"))

    # --- 规则 B：相邻对（parent/child，几何上贴着，MoveIt 常规做法也 disable）
    for c, (p_, _jn) in parent_of.items():
        pairs.append((p_, c, "Adjacent"))

    # --- 规则 C：同父对（轮子、万向轮等挂在同一个父上，彼此不可能碰）
    children = {}
    for c, (p_, _jn) in parent_of.items():
        children.setdefault(p_, []).append(c)
    for p_, cs in children.items():
        for i in range(len(cs)):
            for k in range(i + 1, len(cs)):
                pairs.append((cs[i], cs[k], "SameParent"))

    # --- 去重（先出现者优先，保留更精确的 reason）
    seen, uniq = set(), []
    for a, b, why in pairs:
        key = tuple(sorted((a, b)))
        if key in seen:
            continue
        seen.add(key)
        uniq.append((a, b, why))
    pairs = uniq

    # --- 写出
    out = []
    out.append('<?xml version="1.0"?>')
    out.append('<robot name="mobile_manipulator">')
    out.append('  <!-- 本文件由 tools/gen_srdf.py 从展开后的 URDF 生成，不要手改 -->')
    out.append('  <virtual_joint name="virtual_joint" type="fixed"'
               ' parent_frame="%s" child_link="%s"/>' % (args.parent_frame, args.robot_root))
    out.append('  <group name="%s">' % args.group)
    out.append('    <chain base_link="%s" tip_link="%s"/>' % (args.chain_base, args.tip))
    out.append('  </group>')
    out.append('  <!-- 规划组内部的相邻对也要写在这里（MoveIt 不会自动推断） -->')
    for p, c, why in pairs:
        out.append('  <disable_collisions link1="%s" link2="%s" reason="%s"/>' % (p, c, why))
    out.append('</robot>')

    print("\n".join(out))
    print("# 规划组 %s：%d 个关节，链 %s -> %s" % (args.group, len(chain), args.chain_base, args.tip),
          file=sys.stderr)
    print("# disable_collisions 共 %d 对" % len(pairs), file=sys.stderr)
    reasons = {}
    for _a, _b, _w in pairs:
        reasons[_w] = reasons.get(_w, 0) + 1
    print("#   分项：%s" % "，".join("%s=%d" % (k, v) for k, v in sorted(reasons.items())),
          file=sys.stderr)
    # 自检：这三对必须在内，否则 IK 还是全 -31
    keys = {tuple(sorted((a, b))): why for a, b, why in pairs}
    checks = [("wrist_3_link", "gripper_base"),
              ("flange", "gripper_base"),
              ("base_chassis", "base_link_inertia")]
    for a, b in checks:
        hit = keys.get(tuple(sorted((a, b))))
        print("#   自检 %-16s ↔ %-16s : %s"
              % (a, b, hit if hit else "*** 缺失 ***"), file=sys.stderr)
    # 反向自检：真实会动的两对**不能**被 disable
    for a, b in [("upper_arm_link", "wrist_1_link"), ("forearm_link", "wrist_2_link")]:
        hit = keys.get(tuple(sorted((a, b))))
        if hit:
            print("#   警告：%s ↔ %s 被 disable（%s），会盲掉真实碰撞"
                  % (a, b, hit), file=sys.stderr)


if __name__ == "__main__":
    main()
