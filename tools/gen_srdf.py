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
  * 规划组链是 base_link -> tool0，不含底盘；底盘仍然作为碰撞体参与检查。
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

    # --- 相邻对：parent/child
    pairs = [(p, c, "Adjacent") for c, (p, _) in parent_of.items()]
    # --- 同父对：两个子 link 都挂在同一个父上（轮子、万向轮等），它们不可能碰
    children = {}
    for c, (p, _) in parent_of.items():
        children.setdefault(p, []).append(c)
    for p, cs in children.items():
        for i in range(len(cs)):
            for k in range(i + 1, len(cs)):
                pairs.append((cs[i], cs[k], "SameParent"))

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


if __name__ == "__main__":
    main()
