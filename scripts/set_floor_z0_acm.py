#!/usr/bin/env python3
# 計画用の床を実地面(z=0)に合わせて追加し、base↔床の接触をACMで許可する。
# 既存ACMを get_planning_scene で取得→base系の行/列だけ許可に変更→書き戻す
# （既定の自己干渉行列を壊さない安全な read-modify-write）。
import sys
import rclpy
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
from moveit_msgs.msg import (PlanningScene, PlanningSceneComponents,
                             AllowedCollisionEntry, CollisionObject)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

FLOOR_ID = "Box_0"
ALLOW_LINKS = ["base_link", "base_link_inertia", "base"]  # 台座が床に接触してよい

def main():
    rclpy.init()
    node = rclpy.create_node("set_floor_z0_acm")
    getc = node.create_client(GetPlanningScene, "/get_planning_scene")
    appc = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not getc.wait_for_service(timeout_sec=15.0) or not appc.wait_for_service(timeout_sec=15.0):
        print("ERROR: planning scene services unavailable", file=sys.stderr); sys.exit(1)

    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    fut = getc.call_async(req); rclpy.spin_until_future_complete(node, fut)
    acm = fut.result().scene.allowed_collision_matrix
    names = list(acm.entry_names)
    mat = [list(r.enabled) for r in acm.entry_values]

    if FLOOR_ID not in names:
        for r in mat:
            r.append(False)          # 既存リンク vs 床 = 既定で干渉(衝突判定する)
        names.append(FLOOR_ID)
        mat.append([False] * len(names))   # 床の行
    fi = names.index(FLOOR_ID)
    mat[fi][fi] = True
    for ln in ALLOW_LINKS:
        if ln in names:
            li = names.index(ln)
            mat[fi][li] = True; mat[li][fi] = True   # 台座↔床は接触OK
    acm.entry_names = names
    acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in mat]

    # 床: 上面 z=0 (実地面に一致)。厚い箱 4x4x1.0 を中心 z=-0.5 に置く → 上面 0.0
    co = CollisionObject()
    co.id = FLOOR_ID
    co.header.frame_id = "world"
    prim = SolidPrimitive(); prim.type = SolidPrimitive.BOX; prim.dimensions = [4.0, 4.0, 1.0]
    pose = Pose(); pose.position.z = -0.5; pose.orientation.w = 1.0
    co.primitives = [prim]; co.primitive_poses = [pose]; co.operation = CollisionObject.ADD

    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects = [co]
    scene.allowed_collision_matrix = acm   # 取得済み全体＋床追加 を書き戻す（上書き破壊なし）

    areq = ApplyPlanningScene.Request(); areq.scene = scene
    afut = appc.call_async(areq); rclpy.spin_until_future_complete(node, afut)
    ok = afut.result().success if afut.result() else False
    print(f"floor(z0)+ACM applied: success={ok}  acm_entries={len(names)}")
    node.destroy_node(); rclpy.shutdown()
    sys.exit(0 if ok else 1)

if __name__ == "__main__":
    main()
