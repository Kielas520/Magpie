"""Azure Kinect 多物体抓取演示（每个物体输出最佳位姿）。

设计目标：
1) 保留与 `demo_kinect_azure.py` 一致的主链路（采集 -> 推理 -> 可选碰撞过滤）。
2) 在抓取候选上做“空间聚类”，把同一物体附近的抓取归为一组。
3) 每个聚类（物体）打印一个最佳位姿，并在 Open3D 中区分颜色显示：
   - 每个物体的最佳抓取：红色
   - 同物体的其它候选：该物体的专属颜色
"""

import argparse
import os
import time

import numpy as np
import open3d as o3d

from graspnetAPI import GraspGroup

from demo_kinect_azure import (
    get_net,
    capture_frame,
    to_end_points,
    infer_grasp,
    maybe_save,
    print_top1,
)
from collision_detector import ModelFreeCollisionDetector


def parse_args():
    """解析命令行参数。

    参数分组与逐项说明（建议按此顺序调试）：

    一、模型与设备
    - checkpoint_path: 模型权重路径（必填）。
    - serial: Kinect 序列号，用于防止连错设备。
    - device_id: Kinect 设备索引（多设备时切换）。

    二、采集配置
    - color_resolution: 彩色分辨率。推荐 720p，通常更稳。
    - depth_mode: 深度模式。`nfov_unbinned` 常用于桌面抓取。
    - fps: 相机帧率（5/15/30）。30 实时性更好，但对链路稳定性要求更高。
    - aligned: 是否使用“深度对齐彩色”。建议开启，便于 RGB-D 对齐处理。
    - depth_scale: 深度缩放系数，默认 1000（mm -> m）。

    三、推理与后处理
    - num_point: 网络输入点数。大一些细节更多，但耗时更高。
    - num_view: 视角离散数，保持默认 300 即可。
    - collision_thresh: 全局碰撞过滤阈值。0 表示关闭（便于先看候选）。
    - voxel_size: 碰撞检测体素大小，影响碰撞判定精细度。
    - roi: 工作区裁剪（x1,y1,x2,y2）。用于抑制边缘误检。

    四、输出与调试
    - save_npy: 指定单文件保存路径（优先级高于 dump_dir）。
    - dump_dir: dump 根目录，按 scene_live/kinect/xxxx.npy 保存。
    - frame_id: dump 文件名编号。
    - no_vis: 关闭 Open3D，适合无界面环境/批量测试。
    - fx/fy/cx/cy: SDK 取内参失败时手动传入。

    五、多物体聚类（核心）
    - cluster_dist: 聚类距离阈值（米）。越大越容易“合并物体”，越小越容易“拆成多物体”。
    - cluster_candidates: 参与聚类的候选抓取数量（按分数截断）。
    - cluster_min_size: 最小簇大小，小于该值的簇会被忽略。
    - max_objects: 最多输出多少个物体簇。
    - per_object_topk: 每个物体显示多少个抓取框（其中 1 个红色最佳）。
    - best_non_collision_first: 是否优先选“非碰撞抓取”作为每物体红色最佳。
    - best_collision_thresh: 仅用于“每物体最佳抓取筛选”的碰撞阈值。
    """
    parser = argparse.ArgumentParser()
    # [模型与设备] 权重与相机身份
    # 模型权重文件路径（必填）
    parser.add_argument("--checkpoint_path", required=True, help="Model checkpoint path")
    # Kinect 序列号，用于防止连错设备
    parser.add_argument("--serial", default="000008613612", help="Azure Kinect serial")
    # 相机索引（单设备通常为 0）
    parser.add_argument("--device_id", type=int, default=0, help="Azure Kinect device index")
    # [采集配置] 彩色/深度流 profile
    # 彩色分辨率：720p 常用于稳定实时采集
    parser.add_argument(
        "--color_resolution",
        default="720p",
        choices=["720p", "1080p", "1536p", "2160p", "3072p"],
        help="Azure Kinect color resolution",
    )
    # 深度模式：桌面抓取推荐 nfov_unbinned
    parser.add_argument(
        "--depth_mode",
        default="nfov_unbinned",
        choices=["nfov_2x2binned", "nfov_unbinned", "wfov_2x2binned", "wfov_unbinned"],
        help="Azure Kinect depth mode",
    )
    # [采集配置] 帧率与深度对齐
    # 帧率：5/15/30，越高实时性越好
    parser.add_argument("--fps", type=int, default=30, choices=[5, 15, 30], help="Camera FPS")
    # 深度对齐彩色：建议开启
    parser.add_argument("--aligned", action="store_true", help="Use depth aligned to color")
    # 深度缩放（depth_raw -> meter）
    parser.add_argument("--depth_scale", type=float, default=1000.0, help="Depth scale")
    # [推理参数] 网络输入规模与基础后处理
    # 点云采样点数：默认 20000
    parser.add_argument("--num_point", type=int, default=20000, help="Point Number")
    # 视角离散数：建议保持默认 300
    parser.add_argument("--num_view", type=int, default=300, help="View Number")
    # 全局碰撞过滤阈值：0 关闭
    parser.add_argument("--collision_thresh", type=float, default=0.0, help="Collision threshold; 0 to disable")
    # 碰撞检测体素大小
    parser.add_argument("--voxel_size", type=float, default=0.01, help="Voxel size for collision detection")
    # [工作区过滤] ROI 建议与分辨率匹配（当前脚本默认 1280x720）
    # ROI 格式：x1,y1,x2,y2；用于抑制边缘误检
    parser.add_argument("--roi", default="240,120,1040,630", help="Workspace ROI in pixels: x1,y1,x2,y2")
    parser.add_argument("--dewarp", action="store_true", default=True, help="Dewarp point cloud to simulate top-down view")
    parser.add_argument("--no_dewarp", action="store_false", dest="dewarp", help="Disable dewarp")
    # [输出与调试] 文件保存与可视化开关
    # 指定单文件保存路径（优先于 dump_dir）
    parser.add_argument("--save_npy", default="", help="Optional output path to save dump-like npy")
    # dump 根目录（按 scene_live/kinect/xxxx.npy 保存）
    parser.add_argument("--dump_dir", default="", help="Optional dump dir; saves as scene_live/kinect/xxxx.npy")
    # dump 文件编号
    parser.add_argument("--frame_id", type=int, default=0, help="Frame id for dump_dir naming")
    # 关闭 Open3D 窗口
    parser.add_argument("--no_vis", action="store_true", help="Do not open Open3D window")
    # [内参兜底] SDK 无法给出标定时可手动指定
    # 正常情况下保持默认 0，无需手动填写
    parser.add_argument("--fx", type=float, default=0.0, help="Manual fx if calibration API is unavailable")
    parser.add_argument("--fy", type=float, default=0.0, help="Manual fy if calibration API is unavailable")
    parser.add_argument("--cx", type=float, default=0.0, help="Manual cx if calibration API is unavailable")
    parser.add_argument("--cy", type=float, default=0.0, help="Manual cy if calibration API is unavailable")

    # [多物体聚类] 控制“如何把抓取候选分成多个物体”
    # 聚类距离阈值（米）：大=更易合并，小=更易拆分
    parser.add_argument("--cluster_dist", type=float, default=0.10, help="Distance threshold (meters) for grasp clustering")
    # 参与聚类的候选抓取数量（按分数从高到低截断）
    parser.add_argument("--cluster_candidates", type=int, default=300, help="Top-N grasps used for clustering")
    # 最小簇大小：小于该值的簇会忽略
    parser.add_argument("--cluster_min_size", type=int, default=1, help="Minimum grasps in a cluster")
    # 最多输出的物体簇数量
    parser.add_argument("--max_objects", type=int, default=10, help="Maximum object clusters to output")
    # 每个物体显示多少个候选抓取框
    parser.add_argument(
        "--per_object_topk",
        type=int,
        default=20,
        help="Number of grasps to visualize per object cluster (best one highlighted in red)",
    )
    # 每个物体最佳（红色）优先选非碰撞候选
    parser.add_argument(
        "--best_non_collision_first",
        action="store_true",
        help="Prefer non-collision grasp as per-object best (recommended)",
    )
    # 仅用于“红色最佳抓取”筛选的碰撞阈值
    parser.add_argument(
        "--best_collision_thresh",
        type=float,
        default=0.01,
        help="Collision threshold used only when selecting per-object best grasp",
    )
    return parser.parse_args()


def cluster_grasps_by_translation(gg: GraspGroup, dist_thresh: float):
    """按抓取平移坐标做贪心聚类。

    说明：
    - 输入 `gg` 需已按分数降序排序。
    - 以抓取中心 `translation` 的欧氏距离作为聚类判据。
    - 若与现有簇质心距离小于 `dist_thresh`，归入最近簇；否则新建簇。

    返回：
    - clusters: list[dict]
      每个元素包含：
        - indices: 属于该簇的抓取索引（指向 gg）
        - centroid: 该簇当前质心（便于后续快速归类）
        - best_idx / best_score: 该簇当前最高分抓取
    """
    clusters = []
    for idx in range(len(gg)):
        g = gg[idx]
        t = g.translation
        assign = None
        best_dist = 1e9
        for cidx, c in enumerate(clusters):
            d = np.linalg.norm(t - c["centroid"])
            if d <= dist_thresh and d < best_dist:
                best_dist = d
                assign = cidx
        if assign is None:
            clusters.append(
                {
                    "indices": [idx],
                    "centroid": np.array(t, dtype=np.float64),
                    "best_idx": idx,
                    "best_score": float(g.score),
                }
            )
        else:
            c = clusters[assign]
            c["indices"].append(idx)
            n = len(c["indices"])
            c["centroid"] = (c["centroid"] * (n - 1) + t) / n
            if float(g.score) > c["best_score"]:
                c["best_score"] = float(g.score)
                c["best_idx"] = idx
    return clusters


def build_palette():
    """返回“每个物体”使用的基础颜色表。

    注意：
    - 红色保留给“每个物体的最佳抓取”，所以不放在调色板里。
    - 调色板按簇索引循环使用，物体数量超过颜色数时会复用。
    """
    return [
        (0.0, 0.8, 0.0),   # green
        (0.0, 0.5, 1.0),   # blue
        (1.0, 0.7, 0.0),   # orange
        (0.7, 0.0, 1.0),   # purple
        (0.0, 0.8, 0.8),   # cyan
        (1.0, 0.2, 0.6),   # pink
        (0.8, 0.8, 0.0),   # yellow
        (0.3, 0.7, 0.2),   # olive green
        (0.3, 0.3, 1.0),   # deep blue
    ]


def print_multi_object_results(gg_cluster_src, clusters, max_objects):
    """打印每个物体（聚类）的最佳抓取位姿。"""
    if len(clusters) == 0:
        print("[WARN] No object clusters found.")
        return []

    clusters_sorted = sorted(clusters, key=lambda c: c["best_score"], reverse=True)
    clusters_sorted = clusters_sorted[:max_objects]
    print(f"[INFO] Found {len(clusters_sorted)} object clusters (max_objects={max_objects}).")
    for i, c in enumerate(clusters_sorted, start=1):
        top = gg_cluster_src[c["best_idx"]]
        print(f"[INFO] Object-{i} best grasp (cluster size={len(c['indices'])}):")
        print(f"  score: {top.score:.6f}")
        print(f"  width/height/depth: {top.width:.6f}, {top.height:.6f}, {top.depth:.6f}")
        print(f"  translation (x,y,z): {top.translation}")
        print("  rotation:")
        print(top.rotation_matrix)
        print(f"  object_id: {top.object_id}")
    return clusters_sorted


def refine_cluster_best_by_collision(
    gg_cluster_src: GraspGroup,
    clusters,
    cloud_points: np.ndarray,
    voxel_size: float,
    collision_thresh: float,
):
    """Refine per-cluster best grasp by preferring non-collision candidates.

    说明：
    - 这一步只影响“每个物体最佳抓取（红色框）”的选择，不会删除候选。
    - 若某个簇内存在非碰撞候选，则在非碰撞候选中选最高分。
    - 若某个簇内全部碰撞，保留原先最高分抓取并在终端提示。
    """
    if len(gg_cluster_src) == 0 or len(clusters) == 0:
        return clusters

    mfcdetector = ModelFreeCollisionDetector(cloud_points, voxel_size=voxel_size)
    collision_mask = mfcdetector.detect(
        gg_cluster_src,
        approach_dist=0.05,
        collision_thresh=collision_thresh,
    )

    for cid, c in enumerate(clusters, start=1):
        non_collision_indices = [idx for idx in c["indices"] if not collision_mask[idx]]
        if len(non_collision_indices) == 0:
            print(f"[WARN] Object-{cid} cluster has no non-collision grasp; fallback to score best.")
            continue
        best_idx = max(non_collision_indices, key=lambda idx: float(gg_cluster_src[idx].score))
        c["best_idx"] = best_idx
        c["best_score"] = float(gg_cluster_src[best_idx].score)
    return clusters


def build_cluster_geometries(gg_cluster_src, clusters_sorted, per_object_topk):
    """构建 Open3D 抓取几何体。

    显示策略（与需求对齐）：
    - 每个物体显示多个抓取候选（`per_object_topk`）
    - 每个物体只有一个红色抓取框（该物体 best）
    - 同物体其它候选用该物体颜色显示
    """
    geoms = []
    palette = build_palette()
    for i, c in enumerate(clusters_sorted):
        other_color = palette[i % len(palette)]
        best_idx = c["best_idx"]
        # 保留“每个物体多个抓取候选”，便于观察同物体内抓取分布。
        indices = sorted(
            c["indices"],
            key=lambda idx: float(gg_cluster_src[idx].score),
            reverse=True,
        )
        indices = indices[: min(per_object_topk, len(indices))]

        for idx in indices:
            if idx == best_idx:
                # 每个物体一个红色最佳抓取（多物体时会出现多个红色框）。
                geoms.append(gg_cluster_src[idx].to_open3d_geometry(color=(1.0, 0.0, 0.0)))
            else:
                geoms.append(gg_cluster_src[idx].to_open3d_geometry(color=other_color))
    return geoms


def main():
    """主流程。

    1) 采集 Kinect RGB-D 并推理得到抓取候选
    2) 可选碰撞过滤
    3) 输出全局 Top-1（兼容旧脚本习惯）
    4) 多物体聚类并输出每个物体最佳位姿
    5) Open3D 显示每个物体多个候选，其中每个物体 best 为红色
    """
    cfgs = parse_args()
    t0 = time.time()

    net = get_net(cfgs)
    depth, color, camera = capture_frame(cfgs)
    end_points, cloud_o3d, dewarp_R = to_end_points(depth, color, camera, cfgs, dewarp=cfgs.dewarp)
    gg = infer_grasp(net, end_points)

    if dewarp_R is not None:
        inv_R_4x4 = np.eye(4)
        inv_R_4x4[:3, :3] = dewarp_R.T
        gg.transform(inv_R_4x4)

    if cfgs.collision_thresh > 0:
        mfcdetector = ModelFreeCollisionDetector(
            np.asarray(cloud_o3d.points), voxel_size=cfgs.voxel_size
        )
        collision_mask = mfcdetector.detect(
            gg, approach_dist=0.05, collision_thresh=cfgs.collision_thresh
        )
        gg = gg[~collision_mask]

    maybe_save(gg, cfgs)

    # 先打印全局 Top-1，保持与单物体脚本一致的终端输出习惯。
    gg_global = gg.nms()
    gg_global.sort_by_score()
    print_top1(gg_global)

    # 多物体分支：对候选抓取做聚类，并提取每个聚类的最佳抓取。
    gg_cluster_src = gg.nms()
    gg_cluster_src.sort_by_score()
    gg_cluster_src = gg_cluster_src[: min(cfgs.cluster_candidates, len(gg_cluster_src))]

    clusters = cluster_grasps_by_translation(gg_cluster_src, cfgs.cluster_dist)
    clusters = [c for c in clusters if len(c["indices"]) >= cfgs.cluster_min_size]
    if cfgs.best_non_collision_first:
        clusters = refine_cluster_best_by_collision(
            gg_cluster_src,
            clusters,
            np.asarray(cloud_o3d.points),
            cfgs.voxel_size,
            cfgs.best_collision_thresh,
        )
    clusters_sorted = print_multi_object_results(gg_cluster_src, clusters, cfgs.max_objects)

    print(f"[INFO] End-to-end latency: {time.time() - t0:.3f}s")

    if not cfgs.no_vis:
        grippers = build_cluster_geometries(
            gg_cluster_src,
            clusters_sorted,
            cfgs.per_object_topk,
        )
        o3d.visualization.draw_geometries([cloud_o3d, *grippers])


if __name__ == "__main__":
    main()
