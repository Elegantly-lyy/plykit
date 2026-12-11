# Changelog

本项目所有重要变更记录于此。格式参考 Keep a Changelog，版本号遵循语义化版本。

## [Unreleased]

### Added
- 语义标签保留：`PointCloud.labels` 解析 PLY `scalar_field`/`label` 列，裁剪/随机降采样/离群滤除/合并/变换同步保留，导出 PLY 带 `label` 列；`label_histogram()` 统计各类别点数，`has_labels()` 判断是否有标签。
- 统计离群点滤除 `statistical_outlier_removal(k, std_ratio)`（PCL 式 k 近邻平均距离阈值）。
- 近邻查询 `nearest_neighbor` / `radius_neighbors` 与 `Point::distance_to`（暴力 O(n)，注明适用范围）。
- 确定性随机降采样 `random_downsample(count, seed)`，种子化洗牌、结果可复现。
- 包围盒裁剪 `crop_to_box(min, max)`，及 `Stats::center()` / `Stats::size()`。
- 点云合并与变换 `merge` / `translate` / `scale`。
- XYZ 文本解析 `parse_xyz`（空格/逗号分隔、跳过注释与空行、忽略额外列）。
- 演示程序扩展：标签直方图、最近点、节点区域裁剪、随机降采样输出。

## [0.1.0] - 2026-12-11

### Added
- ASCII PLY 解析 `parse_ascii_ply`：按 header property 顺序定位 x/y/z，兼容颜色/法向量/标签等额外列，忽略 vertex 之后元素的数据行；二进制格式等非法输入返回可读错误。
- 统计 `PointCloud::stats`：点数、轴对齐包围盒、质心。
- 体素降采样 `PointCloud::voxel_downsample`：每体素保留质心，输出顺序确定。
- ASCII PLY 导出 `PointCloud::to_ascii_ply`，与解析往返一致。
- 内嵌榫卯节点示例扫描的演示程序 `cmd/main` 与黑盒单元测试。
