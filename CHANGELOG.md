# Changelog for package tros_lowpass_filter

tros_0.0.2 (2026-12-24)
------------------
1. 在框、关键点低通滤波的基础上，新增目标属性 `age`、`gender` 的滑窗平滑：`age` 使用滑窗中位数，`gender` 使用滑窗多数投票（平票保持上次输出），避免属性跳变。
2. 新增节点参数 `enable_attribute_filter`（默认 true）、`age_filter_window`（默认 15）、`gender_filter_window`（默认 15），窗口自动取奇数，1 表示不平滑；并透传到 low_pass.launch.py launch 参数。
3. 修复超时缓存清理遍历时 erase 后跳过下一个条目的问题；目标消失/超时时同步清理属性平滑状态。

tros_0.0.1 (2024-11-18)
------------------
1. 初始版本。
