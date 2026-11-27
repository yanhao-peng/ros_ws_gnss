# IMU 与飞控局部位置融合研究

这份资料包含论文方法、实验说明、图表、估计器与 ROS 实现，以及仿真和离线回放数据，供复查算法和论文结论。

## 阅读入口

| 内容 | 入口 |
|---|---|
| 完整方法稿 | [中文方法 Markdown](docs/manuscript_complete_methods_eskf_zh.md) · [方法 Word](output/docx/方法部分.docx) |
| 公式及控制接入 | [ESKF 公式](docs/imu_position_eskf_method_equations.md) · [估计与反馈控制](docs/eskf_integrated_control_equations.md) · [公式 PDF](output/pdf/IMU_Position_ESKF_Method_Equations_GNSS_Clarified.pdf) |
| 实验汇总 | [实验对比、消融与泛化 Word](output/paper_experiments/实验对比消融与泛化汇总_全黑版.docx) · [评价标准 Word](output/paper_experiments/已有实验汇总与评价标准.docx) |
| 图表 | [七幅正文与补充图、图注、源表和绘图脚本](output/figures/论文实验图集.md) · [中文方法流程图](output/figures/method_flowchart/IMU_GNSS_ESKF_Method_Flowchart_ZH.pdf) |
| 核心实现 | [GNSS 位置滤波包](src/gnss_filter) · [飞控桥接包](src/fcu_core_v2) · [树莓派部署](deploy/raspberry-pi) |
| 仿真 | [七工况及门限消融](analysis/simulation_20261111/results_zh.md) · [固定陀螺仪偏置消融](analysis/bias_mechanism_20261111/results_zh.md) |
| 实飞数据 | [历史三趟 ESKF 回放](analysis/new_flight_comparison_20261111/manuscript_experiment_zh.md) · [最新 KF 实飞与缺测回放](analysis/outdoor_resume_20261119/README_zh.md) · [静态与动态重初始化回放](analysis/real_replay_20261111/results_zh.md) |

## 数据与复现

- 仿真目录保存冻结配置、随机种子、逐次结果、汇总表和代表性时序。仿真算法及测试位于 `src/gnss_filter`。
- 真实回放目录保存提取后的 IMU、飞控局部位置、消息顺序与相对时间，以及回放协议、缺测窗口、结果和迹线。实飞公开图使用相对于航线原点的轨迹。公开版不含原始 ROS bag、经纬度导出表、完整现场会话压缩包及本机缓存。引用原录包的报告保留了数据来源线索，录包提取环节需要实验室归档。
- 图集可用 Python、NumPy 和 Matplotlib 重绘。中文图使用 Microsoft YaHei 等包含中文字形的字体。五趟实飞图可从随附的 `flight_tracks.csv` 和 `relative_targets.json` 重绘。ROS 实机部分使用 ROS Noetic 和 Catkin。
- [文件清单及 SHA-256](paper_file_manifest.json)记录本次公开快照的内容。

## 结果解释

仿真以解析轨迹为真值。实飞回放以留出的飞控局部位置为短时预测参考，闭环图描述机内局部坐标中的轨迹和目标偏差。早期三趟 ESKF 反馈和后期九状态 KF 反馈使用不同配置。跨组同条件重复试飞及独立轨迹真值测量仍是后续工作。

## 软件来源和许可

原有软件来源及上游版本见[导入包来源](docs/source_repository_origins.md)。各包及第三方文件保留既有许可证声明。本次公开材料未附加覆盖全仓库的复用许可。
