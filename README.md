# 自动控制原理课程设计

《自动控制原理（下）》综合实践课程设计项目。

## 项目概述

围绕一个随动控制系统，完成从系统建模、动态性能分析到控制器设计的完整流程。主要内容包括：

- 状态空间建模与模型降阶灵敏度校核
- 可控性与可观测性分析
- 状态反馈极点配置
- 全维状态观测器设计
- MATLAB / Simulink 仿真验证

## 目录结构

```
.
├── docs/
│   └── 综合实践说明书.pdf        # 课程设计说明书（含水印）
├── src/
│   ├── matlab_v3/                # 主仿真脚本与 Simulink 建模
│   ├── matlab_v6/                # 积分增广抗扰对比
│   ├── matlab_v7/                # 零交叉 Simulink 模型
│   ├── models/                   # Simulink 模型（.slx）
│   └── scripts/                  # 一键运行与结构图生成脚本
└── README.md
```

## 运行环境

- MATLAB R2022a 及以上
- Control System Toolbox（必需）
- Simulink（可选，用于交叉验证）
- Python 3 + matplotlib（生成结构图用）

## 运行方式

```powershell
powershell -ExecutionPolicy Bypass -File .\src\scripts\run_all_v3.ps1
```

## 说明

课程设计项目，持续更新中。
