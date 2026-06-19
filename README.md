# Trajectory Optimization via Augmented Lagrangian Method (ALM)

基于增广拉格朗日方法（Augmented Lagrangian Method）的机器人轨迹跟踪最优控制求解器，支持多障碍物避障约束。

## 问题描述

本项目求解一个 **N** 步离散时间最优控制问题：

- **动力学模型**：独轮车/差速机器人

  ```
  x_{k+1} = x_k + Δ·v_k·cos(θ_k)
  y_{k+1} = y_k + Δ·v_k·sin(θ_k)
  θ_{k+1} = θ_k + Δ·ω_k
  ```

- **控制输入**：线速度 `v ∈ [2, 2.35]`，角速度 `ω ∈ [-1.5, 1.0]`
- **障碍物避障**：3 个圆形障碍物（圆心与半径在代码中定义）
- **目标**：跟踪参考轨迹，最小化状态误差与控制能量

## 算法

使用 **增广拉格朗日方法 (ALM)** 将带约束的最优控制问题转化为无约束优化：

1. 内层循环：梯度下降法求解增广拉格朗日子问题
2. 外层循环：梯度范数收敛后，检查约束满足度
3. 若约束不满足，更新拉格朗日乘子 `γ` 和惩罚参数 `σ ← β·σ`
4. 重复直至约束满足度小于容差

## 依赖

- Python ≥ 3.8
- NumPy
- Matplotlib

```bash
pip install -r requirements.txt
```

## 运行

```bash
python ALM.py
```

## 可调参数

修改 `ALM.py` 顶部的参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `N` | 3 | 时间步数 |
| `DELTA` | 0.05 | 离散时间步长 |
| `SIGMA` | 0.5 | 初始惩罚参数 |
| `BETA` | 1.3 | σ 更新因子 |
| `ALPHA` | 0.0001 | 梯度下降学习率 |
| `EPSILON_optimality` | 0.0001 | 最优性容差 |
| `EPSILON_feasibility` | 0.001 | 可行性容差 |
| `MAX_ITER` | 50000000 | 最大迭代次数 |

## 输出

运行后自动在 `obj__*/` 目录下生成：

- `optimization_results_*.png` — 轨迹对比图（参考 vs 优化）
- `objective_function_plot_*.png` — 目标函数收敛曲线
- `data_*.txt` — 每 100 次迭代的目标函数值、梯度范数等数据
- `U_*.txt` — 最优控制输入
- `sumif_*.txt` — 约束满足度历史

## 文件结构

```
.
├── ALM.py              # 主程序
├── requirements.txt    # Python 依赖
├── .gitignore          # Git 忽略规则
└── README.md           # 本文件
```

## 许可证

MIT License
