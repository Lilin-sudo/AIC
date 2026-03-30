# AIC: Advanced Optimization and Optimal Control Solver

高性能优化问题求解器开发项目。

## 目录

- [项目概述](#项目概述)
- [ADMM 算法详解](#admm-算法详解)
- [内点法详解](#内点法详解)
- [两种方法的对比](#两种方法的对比)
- [开发路线图](#开发路线图)

---

## 项目概述

### 项目背景

本项目旨在开发一个类似 acados 的高性能优化问题求解器，采用渐进式开发策略：

1. **第一阶段**：实现 QP 求解器
2. **第二阶段**：扩展到 NLP 求解
3. **第三阶段**：实现 MPC 功能

### 技术选型

- **核心语言**：C/C++（高性能计算）
- **上层接口**：Python（便于快速开发和测试）
- **线性代数底层**：BLASFEO + HPIPM
- **构建系统**：CMake

### 项目结构

```
AIC/
├── include/
│   ├── core/           # 核心类型和接口定义
│   ├── qp/             # QP 求解器
│   ├── nlp/            # NLP 求解器
│   └── mpc/            # MPC 求解器
├── src/
│   ├── qp/             # QP 实现
│   ├── nlp/            # NLP 实现
│   └── mpc/            # MPC 实现
├── external/           # 外部依赖
│   ├── blasfeo/        # 高性能线性代数
│   └── hpipm/          # 内点法 QP 求解器
└── interfaces/
    └── python/         # Python 绑定
```

---

## ADMM 算法详解

### 1. 算法解决的问题形式

ADMM（Alternating Direction Method of Multipliers，交替方向乘子法）主要用于求解可分离的凸优化问题：

$$
\min_{x,z} \quad f(x) + g(z) \quad \text{s.t.} \quad Ax + Bz = b
$$

其中：
- $f: \mathbb{R}^n \rightarrow \mathbb{R}$ 和 $g: \mathbb{R}^m \rightarrow \mathbb{R}$ 是凸函数
- $x \in \mathbb{R}^n$, $z \in \mathbb{R}^m$ 是优化变量
- $A \in \mathbb{R}^{p \times n}$, $B \in \mathbb{R}^{p \times m}$, $b \in \mathbb{R}^p$

### 2. 核心思想

ADMM 结合了两种经典方法的优点：

| 方法 | 优点 | 缺点 |
|------|------|------|
| **对偶上升法** | 可分解、并行化 | 收敛依赖严格凸条件 |
| **增广拉格朗日法** | 收敛性强、不依赖凸性 | 不可分解、难以并行 |

**增广拉格朗日函数：**

$$
L_\rho(x, z, y) = f(x) + g(z) + y^T(Ax + Bz - b) + \frac{\rho}{2}\|Ax + Bz - b\|_2^2
$$

其中：
- $y$ 是拉格朗日乘子（对偶变量）
- $\rho > 0$ 是惩罚参数
- 二次惩罚项 $\frac{\rho}{2}\|Ax + Bz - b\|_2^2$ 增强了算法的稳定性

### 3. 算法流程

```
初始化: x⁰, z⁰, y⁰, ρ > 0

重复以下步骤直到收敛:
    1. x-更新（固定 z 和 y）:
       x^{k+1} = argmin_x L_ρ(x, z^k, y^k)
    
    2. z-更新（固定 x 和 y）:
       z^{k+1} = argmin_z L_ρ(x^{k+1}, z, y^k)
    
    3. y-更新（乘子更新）:
       y^{k+1} = y^k + ρ(Ax^{k+1} + Bz^{k+1} - b)

直到满足收敛条件
```

### 4. 收敛条件

ADMM 的收敛通过以下条件判断：

**原始可行性残差：**

$$
r^k = Ax^{k} + Bz^{k} - b \rightarrow 0
$$

**对偶可行性残差：**

$$
s^k = \rho A^T B(z^{k} - z^{k-1}) \rightarrow 0
$$

**目标值收敛：**

$$
|f(x^k) - f(x^{k-1})| < \epsilon_{\text{abs}}, \quad |f(x^k) - f(x^{k-1})|/|f(x^{k-1})| < \epsilon_{\text{rel}}
$$

### 5. 在 QP 问题中的应用（OSQP）

OSQP 将标准 QP 问题：

$$
\min \frac{1}{2}x^TPx + q^Tx \quad \text{s.t.} \quad l \le Ax \le u
$$

转化为 ADMM 形式，通过引入辅助变量 $z = Ax$：

$$
\begin{aligned}
\min_{x,z} \quad & \frac{1}{2}x^TPx + q^Tx + I_{[l,u]}(z) \\
\text{s.t.} \quad & Ax - z = 0
\end{aligned}
$$

其中 $I_{[l,u]}(z)$ 是示性函数，当 $z \in [l,u]$ 时为 0，否则为 $+\infty$。

**ADMM 迭代简化为：**

1. **x-更新**：解线性系统 $(P + \sigma I)x = \ldots$
2. **z-更新**：投影到 box 约束 $[l, u]$
3. **y-更新**：更新乘子

### 6. 优点和缺点

| 优点 | 缺点 |
|------|------|
| 对稀疏问题效率高 | 收敛精度有限（不适合高精度需求） |
| 内存占用低 | 需要手动调参（ρ） |
| 易于并行化 | 非强凸时收敛较慢 |
| 适合嵌入式实时应用 | 对某些问题可能震荡 |
| 每步计算量小 | 需要较多迭代次数 |

### 7. 实用技巧

**惩罚参数 ρ 的选择：**

- 自适应调整：根据可行性残差和对偶残差的平衡
- 经验公式：$\rho = \rho_0 \cdot \text{scale}(P)/\text{scale}(A)$
- 常用范围：$10^{-3}$ 到 $10^3$

**加速技术：**

- 惯性项（over-relaxation）：$\alpha \in [1.5, 1.9]$
- 自适应正则化
- 热启动（warm start）

---

## 内点法详解

### 1. 算法解决的问题

内点法（Interior Point Method）主要用于带不等式约束的优化问题：

$$
\min f(x) \quad \text{s.t.} \quad g_i(x) \le 0, \quad i = 1, \ldots, m
$$

在 QP 场景下：

$$
\min \frac{1}{2}x^THx + c^Tx \quad \text{s.t.} \quad Ax = b, \quad l \le x \le u
$$

### 2. 核心思想：障碍函数法

将不等式约束转化为障碍项加入目标函数，避免直接穿越约束边界。

**对数障碍函数：**

$$
\phi(x) = -\sum_{i=1}^m \log(-g_i(x))
$$

特性：
- 当 $g_i(x) < 0$（严格可行）时，$\phi(x)$ 是有限值
- 当 $g_i(x) \to 0$（接近约束边界）时，$\phi(x) \to +\infty$

**带障碍的目标函数：**

$$
\min f(x) + \frac{1}{t} \phi(x)
$$

其中 $t > 0$ 控制障碍强度：
- $t$ 越大，障碍项影响越小，结果越接近原问题
- $t$ 越小，障碍项影响越大，解越接近可行域内部

### 3. 中心路径（Central Path）

对于每个 $t > 0$，存在唯一解 $x^*(t)$ 满足：

$$
\nabla f(x^*(t)) + \frac{1}{t} \nabla \phi(x^*(t)) = 0
$$

**中心路径**是所有点 $\{x^*(t) \mid t > 0\}$ 的集合。

关键性质：当 $t \to \infty$ 时，$x^*(t) \to x^*$（原问题最优解）。

### 4. 原始-对偶内点法

#### 4.1 KKT 条件

对于带 box 约束的 QP：

$$
\begin{aligned}
Hx + c + A^T\nu + y_l - y_u &= 0 \\
Ax - \sigma &= 0 \\
y_l \circ (x - l) &= \mu e \\
y_u \circ (u - x) &= \mu e \\
x > l, \quad u > x, \quad y_l > 0, \quad y_u > 0
\end{aligned}
$$

其中：
- $\nu$ 是等式约束的拉格朗日乘子
- $y_l, y_u$ 是不等式约束的乘子
- $\circ$ 表示 Hadamard 积（元素乘积）
- $\mu > 0$ 是障碍参数

#### 4.2 算法流程

```
初始化: x⁰, ν⁰, y_l⁰ > 0, y_u⁰ > 0, t = t⁰ > 0

外循环 while t > t_min:
    内循环（牛顿法求解带障碍的 KKT 系统）:
        1. 求解线性化的 KKT 系统得到 Δx, Δν, Δy_l, Δy_u
        2. 选择步长 α 确保正定性（x > l, u > x, y_l > 0, y_u > 0）
        3. 更新: x += αΔx, ν += αΔν, y_l += αΔy_l, y_u += αΔy_u
        4. 检查收敛条件
        
    t = t / θ  # 通常 θ ∈ [10, 50]，减小障碍参数
end
```

### 5. 关键实现技术

#### 5.1 Mehrotra 预测-校正

利用二阶信息加速收敛：

1. **预测步**：计算 affine direction
2. **校正步**：计算校正方向补偿非线性性

#### 5.2 自适应步长

根据当前点的位置和对偶间隙自动调整步长：

$$
\alpha = \min(0.9 \cdot \alpha_{\max}, 1)
$$

其中 $\alpha_{\max}$ 保证所有变量保持正定性。

#### 5.3 结构利用（HPIPM）

在 MPC 中利用问题的块稀疏结构：

- 状态转移约束的稀疏性
- 层次结构（树状 OCP）
-  condensing 技术：稀疏转密集

### 6. 优点和缺点

| 优点 | 缺点 |
|------|------|
| 收敛快速（牛顿法二阶收敛） | 每步需要求解大线性系统 |
| 精度高（可达 10⁻¹²） | 内存占用较大 |
| 适合中小规模问题 | 对病态问题敏感 |
| 理论成熟 | 实现复杂 |
| 迭代次数少且可预估 | 需要好的初始点 |

### 7. 与其他方法的对比

内点法 vs 活性集法：

| 特性 | 内点法 | 活性集法 |
|------|--------|----------|
| 迭代次数 | 10-50 次 | 数百~数千次 |
| 每次迭代代价 | 较高 | 较低 |
| 内存需求 | O(n²) | O(n²) |
| 对大规模问题 | 一般 | 困难 |
| 热启动效果 | 有限 | 效果好 |

---

## 两种方法的对比

### 算法特性对比

| 特性 | ADMM | 内点法 |
|------|------|--------|
| **收敛速度** | 线性收敛 | 牛顿法（二阶收敛） |
| **迭代次数** | 数百~数千次 | 10~50次 |
| **每步代价** | 解线性系统（较小） | 解线性系统（较大） |
| **内存需求** | 低 | 高 |
| **精度** | 10⁻⁴ ~ 10⁻⁶ | 10⁻⁸ ~ 10⁻¹² |
| **稀疏问题适应性** | 很好 | 一般（需结构化处理） |
| **实现难度** | 较低 | 较高 |

### 适用场景

| 场景 | 推荐方法 |
|------|----------|
| **嵌入式实时控制** | ADMM |
| **大规模稀疏 MPC** | ADMM |
| **高精度需求** | 内点法 |
| **中小规模密集问题** | 内点法 |
| **需要热启动** | 两者皆可，内点法效果有限 |
| **分布式优化** | ADMM |

### 实际选择建议

```
                    大规模/稀疏
                         │
         ADMM ◄──────────┼──────────► ADMM (with structure)
         │               │               │
         │               │               │
         ▼               ▼               ▼
    小规模          中等规模           大规模
     密集           稀疏/密集          稀疏
         │               │               │
         ▼               ▼               ▼
    内点法 ◄─────────────┼──────────► 内点法 (condensing)
                         │
                    高精度需求
```

---

## 开发路线图

### 阶段一：基础建设（2-3个月）

#### 1.1 线性代数层

```
┌─────────────────────────────────────────┐
│            Python 接口层                 │
├─────────────────────────────────────────┤
│            C 核心求解器                  │
├─────────────────────────────────────────┤
│     BLASFEO (高性能稠密/稀疏线性代数)     │
├─────────────────────────────────────────┤
│           底层: LAPACK/BLAS              │
└─────────────────────────────────────────┘
```

**任务：**
- 集成 BLASFEO
- 理解矩阵格式（PANELMAJ）
- 封装基础线性代数操作

#### 1.2 QP 求解器（第一版）

**推荐从 ADMM/OSQP 风格开始：**
- 算法简单、易于实现
- 对稀疏问题效率高
- 适合学习原理

**目标：** 实现一个可用的 ADMM-based QP 求解器

### 阶段二：QP 求解器完善（2-3个月）

#### 2.1 两种算法路线

| 算法 | 适用场景 | 实现难度 |
|------|----------|----------|
| **ADMM/OSQP** | 稀疏、大规模、嵌入式 | 简单 |
| **内点法/HPIPM** | 中小规模、实时 MPC | 复杂 |

#### 2.2 建议实现策略

```
实现顺序：
1. 首先实现 ADMM-based QP（作为学习）
2. 然后封装 HPIPM（生产级性能）

最终选择：
- 简单问题：ADMM
- 高性能需求：HPIPM
```

### 阶段三：NLP/MPC 求解器（3-6个月）

#### 3.1 SQP 框架

```python
for each SQP iteration:
    1. 线性化非线性约束 (一阶泰勒展开)
    2. 近似 Hessian (Gauss-Newton / 死锁)
    3. 求解 QP 子问题
    4. 更新解
    5. 检查收敛
```

#### 3.2 MPC 特殊处理

**Condensing vs Sparse：**

| 方法 | 优点 | 缺点 |
|------|------|------|
| **Condensing** | QP 求解简单 | 内存随 horizon 增长 |
| **Sparse QP** | 内存效率高 | QP 求解更复杂 |

#### 3.3 关键算法

| 技术 | 用途 |
|------|------|
| **Gauss-Newton** | 非线性最小二乘的 Hessian 近似 |
| **Exact Hessian** | 精确二阶信息（计算量大） |
| **Regularization** | 保证数值稳定性 |

### 阶段四：性能优化（持续）

#### 4.1 代码层面

- 内存预分配（避免动态分配）
- SIMD 指令优化
- 多线程/OpenMP 并行化

#### 4.2 算法层面

- 热启动（warm start）
- 超参数自适应调整
- early termination
- 迭代细化

### 推荐项目结构

```
AIC/
├── include/
│   ├── core/
│   │   ├── types.h          # 类型定义
│   │   ├── memory.h         # 内存管理
│   │   ├── qp_solver.h     # QP 求解器接口
│   │   └── nlp_solver.h    # NLP 求解器接口
│   ├── solvers/
│   │   ├── admm_qp.h       # ADMM QP 实现
│   │   ├── sqp.h           # SQP NLP
│   │   └── mpc.h           # MPC 封装
│   └── interfaces/
│       └── python/          # Python 绑定
├── src/
│   ├── linear_algebra/      # 自定义线性代数（如需）
│   ├── qp/                  # QP 求解器
│   └── nlp/                 # SQP/NLP
├── external/
│   ├── blasfeo/             # 外部依赖
│   └── hpipm/               # 或直接封装
├── examples/
│   ├── basic_qp.c
│   └── mpc_pendulum.py
└── tests/
    ├── test_qp.c
    └── test_mpc.c
```

### 学习资源推荐

**论文：**
- OSQP: "OSQP: An Operator Splitting Solver for Quadratic Programs"
- HPIPM: "HPIPM: a high-performance interior-point method solver for predictive control"

**书籍：**
- Nocedal & Wright《Numerical Optimization》
- Rawlings《Model Predictive Control》

**参考项目：**
- acados: https://github.com/acados/acados
- OSQP: https://github.com/osqp/osqp
- HPIPM: https://github.com/giaf/hpipm

---

## 附录：数学公式汇总

### ADMM 更新公式

$$
\begin{aligned}
x^{k+1} &= \arg\min_x \left( f(x) + \frac{\rho}{2}\|Ax - (b - Bz^k + \frac{y^k}{\rho})\|^2 \right) \\
z^{k+1} &= \arg\min_z \left( g(z) + \frac{\rho}{2}\|Bz - (b - Ax^{k+1} + \frac{y^k}{\rho})\|^2 \right) \\
y^{k+1} &= y^k + \rho(Ax^{k+1} + Bz^{k+1} - b)
\end{aligned}
$$

### 内点法中心路径条件

$$
\begin{aligned}
\nabla f(x) + \nabla g(x)^T \nu &= 0 \\
g(x) + s &= 0 \\
S \Lambda e &= \mu e \\
s, \nu, \Lambda &> 0
\end{aligned}
$$

其中 $S = \text{diag}(s)$, $\Lambda = \text{diag}(\lambda)$。

---

*最后更新：2026年3月*
