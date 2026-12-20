# Gimbal 模块工具集
# Gimbal Module Tools

本目录包含双 Yaw 云台控制器设计、测试和配置的工具和文档。

This directory contains tools and documentation for double-yaw gimbal controller design, testing, and configuration.

---

## 📁 文件清单 / File List

### 🔧 MATLAB 工具

| 文件 | 说明 | 用途 |
|------|------|------|
| **double_yaw_lqr_design.m** | LQR 控制器设计脚本 | 离线计算 LQR 增益矩阵 |

**使用方法**：
```matlab
cd tools
double_yaw_lqr_design
```

**输出**：
- `lqr_gains.mat` - MATLAB 数据文件
- `YawLQR_Config.hpp` - C++ 配置头文件
- 控制台输出增益矩阵（C++ 格式）

---

### 📚 设计文档

| 文件 | 说明 |
|------|------|
| **SIGN_CONVENTION.md** | 符号约定（状态向量、力矩方向）|
| **LQR_IMPLEMENTATION_PROPOSAL.cpp** | LQR 实现参考代码 |

**关键内容**：
- 状态向量定义（方案B：actual - target）
- 力矩符号约定（正力矩 → 逆时针）
- 电机映射关系

---

### 📖 使用指南

| 文件 | 说明 |
|------|------|
| **LQR_USAGE_GUIDE.md** | LQR 完整使用指南 |
| **GM6020_MODE_SWITCH.md** | GM6020 电机模式切换 |
| **MOTOR_MODE_VERSIONS.md** | 电机模式版本说明 |
| **VERSION_MANAGEMENT.md** | PID/LQR 版本管理 |

**推荐阅读顺序**：
1. SIGN_CONVENTION.md（理解符号约定）
2. LQR_USAGE_GUIDE.md（了解完整流程）
3. 运行 double_yaw_lqr_design.m（生成增益）
4. VERSION_MANAGEMENT.md（版本切换）

---

## 🚀 快速开始 / Quick Start

### Step 1: 生成 LQR 增益矩阵

```matlab
% 在 MATLAB 中运行
cd('/path/to/Gimbal/tools')
double_yaw_lqr_design
```

### Step 2: 更新 Doubleyaw.hpp

复制 MATLAB 输出的增益矩阵到 `Doubleyaw.hpp` Line 549-552：

```cpp
static constexpr float YAW_LQR_K[2][4] = {
    {xxx, xxx, xxx, xxx},  // 从 MATLAB 复制
    {xxx, xxx, xxx, xxx},
};
```

### Step 3: 启用 LQR

修改 `Doubleyaw.hpp` Line 543：

```cpp
#define USE_YAW_LQR 1  // 从 0 改为 1
```

### Step 4: 编译测试

```bash
# 返回主项目目录
cd ../../../..

# 重新生成和编译
xrobot gen -c User/xrobot.yaml
cmake --build --preset debug
```

---

## ⚙️ 调参指南 / Tuning Guide

### LQR 权重矩阵调整

编辑 `double_yaw_lqr_design.m` Line 95-100：

```matlab
q1 = 100;   % 末端角误差权重 ↑ 更快跟踪
q2 = 10;    % 小轴回中权重   ↑ 更强回中
q3 = 1;     % 大轴角速度权重 ↑ 抑制振荡
q4 = 1;     % 小轴角速度权重 ↑ 抑制振荡
r1 = 0.1;   % 大轴力矩代价   ↑ 减小输出
r2 = 0.1;   % 小轴力矩代价   ↑ 减小输出
```

**调参建议**：

| 现象 | 解决方案 |
|------|---------|
| 响应太慢 | 增大 q1 (100 → 200) |
| 振荡过大 | 增大 q3, q4 或 r1, r2 |
| 小轴不回中 | 增大 q2 (10 → 50) |
| 力矩过大 | 增大 r1, r2 (0.1 → 1.0) |

---

## 🔄 版本管理 / Version Management

### 当前版本

查看 `VERSION_MANAGEMENT.md` 了解可用版本：

- **PID 版本**：传统串级 PID 控制（稳定）
- **LQR 版本**：状态反馈 LQR 控制（实验）

### 切换版本

```bash
cd /path/to/Gimbal

# 切换到 LQR
git checkout <lqr-commit-hash> -- Doubleyaw.hpp
git commit -m "switch: 启用 LQR"

# 切换回 PID
git checkout <pid-commit-hash> -- Doubleyaw.hpp
git commit -m "switch: 恢复 PID"
```

详见 `VERSION_MANAGEMENT.md`。

---

## 🧪 测试流程 / Testing

**安全第一！** 参考 `LQR_USAGE_GUIDE.md` 的测试流程：

1. ✅ 先用 0.1 倍增益测试
2. ✅ 验证符号正确（误差收敛）
3. ✅ 逐步增大增益
4. ✅ 对比 PID 性能

---

## 📊 电机控制模式 / Motor Control Modes

当前配置：**MODE_TORQUE**（力矩控制）

| 模式 | CAN ID | 数据范围 | 说明 |
|------|--------|----------|------|
| 电流控制 | 0x1FE/0x2FE | ±16384 | ±3A 电流 |
| 电压控制 | 0x1FF/0x2FF | ±25000 | PWM 占空比 |

详见 `GM6020_MODE_SWITCH.md`。

---

## 📮 技术支持 / Support

- **文档问题**：检查各个 `.md` 文件
- **调参问题**：参考 `LQR_USAGE_GUIDE.md` 调参部分
- **版本问题**：参考 `VERSION_MANAGEMENT.md`

---

## 📝 更新日志 / Changelog

### 2024-11-30
- ✅ 初始版本
- ✅ 添加 double_yaw_lqr_design.m
- ✅ 集成所有 LQR 相关文档
- ✅ 创建完整的工具链

---

**祝测试顺利！ / Happy Testing!** 🚀
