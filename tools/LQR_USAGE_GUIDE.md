# 双Yaw云台LQR控制器使用指南
# Double Yaw Gimbal LQR Controller Usage Guide

## ✅ 已完成的修改

### 1. 更新的文件

| 文件 | 修改内容 | 状态 |
|------|---------|------|
| `tools/double_yaw_lqr_design.m` | MATLAB离线增益计算脚本 | ✅ 完成 |
| `tools/SIGN_CONVENTION.md` | 符号约定文档 | ✅ 完成 |
| `Modules/QDU-Robomaster/Gimbal/Doubleyaw.hpp` | LQR控制器实现 | ✅ 完成 |

### 2. 代码修改详情（Doubleyaw.hpp）

#### ① 增益矩阵和编译开关（Line 543-574）
```cpp
#define USE_YAW_LQR 0  // 0=PID, 1=LQR

#if USE_YAW_LQR
  static constexpr float YAW_LQR_K[2][4] = {
      {10.0f, 2.0f, 0.7f, 0.2f},   // PLACEHOLDER
      {-2.0f, 19.0f, -0.01f, 0.9f} // PLACEHOLDER
  };
  static constexpr float J_YAW_SMALL = 0.005505765f;
  static constexpr float J_YAW_BIG = 0.026494235f;
#endif
```

#### ② SolveYawLqr() 函数（Line 716-756）
```cpp
void SolveYawLqr(float& tau_big, float& tau_small,
                 const LibXR::CycleValue<float>& target_yaw) const
{
  // 状态向量: E = [actual - target]
  const float E[4] = {
      euler_.Yaw() - LibXR::CycleValue<float>(target_yaw),
      abs_angle_yaw_,
      motor_yaw_big_feedback_.omega,
      motor_yaw_feedback_.omega
  };
  
  // 控制律: u = -K * E
  tau_big = -(K[0][0]*E[0] + ... + K[0][3]*E[3]);
  tau_small = -(K[1][0]*E[0] + ... + K[1][3]*E[3]);
}
```

#### ③ Control() 函数修改（Line 475-520）
- 添加条件编译，实现PID/LQR运行时切换
- LQR模式：双轴同时控制
- PID模式：保持原有逻辑
- 单轴云台：自动降级为PID

---

## 📋 使用步骤

### 步骤1: 运行MATLAB计算增益矩阵

```matlab
% 在MATLAB中运行
cd('/Users/mac/Desktop/futuer/Double yaw pid/tools')
double_yaw_lqr_design
```

**输出**：
1. 控制台打印增益矩阵（C++格式）
2. 生成文件：
   - `lqr_gains.mat` - MATLAB数据
   - `YawLQR_Config.hpp` - C++头文件

**调整权重**（如需要）：
```matlab
% 编辑脚本 line 95-105
q1 = 100;   % 末端角误差权重 ↑ 更快跟踪
q2 = 10;    % 小轴回中权重   ↑ 更强回中
q3 = 1;     % 大轴角速度权重 ↑ 抑制振荡
q4 = 1;     % 小轴角速度权重 ↑ 抑制振荡
r1 = 0.1;   % 大轴力矩代价   ↑ 减小输出
r2 = 0.1;   % 小轴力矩代价   ↑ 减小输出
```

### 步骤2: 替换增益矩阵

**从MATLAB输出复制增益矩阵**：
```
static constexpr float YAW_LQR_K[2][4] = {
    {10.566783551095f, 2.394475048729f, 0.726472527078f, 0.192020697794f},
    {-2.046182857712f, 19.099807172959f, -0.005392996432f, 0.934672214170f},
};
```

**粘贴到 Doubleyaw.hpp（替换 Line 549-552 的占位值）**

### 步骤3: 启用LQR控制

修改 `Doubleyaw.hpp` Line 543：
```cpp
#define USE_YAW_LQR 1  // 改为 1 启用LQR
```

### 步骤4: 编译项目

```bash
cd "/Users/mac/Desktop/futuer/Double yaw pid"
cmake --preset debug && cmake --build --preset debug
```

### 步骤5: 烧录和测试

---

## 🧪 测试流程（重要！）

### ⚠️ 安全第一

**测试前准备**：
1. ✅ 确保云台处于安全位置（无障碍物）
2. ✅ 准备紧急停止按钮（SET_MODE_RELAX）
3. ✅ 首次测试时降低运动范围
4. ✅ 有人员监控，准备随时断电

### 阶段1: 符号验证（静态测试）

**目的**：验证力矩输出方向正确

1. **小增益测试**：将增益矩阵所有元素 × 0.1
   ```cpp
   static constexpr float YAW_LQR_K[2][4] = {
       {1.057f, 0.239f, 0.073f, 0.019f},  // × 0.1
       {-0.205f, 1.910f, -0.001f, 0.093f}
   };
   ```

2. **给定小幅度目标**（±5°）

3. **观察行为**：
   - ✅ **正确**：云台缓慢移动，误差逐渐减小
   - ❌ **错误**：云台反向运动或振荡增大 → **立即停止！符号错误**

### 阶段2: 响应特性测试

**增益设置**：0.3 × K_design

1. **阶跃响应**：±10° 目标跳变
   - 记录调节时间
   - 检查是否有超调
   - 观察振荡情况

2. **连续跟踪**：缓慢移动目标
   - 检查跟踪误差
   - 观察小轴是否保持回中

### 阶段3: 性能对比（实战测试）

**增益设置**：1.0 × K_design

**对比指标**：
| 指标 | PID | LQR | 备注 |
|------|-----|-----|------|
| 调节时间 (ms) | ___ | ___ | ±1° 误差带 |
| 超调量 (%) | ___ | ___ | 10° 阶跃 |
| 稳态误差 (°) | ___ | ___ | 静态目标 |
| 最大力矩 (N·m) | ___ | ___ | 功耗指标 |
| 小轴偏离 (°) | ___ | ___ | 回中性能 |

### 阶段4: 鲁棒性测试

1. **扰动抑制**：手动轻推云台
2. **目标快速切换**：模拟实战场景
3. **长时间运行**：检查稳定性

---

## 🔧 调试工具

### 添加调试输出（可选）

在 `Doubleyaw.hpp` 私有区域添加：
```cpp
#if USE_YAW_LQR && defined(DEBUG_LQR)
  volatile float debug_e_psi_ = 0.0f;
  volatile float debug_e_qs_ = 0.0f;
  volatile float debug_tau_big_ = 0.0f;
  volatile float debug_tau_small_ = 0.0f;
#endif
```

在 `SolveYawLqr()` 末尾添加：
```cpp
#ifdef DEBUG_LQR
  debug_e_psi_ = E[0];
  debug_e_qs_ = E[1];
  debug_tau_big_ = tau_big;
  debug_tau_small_ = tau_small;
#endif
```

**使用调试器监视这些变量**，实时观察状态和控制输出。

---

## 🚨 故障排除

### 问题1: 云台振荡

**原因**：增益过大

**解决**：
1. 增大R权重（减小增益）：`R = diag([1, 1])`
2. 重新运行MATLAB脚本
3. 替换增益矩阵

### 问题2: 响应慢/稳态误差大

**原因**：增益过小

**解决**：
1. 增大Q权重（增大增益）：`Q = diag([200, 20, 1, 1])`
2. 重新运行MATLAB脚本

### 问题3: 云台反向运动

**原因**：符号错误

**解决**：
1. **立即停止！**
2. 检查 `motor_yaw_feedback_.omega` 的物理意义
3. 参考 `tools/SIGN_CONVENTION.md`
4. 可能需要修改状态向量符号

### 问题4: 小轴不回中

**原因**：q2 权重太小

**解决**：
1. 增大 q2：`q2 = 50` 或 `100`
2. 重新计算增益

### 问题5: 编译错误

**常见原因**：
- 缺少 `#include <algorithm>` (如果使用 std::clamp)
- 条件编译块不匹配

---

## 📊 性能调优参考

### 权重矩阵经验值

| 应用场景 | Q 权重 | R 权重 | 特点 |
|---------|--------|--------|------|
| 快速响应 | [200, 20, 0.1, 0.1] | [0.01, 0.01] | 激进，大力矩 |
| 平衡方案 | [100, 10, 1, 1] | [0.1, 0.1] | 推荐起点 |
| 平滑控制 | [50, 5, 10, 10] | [1, 1] | 保守，小力矩 |
| 强回中 | [100, 100, 1, 1] | [0.1, 0.1] | 小轴快速回中 |

### LQR vs PID 切换时机

| 场景 | 推荐控制器 | 原因 |
|------|-----------|------|
| 快速跟踪 | LQR | 双轴协同，响应更快 |
| 节能模式 | PID | 控制输出更平滑 |
| 调试阶段 | PID | 参数直观，易于调整 |
| 生产环境 | LQR | 性能优化后更优 |

---

## 📝 检查清单

### 上线前检查

- [ ] MATLAB脚本成功运行，无警告
- [ ] 闭环极点全部在单位圆内
- [ ] 增益矩阵已替换（非占位值）
- [ ] 编译通过，无警告
- [ ] 符号验证测试通过
- [ ] 小增益测试无发散
- [ ] 实战场景测试通过
- [ ] 安全措施已部署

### 回退方案

如果LQR出现问题，立即回退：
```cpp
#define USE_YAW_LQR 0  // 改回 0
```

重新编译即可恢复PID控制，零风险。

---

## 📚 参考文档

1. **符号约定**：`tools/SIGN_CONVENTION.md`
2. **MATLAB脚本**：`tools/double_yaw_lqr_design.m`
3. **实现方案**：`tools/LQR_IMPLEMENTATION_PROPOSAL.cpp`

---

## 🎯 预期效果

**成功的LQR控制应该表现出**：
- ✅ 快速响应，调节时间 < PID
- ✅ 小轴保持回中（±2°以内）
- ✅ 双轴协同运动，无冲突
- ✅ 无振荡或快速收敛
- ✅ 稳态误差小（< 0.5°）

**如果效果不理想**：
1. 检查符号约定（最常见问题）
2. 调整Q、R权重重新计算
3. 考虑模型参数（惯量）是否准确

---

**祝测试顺利！有问题随时查阅文档或询问。**
