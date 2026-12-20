# Gimbal 模块版本管理指南

## 📦 可用版本

### 当前版本：纯 PID 控制
- **Commit**: `eccaefc`
- **分支**: `pid`
- **特点**: 传统串级 PID + 惯量前馈控制
- **状态**: 生产就绪 ✓

### LQR 完整版本
- **Commit**: `7a8e7c2`
- **分支**: `pid`
- **特点**: 
  - 双 yaw LQR 状态反馈控制
  - MODE_TORQUE 力矩控制
  - 电流控制协议验证完成
  - 状态向量方案B（actual - target）
  - 编译开关 USE_YAW_LQR（默认关闭）
- **状态**: 开发版本，增益矩阵待调试

### LQR 初始版本
- **Commit**: `ec10423`
- **分支**: `pid`
- **特点**: LQR 基础实现
- **状态**: 已被 7a8e7c2 改进

## 🔄 版本切换命令

### 切换到 LQR 版本
```bash
cd Modules/QDU-Robomaster/Gimbal

# 方法1: 直接切换（推荐）
git checkout 7a8e7c2 -- Doubleyaw.hpp
git commit -m "switch: 切换到 LQR 控制版本"

# 方法2: 查看差异后再决定
git diff eccaefc 7a8e7c2 Doubleyaw.hpp
git checkout 7a8e7c2 -- Doubleyaw.hpp
```

### 切换回 PID 版本
```bash
cd Modules/QDU-Robomaster/Gimbal

# 恢复到当前 PID 版本
git checkout eccaefc -- Doubleyaw.hpp
git commit -m "switch: 恢复到纯 PID 版本"

# 或者直接回到 HEAD
git checkout HEAD -- Doubleyaw.hpp
```

### 更新主项目 xrobot.lock
切换版本后，需要更新主项目的 xrobot.lock：

```bash
# 查看当前 Gimbal 的 commit
cd Modules/QDU-Robomaster/Gimbal
git rev-parse HEAD

# 编辑主项目 xrobot.lock
cd ../../..
# 修改 QDU-Robomaster/Gimbal 的 commit 字段为上面的 hash

# 重新生成
xrobot gen -c User/RobotConfig/hero.yaml
```

## 📋 版本特性对比

| 特性 | PID 版本 | LQR 版本 |
|------|---------|---------|
| **控制算法** | 串级 PID + 前馈 | 状态反馈 LQR |
| **代码复杂度** | 简单 | 中等 |
| **调参难度** | 中等（6个PID参数） | 低（2个权重矩阵Q、R） |
| **理论基础** | 经典控制 | 最优控制 |
| **动态性能** | 良好 | 理论最优 |
| **鲁棒性** | 依赖调参 | 依赖模型精度 |
| **电机模式** | MODE_TORQUE | MODE_TORQUE |
| **状态** | 生产就绪 | 需测试调试 |

## 🚀 使用 LQR 版本的完整流程

### Step 1: 切换到 LQR 版本
```bash
cd Modules/QDU-Robomaster/Gimbal
git checkout 7a8e7c2 -- Doubleyaw.hpp
git commit -m "switch: 启用 LQR 控制版本"
```

### Step 2: 生成增益矩阵
```matlab
cd tools
double_yaw_lqr_design
```

### Step 3: 替换增益矩阵
复制 MATLAB 输出，替换 `Doubleyaw.hpp` Line 549-552

### Step 4: 启用 LQR
修改 `Doubleyaw.hpp` Line 543：
```cpp
#define USE_YAW_LQR 1  // 从 0 改为 1
```

### Step 5: 编译测试
```bash
xrobot gen -c User/RobotConfig/hero.yaml
tools/build.sh -c User/RobotConfig/hero.yaml -p debug
```

### Step 6: 安全测试
参考 `tools/LQR_USAGE_GUIDE.md`

## 🔧 故障恢复

### 如果 LQR 测试失败
```bash
# 立即切换回 PID 版本
cd Modules/QDU-Robomaster/Gimbal
git checkout eccaefc -- Doubleyaw.hpp
git commit -m "rollback: LQR 测试失败，恢复 PID"

# 更新主项目
cd ../../..
# 修改 xrobot.lock 中 Gimbal 的 commit 为 eccaefc
xrobot gen -c User/RobotConfig/hero.yaml
```

### 查看版本历史
```bash
cd Modules/QDU-Robomaster/Gimbal
git log --oneline --graph -10
```

## 📚 相关文档

- **LQR 使用指南**: `tools/LQR_USAGE_GUIDE.md`
- **符号约定**: `tools/SIGN_CONVENTION.md`
- **电机模式切换**: `tools/GM6020_MODE_SWITCH.md`
- **MATLAB 脚本**: `tools/double_yaw_lqr_design.m`

## 🎯 推荐工作流程

### 日常开发（使用 PID）
```
eccaefc (当前) → 修改 → 测试 → 提交
```

### LQR 测试（切换版本）
```
eccaefc → 切换到 7a8e7c2 → 调试 LQR → 测试 → 决定是否合并
```

### 生产部署
```
使用经过充分测试的版本（当前为 eccaefc PID 版本）
```

---

**当前状态**: 已回退到纯 PID 版本（eccaefc），LQR 版本安全保存在 7a8e7c2
