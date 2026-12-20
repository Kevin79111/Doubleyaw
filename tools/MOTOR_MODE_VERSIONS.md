# 电机控制模式版本说明

## 当前版本：MODE_TORQUE（力矩控制）

所有电机使用力矩模式，控制器直接输出力矩值（N·m）。

## 备份版本：MODE_CURRENT（电流控制）

已保存在 git 历史中，可通过以下方式恢复：

```bash
cd Modules/QDU-Robomaster/Gimbal
git log --oneline -5  # 查看提交历史
# 找到 MODE_CURRENT 版本的 commit hash
git diff <commit_hash> Doubleyaw.hpp  # 查看差异
```

### MODE_CURRENT 版本关键代码

```cpp
// 转换因子（基于 GM6020）
constexpr float YAW_TORQUE_TO_CURRENT = 1.0f / 2.223f;
constexpr float PIT_TORQUE_TO_CURRENT = 1.0f / 2.223f;

// 电机命令
auto yaw_motor_cmd = Motor::MotorCmd({
    .mode = Motor::ControlMode::MODE_CURRENT,
    .velocity = out_yaw * YAW_TORQUE_TO_CURRENT
});
```

### 切换方法

**切换到 MODE_CURRENT**：
1. 修改 `.mode = MODE_CURRENT`
2. 修改 `.torque = out_xxx` → `.velocity = out_xxx * SCALE`
3. 添加转换因子常量

**切换回 MODE_TORQUE**：
1. 修改 `.mode = MODE_TORQUE`
2. 修改 `.velocity = out_xxx * SCALE` → `.torque = out_xxx`
3. 移除转换因子

---

**版本历史**：
- v1: MODE_TORQUE（原始版本）
- v2: MODE_CURRENT（电流控制，已测试）
- v3: MODE_TORQUE（当前版本，回退）
