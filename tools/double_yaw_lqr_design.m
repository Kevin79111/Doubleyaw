%% 双Yaw云台LQR控制器设计
% Double Yaw Gimbal LQR Controller Design
%
% 功能：为双yaw轴云台机构设计离线LQR增益矩阵
% Function: Design offline LQR gain matrix for double-yaw gimbal mechanism
%
% 状态向量定义（方案B）：E = [actual - target]
% State vector definition (Scheme B): E = [actual - target]
%   E(1) = psi - psi_target：末端yaw角误差 (rad)
%   E(2) = qs：小轴关节角（相对大轴，target=0回中）(rad)
%   E(3) = qb_dot：大轴角速度 (rad/s)
%   E(4) = qs_dot：小轴相对角速度 (rad/s)
%
% 控制输入：u = [tau_b, tau_s]^T (N·m)
%
% 控制律（匹配 Doubleyaw.hpp Line 772-773）：
%   tau_big   = -K[0] * E  （负反馈）
%   tau_small = +K[1] * E  （正反馈，因电机物理方向相反）
%
% 物理映射（Doubleyaw.hpp Line 588-590）：
%   Small yaw: positive torque → Euler angle increases
%   Big yaw:   negative torque → Euler angle increases
%
% 作者：Claude Opus 5.5
% 日期：2024

clear; clc; close all;

%% ========== 物理参数 ==========

% 惯量参数（从 Doubleyaw.hpp）
J_s = 0.005505765;  % 小轴转动惯量 (kg·m^2)
J_b = 0.026494235;  % 大轴转动惯量 (kg·m^2)

% 控制周期
T = 0.002;  % 2ms 控制周期 (s)

fprintf('=== 物理参数 ===\n');
fprintf('小轴惯量 J_s = %.9f kg·m^2\n', J_s);
fprintf('大轴惯量 J_b = %.9f kg·m^2\n', J_b);
fprintf('控制周期 T = %.3f ms\n', T * 1000);
fprintf('\n');

%% ========== 连续时间状态空间模型 ==========

% 状态方程: E_dot = A * E + B * u
%
% 推导（方案B：E = actual - target，target固定）：
%   E(1)_dot = psi_dot - 0 = qb_dot + qs_dot
%   E(2)_dot = qs_dot - 0 = qs_dot
%   E(3)_dot = qb_ddot = -tau_b / J_b  （取反！因为代码中 tau_big = -K[0]*E）
%   E(4)_dot = qs_ddot = -tau_s / J_s  （取反！因为代码中 tau_small = +K[1]*E）
%
% 注意：实际代码中控制律（Doubleyaw.hpp Line 773-774）：
%       tau_big   = -K[0]*E    （负反馈）
%       tau_small = +K[1]*E    （正反馈）
%
% 为使标准LQR设计的 u = -K*E 对应这个控制律：
% 大轴：dlqr给出 u_big = -K_design[0]*E，代码中 tau_big = u_big = -K[0]*E
%       所以需要 B_big 使得 E_dot[3] = B_big * u_big
%       因为 u_big = -K[0]*E（代码形式）= dlqr的输入
%       所以 E_dot[3] = qb_ddot = -tau_big/J_b = -(-K[0]*E)/J_b = K[0]*E/J_b
%       而 B_big * u_big = B_big * (-K[0]*E) = -B_big*K[0]*E
%       为了相等：-B_big*K[0]*E = K[0]*E/J_b  →  B_big = -1/J_b
%
% 小轴：dlqr给出 u_small = -K_design[1]*E，代码中 tau_small = +K[1]*E
%       所以 u_small ≠ tau_small，需要 B_small = -1/J_s 使得 -(-K[1]*E) = +K[1]*E
%
% 矩阵形式（设计系统）：
%   | psi_dot  |   | 0  0  1   1 |   | psi  |   | 0         0    |
%   | qs_dot   | = | 0  0  0   1 | * | qs   | + |-1/J_b     0    | * u_design
%   | qb_ddot  |   | 0  0  0   0 |   | qb_d |   | 0        -1/J_s|
%   | qs_ddot  |   | 0  0  0   0 |   | qs_d |   |

A_c = [
    0, 0, 1, 1;
    0, 0, 0, 1;
    0, 0, 0, 0;
    0, 0, 0, 0
];

B_c = [
    0,         0;
    0,         0;
   -1/J_b,     0;      % 大轴取反（原来是 1/J_b）
    0,       -1/J_s
];

fprintf('=== 连续时间系统矩阵 ===\n');
fprintf('A_c =\n');
disp(A_c);
fprintf('B_c (对应大轴负反馈、小轴正反馈) =\n');
disp(B_c);

% 能控性检验
Co = ctrb(A_c, B_c);
rank_Co = rank(Co);
fprintf('能控性矩阵秩: %d (系统维数: %d)\n', rank_Co, size(A_c, 1));
if rank_Co == size(A_c, 1)
    fprintf('✓ 系统完全能控\n');
else
    warning('✗ 系统不完全能控！');
end
fprintf('\n');

%% ========== 离散化 ==========

% 使用零阶保持器（ZOH）离散化
sys_c = ss(A_c, B_c, eye(4), zeros(4, 2));
sys_d = c2d(sys_c, T, 'zoh');

A_d = sys_d.A;
B_d = sys_d.B;

fprintf('=== 离散时间系统矩阵（T=%.1fms）===\n', T*1000);
fprintf('A_d =\n');
disp(A_d);
fprintf('B_d =\n');
disp(B_d);

%% ========== LQR 权重矩阵设计 ==========

% 权重矩阵设计指南：
% Q 矩阵：状态误差权重（越大越重视该状态的调节）
%   q1：末端角误差权重 - 增大可提高跟踪精度
%   q2：小轴回中权重 - 增大可增强回中能力
%   q3：大轴角速度权重 - 增大可抑制大轴振荡
%   q4：小轴角速度权重 - 增大可抑制小轴振荡
%
% R 矩阵：控制输入代价（越大越节省控制力矩）
%   r1：大轴力矩代价
%   r2：小轴力矩代价

% 推荐起点（平衡方案）
q1 = 200;   % 末端角误差权重
q2 = 130;    % 小轴回中权重
q3 = 1;     % 大轴角速度权重
q4 = 1;     % 小轴角速度权重
r1 = 20;   % 大轴力矩代价
r2 = 5;   % 小轴力矩代价

Q = diag([q1, q2, q3, q4]);
R = diag([r1, r2]);

fprintf('=== LQR 权重矩阵 ===\n');
fprintf('Q = diag([%.1f, %.1f, %.1f, %.1f])\n', q1, q2, q3, q4);
fprintf('R = diag([%.2f, %.2f])\n', r1, r2);
fprintf('\n');

%% ========== 求解离散时间LQR ==========

% 求解 LQR
[K_design, S, e] = dlqr(A_d, B_d, Q, R);

% 转换为实际物理控制律的增益
% 标准LQR给出：u_design = -K_design*E
% 实际物理控制律：tau_big = -K_big*E, tau_small = +K_small*E
% 因为 B矩阵中大轴正常、小轴取反，所以：
%   K[0] = K_design(1,:)    （大轴，负反馈）
%   K[1] = K_design(2,:)    （小轴，正反馈）
K = K_design;

fprintf('=== LQR 增益矩阵 K（实际物理控制律）===\n');
fprintf('控制律：tau_big = -K[0]*E, tau_small = +K[1]*E\n');
fprintf('K =\n');
disp(K);

fprintf('闭环极点（离散时间）:\n');
for i = 1:length(e)
    fprintf('  λ_%d = %.6f (|λ| = %.6f)\n', i, e(i), abs(e(i)));
end

% 稳定性检查
max_pole_mag = max(abs(e));
fprintf('\n最大极点模值: %.6f\n', max_pole_mag);
if max_pole_mag < 1
    fprintf('✓ 闭环系统稳定（所有极点在单位圆内）\n');
else
    warning('✗ 闭环系统不稳定！');
end
fprintf('\n');

%% ========== 输出C++格式 ==========

fprintf('===== 复制以下内容到 Doubleyaw.hpp =====\n\n');
fprintf('// 替换 Doubleyaw.hpp YAW_LQR_K 定义\n');
fprintf('static constexpr float YAW_LQR_K[2][4] = {\n');
fprintf('    {%.12ff, %.12ff, %.12ff, %.12ff},  // K[0]: tau_big = -K[0]*E\n', ...
    K(1,1), K(1,2), K(1,3), K(1,4));
fprintf('    {%.12ff, %.12ff, %.12ff, %.12ff},  // K[1]: tau_small = +K[1]*E\n', ...
    K(2,1), K(2,2), K(2,3), K(2,4));
fprintf('};\n\n');

fprintf('// 控制律验证（匹配 Doubleyaw.hpp Line 773-774）:\n');
fprintf('// tau_big   = -(%.3f*e_psi + %.3f*e_qs + %.3f*qb_dot + %.3f*qs_dot)\n', ...
    K(1,1), K(1,2), K(1,3), K(1,4));
fprintf('// tau_small = +(%.3f*e_psi + %.3f*e_qs + %.3f*qb_dot + %.3f*qs_dot)\n', ...
    K(2,1), K(2,2), K(2,3), K(2,4));
fprintf('\n');

%% ========== 保存结果 ==========

% 保存为 .mat 文件
save('lqr_gains.mat', 'K', 'Q', 'R', 'A_d', 'B_d', 'e', 'J_s', 'J_b', 'T');
fprintf('增益矩阵已保存到: lqr_gains.mat\n');

% 生成C++头文件
fid = fopen('YawLQR_Config.hpp', 'w');
fprintf(fid, '#pragma once\n\n');
fprintf(fid, '// Auto-generated by double_yaw_lqr_design.m\n');
fprintf(fid, '// Date: %s\n\n', datestr(now));
fprintf(fid, '#define USE_YAW_LQR 0  // 0=PID, 1=LQR\n\n');
fprintf(fid, '#if USE_YAW_LQR\n');
fprintf(fid, '// LQR增益矩阵 (控制律: tau_big = -K[0]*E, tau_small = +K[1]*E)\n');
fprintf(fid, 'static constexpr float YAW_LQR_K[2][4] = {\n');
fprintf(fid, '    {%.12ff, %.12ff, %.12ff, %.12ff},  // K[0]\n', K(1,1), K(1,2), K(1,3), K(1,4));
fprintf(fid, '    {%.12ff, %.12ff, %.12ff, %.12ff},  // K[1]\n', K(2,1), K(2,2), K(2,3), K(2,4));
fprintf(fid, '};\n\n');
fprintf(fid, '// 物理参数\n');
fprintf(fid, 'static constexpr float J_YAW_SMALL = %.9ff;  // kg·m^2\n', J_s);
fprintf(fid, 'static constexpr float J_YAW_BIG = %.9ff;    // kg·m^2\n', J_b);
fprintf(fid, '#endif\n');
fclose(fid);
fprintf('C++配置已保存到: YawLQR_Config.hpp\n\n');

%% ========== 调参建议 ==========

fprintf('===== 调参建议 =====\n');
fprintf('如果响应太慢: 增大 Q 权重（特别是 q1）\n');
fprintf('如果振荡过大: 增大 R 权重或 q3/q4\n');
fprintf('如果小轴回中不够: 增大 q2\n');
fprintf('如果力矩输出过大: 增大 R 权重\n');
fprintf('\n');

fprintf('===== 完成 =====\n');
fprintf('脚本执行完成。请按照以下步骤继续：\n');
fprintf('1. 复制上面的 YAW_LQR_K 矩阵到 Doubleyaw.hpp\n');
fprintf('2. 修改 USE_YAW_LQR 为 1\n');
fprintf('3. 编译并测试\n');
fprintf('4. 参考 LQR_USAGE_GUIDE.md 进行测试\n');
