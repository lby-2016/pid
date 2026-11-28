% =========================================================
% 仿生扑翼机姿态控制系统验证脚本
% G(s) = 1 / (s(s+1)(s+3))
% 包含：根轨迹、阶跃响应、Bode图、理论指标计算
% =========================================================
clear; clc; close all;

%% 1. 参数输入
disp('===================================================');
disp('      仿生扑翼机 PID 控制验证工具（线性模式）');
disp('===================================================');
fprintf('对象固定为: G(s) = 1.0 / (s(s+1)(s+3))\n\n');

Kp = input('请输入 Kp (推荐 4.8, 网页默认 10.0): ');
Ki = input('请输入 Ki (推荐 0.3, 网页默认 0.3): ');
Kd = input('请输入 Kd (推荐 6.4, 网页默认 5.0): ');

%% 2. 建立传递函数模型
s = tf('s');
G = 1.0 / (s * (s + 1) * (s + 3));    % 被控对象（线性悬停）
C = Kp + Ki/s + Kd*s;                 % PID 控制器
L = G * C;                            % 开环传递函数
T = feedback(L, 1);                   % 闭环传递函数

%% 3. 计算并打印理论性能指标
info = stepinfo(T);
fprintf('\n================ 理论性能指标 ================\n');
fprintf('超调量 (Overshoot): %.2f %%\n', info.Overshoot);
fprintf('上升时间 (RiseTime): %.2f s\n', info.RiseTime);
fprintf('峰值时间 (PeakTime): %.2f s\n', info.PeakTime);
fprintf('调节时间 (SettlingTime, ±2%%): %.2f s\n', info.SettlingTime);
if Ki > 0
    fprintf('稳态误差 (ess): 0.000 (存在积分项 Ki)\n');
else
    fprintf('稳态误差 (ess): 与 Ki=0 有关，存在稳态误差\n');
end
fprintf('==============================================\n\n');

%% 4. 绘制三合一图像
figure('Name', 'MATLAB 自控仿真验证', 'Position', [100 100 1400 500]);

% 图1：根轨迹
subplot(1, 3, 1);
rlocus(L);
title('根轨迹 (Root Locus)');
grid on;

% 图2：阶跃响应
subplot(1, 3, 2);
step(T, 8); hold on;
plot([0 8], [1 1], 'y--', 'LineWidth', 1);
title(sprintf('闭环阶跃响应 (Kp=%.1f, Ki=%.1f, Kd=%.1f)', Kp, Ki, Kd));
grid on;

% 图3：Bode图
subplot(1, 3, 3);
bode(L, {0.1, 100});
title('Bode 图 (频域分析)');
grid on;

