%% run_integral_augmented_v6.m
% 4 阶积分增广状态反馈控制：标称阶跃跟踪 + 常值输入扰动抑制对比（黑白打印友好）
% 环境：MATLAB R2022a + Control System Toolbox
clear; clc; close all;

outRoot = fullfile(fileparts(mfilename('fullpath')), 'outputs_v7');
figDir  = fullfile(outRoot, 'figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end

% 1. 原始 3 阶主模型
A = [0 0 0; 12.5 -12.5 0; 0 5 -5];
B = [1.2; 0; 0];
C = [0 0 1];
D = 0;

% 原单位负反馈闭环与 3 阶状态反馈（含前馈 N=24）
sys_uf = ss(A - B*C, B, C, D);
k_sf   = place(A, B, [-10, -12, -15]);
N_ff   = -1 / (C * ((A - B*k_sf) \ B));      % 精确等于 24
sys_ff = ss(A - B*k_sf, B*N_ff, C, D);

% 2. 4 阶积分增广模型
A_bar = [A, zeros(3,1); -C, 0];
B_bar = [B; 0];
Qc_bar = ctrb(A_bar, B_bar);
rank_Qc_bar = rank(Qc_bar);
det_Qc_bar  = det(Qc_bar);

p_int = [-10, -12, -15, -18];
K_aug = place(A_bar, B_bar, p_int);
kx    = K_aug(1:3);
ki    = -K_aug(4);

A_cl_int = [A - B*kx, B*ki; -C, 0];
B_cl_int = [zeros(3,1); 1];
C_cl_int = [C, 0];
sys_int  = ss(A_cl_int, B_cl_int, C_cl_int, 0);
eig_cl_int = eig(A_cl_int);

% 3. 标称单位阶跃性能指标
t_nom = linspace(0, 4.0, 8001)';
y_uf  = step(sys_uf,  t_nom);
y_ff  = step(sys_ff,  t_nom);
y_int = step(sys_int, t_nom);

info_int_2 = stepinfo(y_int, t_nom, 1.0, 'SettlingTimeThreshold', 0.02);
info_int_5 = stepinfo(y_int, t_nom, 1.0, 'SettlingTimeThreshold', 0.05);

% 4. 常值输入扰动抑制对比（r=1 rad，t=2.0 s 注入 d=2.0 A 阶跃扰动）
t_dist = linspace(0, 4.5, 9001)';
r_sig  = ones(size(t_dist));
d_sig  = 2.0 * (t_dist >= 2.0);
U_in   = [r_sig, d_sig];

sys_ff_dist  = ss(A - B*k_sf, [B*N_ff, B], C, [0, 0]);
sys_int_dist = ss(A_cl_int, [B_cl_int, [B; 0]], C_cl_int, [0, 0]);

y_ff_dist  = lsim(sys_ff_dist,  U_in, t_dist);
y_int_dist = lsim(sys_int_dist, U_in, t_dist);

idx_after = t_dist >= 2.0;
peak_dev_int = max(abs(y_int_dist(idx_after) - 1.0));
ess_ff_dist  = abs(y_ff_dist(end)  - 1.0);
ess_int_dist = abs(y_int_dist(end) - 1.0);

fprintf('rank(Qc_bar)=%d, det(Qc_bar)=%.2f\n', rank_Qc_bar, det_Qc_bar);
fprintf('kx = [%.6f, %.6f, %.6f], ki = %.6f\n', kx(1), kx(2), kx(3), ki);
fprintf('Integral Nominal: tr=%.4f s, OS=%.2f%%, ts2=%.4f s, ts5=%.4f s, yss=%.6f\n', ...
    info_int_2.RiseTime, info_int_2.Overshoot, info_int_2.SettlingTime, info_int_5.SettlingTime, y_int(end));
fprintf('Disturbance (d=2A @2s): FF y(4.5)=%.6f (|ess|=%.6f), INT peak_dev=%.6f, y(4.5)=%.6f (|ess|=%.2e)\n', ...
    y_ff_dist(end), ess_ff_dist, peak_dev_int, y_int_dist(end), ess_int_dist);

% 5. 黑白打印友好双子图
C_BLACK = [0.00, 0.00, 0.00];
C_DARK  = [0.35, 0.35, 0.35];
C_MID   = [0.55, 0.55, 0.55];
C_LIGHT = [0.72, 0.72, 0.72];
mk = @(n, k) 1:max(1, round(n / k)):n;

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1180, 540]);
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
n1 = numel(t_nom);
plot(t_nom, y_uf, '-o', 'Color', C_BLACK, 'LineWidth', 1.9, ...
    'MarkerSize', 4.2, 'MarkerIndices', mk(n1, 15), 'MarkerFaceColor', 'none'); hold on;
plot(t_nom, y_ff, '-.s', 'Color', C_MID, 'LineWidth', 1.7, ...
    'MarkerSize', 4.2, 'MarkerIndices', mk(n1, 17), 'MarkerFaceColor', C_MID);
plot(t_nom, y_int, '--^', 'Color', C_DARK, 'LineWidth', 1.8, ...
    'MarkerSize', 4.2, 'MarkerIndices', mk(n1, 19), 'MarkerFaceColor', 'none');
yline(1.0, ':', 'Color', C_LIGHT, 'LineWidth', 1.1);
grid on; box on;
xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
title('(a) 标称单位阶跃响应对比');
legend({'单位负反馈原系统', '前馈补偿 u=-kx+24r', '积分增广 u=-k_x x+k_i\xi', '参考输入 r=1'}, ...
    'Location', 'southeast');
ylim([-0.05, 1.15]);

nexttile;
n2 = numel(t_dist);
plot(t_dist, y_ff_dist, '-.s', 'Color', C_MID, 'LineWidth', 1.7, ...
    'MarkerSize', 4.2, 'MarkerIndices', mk(n2, 18), 'MarkerFaceColor', C_MID); hold on;
plot(t_dist, y_int_dist, '--^', 'Color', C_DARK, 'LineWidth', 1.8, ...
    'MarkerSize', 4.2, 'MarkerIndices', mk(n2, 20), 'MarkerFaceColor', 'none');
yline(1.0, ':', 'Color', C_LIGHT, 'LineWidth', 1.1);
xline(2.0, ':', 'Color', C_BLACK, 'LineWidth', 1.2);
text(2.04, 0.712, 't=2.0 s 注入 d=2.0 A', 'FontSize', 8.5, 'Color', C_BLACK);

% —— 前馈补偿：输出偏移（e = r - y，故有符号误差为 -0.0833 rad）
[~, i_pk_ff] = max(y_ff_dist);
text(2.06, 1.104, sprintf('输出偏移 +%.4f rad（稳态误差幅值 %.4f rad）', ess_ff_dist, ess_ff_dist), ...
    'FontSize', 8, 'Color', C_BLACK, 'HorizontalAlignment', 'left');
plot([2.10, 2.70], [1.098, 1.086], '-', 'Color', C_BLACK, 'LineWidth', 0.8);
plot(2.74, 1.0857, 'o', 'Color', C_BLACK, 'MarkerFaceColor', C_BLACK, 'MarkerSize', 3.6);

% —— 积分增广：峰值偏离并恢复无静差
[~, i_pk_int] = max(abs(y_int_dist(idx_after) - 1.0));
t_pk_int = t_dist(idx_after);
t_pk_int = t_pk_int(i_pk_int);
text(2.46, 0.905, sprintf('峰值偏离 %.4f rad 后恢复无静差', peak_dev_int), ...
    'FontSize', 8.5, 'Color', C_BLACK, 'HorizontalAlignment', 'left');
plot([2.44, t_pk_int + 0.06], [0.900, 1.0 + peak_dev_int - 0.004], '-', 'Color', C_BLACK, 'LineWidth', 0.8);
plot(t_pk_int, 1.0 + peak_dev_int, 'o', 'Color', C_BLACK, 'MarkerFaceColor', C_BLACK, 'MarkerSize', 3.6);

grid on; box on;
xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
title('(b) 常值输入扰动抑制对比（d=2.0 A）');
legend({'前馈补偿 u=-kx+24r', '积分增广 u=-k_x x+k_i\xi', '参考输入 r=1', '扰动切入时刻'}, ...
    'Location', 'northwest');
ylim([0.70, 1.12]);

exportgraphics(fig, fullfile(figDir, 'fig_5_4_integral_vs_feedforward_v7.png'), 'Resolution', 300);
fprintf('FIG_OK=%s\n', fullfile(figDir, 'fig_5_4_integral_vs_feedforward_v7.png'));

% 6. 结果落盘
S = struct();
S.rank_Qc_bar = rank_Qc_bar;
S.det_Qc_bar = det_Qc_bar;
S.kx = kx(:)';
S.ki = ki;
S.eig_cl_int = eig_cl_int(:).';
S.tr = info_int_2.RiseTime;
S.os = info_int_2.Overshoot;
S.ts2 = info_int_2.SettlingTime;
S.ts5 = info_int_5.SettlingTime;
S.yss = y_int(end);
S.ess_nom = abs(y_int(end) - 1.0);
S.ff_y_end = y_ff_dist(end);
S.ff_ess_dist = ess_ff_dist;
S.int_peak_dev = peak_dev_int;
S.int_y_end = y_int_dist(end);
S.int_ess_dist = ess_int_dist;
S.N_ff = N_ff;
fid = fopen(fullfile(outRoot, 'integral_augmented_v7.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', jsonencode(S, 'PrettyPrint', true));
fclose(fid);
fprintf('INTEGRAL_AUGMENTED_V7=PASS\n');
