function results = run_main(outputRoot)
% RUN_MAIN
% 自动控制原理课程设计——随动控制系统 教学仿真主脚本
%
% 环境要求：
%   - MATLAB R2022a 及以上
%   - Control System Toolbox（必需）
%   - Simulink（可选，由同目录 build_simulink_models_v3.m 独立运行）
%
% 核心功能（单文件可独立运行，全部图表数据源自同一套可追溯计算）：
%   1) 参数定义、3 阶主模型建立与 4 阶完整模型简化误差灵敏度校核（图 A）
%   2) 可控性与可观测性矩阵、行列式与秩判定（表 2-1）
%   3) 状态反馈极点配置、复平面极点分布图（图 B）、绝对阶跃对比（图 3-3）、
%      归一化动态响应与绝对参考跟踪误差对比（图 C）及前馈补偿 u=-kx+24r 扩展验证
%   4) 全维状态观测器设计、观测误差三分量曲线（图 4-2）与 2-范数线性/半对数收敛图（图 D，
%      按“严格持续满足阈值”计算收敛时刻）
%   5) 6 阶观测器-状态反馈闭环综合、直接 vs 观测器对比（图 5-1）、真实状态与估计状态对比（图 E）、
%      单位负反馈 vs 状态反馈稳态误差对比（图 5-3，表 5-1）
%   6) 导出全部 300 dpi PNG + SVG 矢量图、CSV 表格、复数安全 JSON、TXT 汇总与运行日志

    if nargin < 1 || isempty(outputRoot)
        thisDir = fileparts(mfilename('fullpath'));
        outputRoot = fullfile(fileparts(thisDir), 'outputs_v3');
    end

    figDir = fullfile(outputRoot, 'figures');
    svgDir = fullfile(outputRoot, 'figures_svg');
    tblDir = fullfile(outputRoot, 'tables');
    if ~exist(figDir, 'dir'), mkdir(figDir); end
    if ~exist(svgDir, 'dir'), mkdir(svgDir); end
    if ~exist(tblDir, 'dir'), mkdir(tblDir); end

    logPath = fullfile(outputRoot, 'run_log_v3.txt');
    logFid = fopen(logPath, 'w', 'n', 'UTF-8');
    cleanupObj = onCleanup(@() safeClose(logFid));

    try
        logMsg(logFid, '=== 启动 run_main ===');
        logMsg(logFid, sprintf('MATLAB 版本: %s', version));
        if ~license('test', 'Control_Toolbox')
            error('缺少 Control System Toolbox 许可，无法运行本脚本。');
        end
        logMsg(logFid, '工具箱检查: Control System Toolbox = OK');

        % 统一学术配色与排版样式
        fontName = pickChineseFont();
        set(0, 'DefaultAxesFontName', fontName);
        set(0, 'DefaultTextFontName', fontName);
        set(0, 'DefaultAxesFontSize', 10.5);
        set(0, 'DefaultLineLineWidth', 1.9);
        set(0, 'DefaultAxesGridAlpha', 0.22);

        C_NAVY   = [0.106, 0.310, 0.447];  % #1B4F72 主色（单位负反馈 / 真实状态 / 3阶）
        C_RED    = [0.753, 0.224, 0.169];  % #C0392B 强调色（状态反馈 / 4阶 / 偏差）
        C_GREEN  = [0.118, 0.518, 0.286];  % #1E8449 辅助色（前馈补偿 / 零误差重合 / x3）
        C_PURPLE = [0.424, 0.204, 0.514];  % #6C3483 观测器色
        C_GRAY   = [0.380, 0.420, 0.460];  % #616B75 辅助线

        %% ======================== 1. 参数定义与模型建立 ========================
        Km = 1.2;    % 液压伺服马达增益, rad/(A*s)
        Tt = 0.08;   % 传动机构时间常数, s
        Tl = 0.20;   % 负载时间常数, s
        Ts = 0.03;   % 姿态传感器时间常数, s（主模型中取 Gs(s)≈1，保留用于4阶灵敏度校核）

        A = [ 0,      0,      0;
              1/Tt,  -1/Tt,   0;
              0,      1/Tl,  -1/Tl ];
        B = [Km; 0; 0];
        C = [0, 0, 1];
        D = 0;
        n = size(A, 1);

        p_cl  = [-10, -12, -15];
        p_obs = [-30, -36, -45];
        e0    = [0.15; 0.10; 0.05];  % 初始状态估计偏差 e(0)=x(0)-x_hat(0), rad

        t_long  = linspace(0, 6.0, 12001)';   % 0.0005 s 步长，用于稳态与 4 阶对比
        t_plot4 = linspace(0, 4.0, 8001)';    % 0~4 s 绘图区间
        t_short = linspace(0, 1.2, 2401)';    % 0~1.2 s 状态反馈与观测器闭环区间
        t_obs   = linspace(0, 0.35, 3501)';   % 0.0001 s 步长，高精度观测误差收敛判定

        sys_open = ss(A, B, C, D);
        eig_open = sort(real(eig(A)));

        % 4 阶完整对象 vs 3 阶简化对象（单位负反馈结构下灵敏度核对）
        s = tf('s');
        G3 = (Km / s) * (1 / (Tt*s + 1)) * (1 / (Tl*s + 1));
        G4 = G3 * (1 / (Ts*s + 1));
        G3_cl = feedback(G3, 1);
        G4_cl = feedback(G4, 1);

        bw_3rd = bandwidth(G3_cl);
        [mag_s, phase_s] = bode(tf(1, [Ts, 1]), bw_3rd);
        mag_s = squeeze(mag_s);
        phase_s = squeeze(phase_s);

        [y3_long, ~] = step(G3_cl, t_long);
        [y4_long, ~] = step(G4_cl, t_long);
        diff_4vs3 = y4_long - y3_long;
        [max_abs_4vs3, idx_4vs3] = max(abs(diff_4vs3));
        t_4vs3_peak = t_long(idx_4vs3);

        info_3rd = stepinfo(y3_long, t_long, 1.0, 'SettlingTimeThreshold', 0.02);
        info_4th = stepinfo(y4_long, t_long, 1.0, 'SettlingTimeThreshold', 0.02);
        y3_at_4s = y3_long(find(t_long >= 4.0, 1, 'first'));
        y4_at_4s = y4_long(find(t_long >= 4.0, 1, 'first'));

        logMsg(logFid, sprintf('1) 4阶->3阶对比: tr %.4fs->%.4fs, ts(2%%) %.4fs->%.4fs, max|y4-y3|=%.5f rad (%.3f deg) @ %.4fs', ...
            info_4th.RiseTime, info_3rd.RiseTime, info_4th.SettlingTime, info_3rd.SettlingTime, ...
            max_abs_4vs3, rad2deg(max_abs_4vs3), t_4vs3_peak));

        %% ======================== 2. 可控性与可观测性 ==========================
        Qc = ctrb(A, B);
        Qo = obsv(A, C);
        rank_Qc = rank(Qc); det_Qc = det(Qc);
        rank_Qo = rank(Qo); det_Qo = det(Qo);
        assert(rank_Qc == n && rank_Qo == n, '系统不满足完全可控或完全可观！');
        logMsg(logFid, sprintf('2) rank(Qc)=%d, det(Qc)=%.2f; rank(Qo)=%d, det(Qo)=%.2f', rank_Qc, det_Qc, rank_Qo, det_Qo));

        %% ======================== 3. 状态反馈极点配置与前馈扩展验证 ============
        K_place = place(A, B, p_cl);
        K_acker = acker(A, B, p_cl);
        K = K_place;
        K_diff = max(abs(K_place - K_acker));

        Acl = A - B * K;
        eig_cl = sort(real(eig(Acl)));
        assert(max(abs(eig_cl - sort(p_cl(:)))) < 1e-8, '状态反馈闭环极点核对失败！');

        y_ss_sf = -C * (Acl \ B);
        e_ss_sf = 1.0 - y_ss_sf;

        % 扩展验证：前馈增益补偿 u = -K*x + N*r，其中 N = -1 / (C*Acl^-1*B) = 24
        N_ff = -1.0 / (C * (Acl \ B));
        sys_sf_ff = ss(Acl, B * N_ff, C, D);
        y_ss_ff = -C * (Acl \ (B * N_ff));
        e_ss_ff = 1.0 - y_ss_ff;
        if abs(y_ss_ff - 1.0) < 1e-12, y_ss_ff = 1.0; end
        if abs(e_ss_ff) < 1e-12, e_ss_ff = 0.0; end

        % 原系统（单位负反馈闭环）与直接状态反馈闭环
        A_uf = A - B * C;
        sys_uf = ss(A_uf, B, C, D);
        eig_uf = eig(A_uf);
        y_ss_uf = -C * (A_uf \ B);
        e_ss_uf = 1.0 - y_ss_uf;

        sys_sf = ss(Acl, B, C, D);

        [y_uf_p4, ~] = step(sys_uf, t_plot4);
        [y_sf_p4, ~] = step(sys_sf, t_plot4);
        [y_ff_p4, ~] = step(sys_sf_ff, t_plot4);

        [y_sf_short, ~] = step(sys_sf, t_short);
        [y_ff_short, ~] = step(sys_sf_ff, t_short);

        info_uf_2pct = stepinfo(y3_long, t_long, y_ss_uf, 'SettlingTimeThreshold', 0.02);
        info_uf_5pct = stepinfo(y3_long, t_long, y_ss_uf, 'SettlingTimeThreshold', 0.05);
        info_sf_2pct = stepinfo(y_sf_short, t_short, y_ss_sf, 'SettlingTimeThreshold', 0.02);
        info_sf_5pct = stepinfo(y_sf_short, t_short, y_ss_sf, 'SettlingTimeThreshold', 0.05);
        info_ff_2pct = stepinfo(y_ff_short, t_short, y_ss_ff, 'SettlingTimeThreshold', 0.02);

        logMsg(logFid, sprintf('3) K=[%.6f, %.6f, %.6f], N_ff=%.6f, y_ss_sf=%.6f, y_ss_ff=%.6f', ...
            K(1), K(2), K(3), N_ff, y_ss_sf, y_ss_ff));

        %% ======================== 4. 全维状态观测器（严格持续收敛判据） ========
        H_place = place(A', C', p_obs)';
        H_acker = acker(A', C', p_obs)';
        H = H_place;
        H_diff = max(abs(H_place - H_acker));

        A_obs = A - H * C;
        eig_obs = sort(real(eig(A_obs)));
        assert(max(abs(eig_obs - sort(p_obs(:)))) < 1e-8, '观测器极点核对失败！');

        sys_err = ss(A_obs, zeros(n, 1), eye(n), zeros(n, 1));
        [e_hist, ~] = initial(sys_err, e0, t_obs);
        e_norm = vecnorm(e_hist, 2, 2);

        % 严格持续满足阈值判定：找到最后一次 > threshold 的索引，其后一点即为严格收敛时刻
        thresh = 1e-3;
        idx_first = find(e_norm <= thresh, 1, 'first');
        idx_last_above = find(e_norm > thresh, 1, 'last');
        t_obs_first = t_obs(idx_first);
        if isempty(idx_last_above)
            t_obs_sustained = 0;
        elseif idx_last_above >= numel(t_obs)
            t_obs_sustained = NaN;
        else
            t_obs_sustained = t_obs(idx_last_above + 1);
        end
        [e_norm_peak, idx_en_pk] = max(e_norm);
        t_en_pk = t_obs(idx_en_pk);

        logMsg(logFid, sprintf('4) H=[%.4f; %.4f; %.4f], ||e||_2 peak=%.5f@%.4fs, first<=1e-3=%.4fs, sustained<=1e-3=%.4fs', ...
            H(1), H(2), H(3), e_norm_peak, t_en_pk, t_obs_first, t_obs_sustained));

        %% ======================== 5. 6 阶观测器-状态反馈闭环综合 ===============
        A_aug = [A,      -B * K;
                 H * C,   A - B * K - H * C];
        B_aug = [B; B];
        C_aug = [C, zeros(1, n)];
        sys_aug = ss(A_aug, B_aug, C_aug, 0);

        eig_aug = sort(real(eig(A_aug)));
        assert(max(abs(eig_aug - sort([p_cl(:); p_obs(:)]))) < 1e-7, '增广闭环特征值核对失败！');

        z0_err = [zeros(n, 1); -e0];  % x(0)=0, x_hat(0)=-e0 => e(0)=[0.15;0.10;0.05]
        u_short = ones(size(t_short));
        [y_aug_err,  ~, z_aug_err]  = lsim(sys_aug, u_short, t_short, z0_err);
        [y_aug_zero, ~, ~]          = lsim(sys_aug, u_short, t_short, zeros(2*n, 1));

        sep_max_diff = max(abs(y_aug_zero - y_sf_short));
        assert(sep_max_diff < 1e-10, '零初始误差下分离原理重合核对失败！');

        dy_obs_vs_direct = y_aug_err - y_sf_short;
        [max_abs_dy, idx_dy] = max(abs(dy_obs_vs_direct));
        t_dy_peak = t_short(idx_dy);

        x_true = z_aug_err(:, 1:3);
        x_hat  = z_aug_err(:, 4:6);

        logMsg(logFid, sprintf('5) sep_zero_diff=%.2e rad, max|dy|=%.5f rad @ %.4fs', sep_max_diff, max_abs_dy, t_dy_peak));

        %% ======================== 6. 生成并导出全部正式图表（PNG + SVG，黑白打印友好） ========
        % 统一黑白可辨识样式：线型 + 稀疏标记双重区分（打印店黑白输出仍可分辨）
        C_BLACK = [0.00, 0.00, 0.00];
        C_DARK  = [0.35, 0.35, 0.35];
        C_MID   = [0.55, 0.55, 0.55];
        C_LIGHT = [0.72, 0.72, 0.72];
        mk = @(n, k) 1:max(1, round(n / k)):n;   % 稀疏标记索引

        % --- 图 A（图 1-2）：三阶与四阶模型对比（单位负反馈） ---
        mask4 = (t_long <= 4.0);
        t4m = t_long(mask4);
        nA = numel(t4m);
        figA = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 400]);
        tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        nexttile;
        plot(t4m, y4_long(mask4), '-o', 'Color', C_BLACK, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(nA, 14), 'MarkerFaceColor', 'none'); hold on;
        plot(t4m, y3_long(mask4), '--s', 'Color', C_MID, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(nA, 14), 'MarkerFaceColor', C_MID);
        yline(1.0, ':', 'Color', C_DARK, 'LineWidth', 1.0);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
        title('(a) 4 阶完整模型与 3 阶简化模型阶跃响应');
        legend({sprintf('4 阶完整模型 (t_r=%.3f s, t_s=%.3f s)', info_4th.RiseTime, info_4th.SettlingTime), ...
                sprintf('3 阶简化模型 (t_r=%.3f s, t_s=%.3f s)', info_3rd.RiseTime, info_3rd.SettlingTime), ...
                '理论稳态值 y_{ss}=1.0 rad'}, 'Location', 'southeast');
        ylim([-0.04, 1.12]);

        nexttile;
        plot(t4m, diff_4vs3(mask4), '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
        yline(0, ':', 'Color', C_DARK, 'LineWidth', 1.0);
        plot(t_4vs3_peak, diff_4vs3(idx_4vs3), 'o', 'Color', C_BLACK, ...
            'MarkerFaceColor', C_BLACK, 'MarkerSize', 6);
        text(0.12, 0.0142, ...
            sprintf('最大瞬态偏差 %.4f rad（t = %.3f s）', diff_4vs3(idx_4vs3), t_4vs3_peak), ...
            'FontSize', 9.5, 'Color', C_BLACK, 'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('输出差值 y_4(t) - y_3(t) (rad)');
        title('(b) 模型简化瞬态误差随时间变化');
        legend({'y_4(t) - y_3(t)', '零偏差线'}, 'Location', 'northeast');
        saveDual(figA, figDir, svgDir, 'fig1_2_order4_vs_order3');

        % --- 图 B（图 3-2）：复平面极点分布图 ---
        figB = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 820, 420]);
        xline(0, '-', 'Color', C_DARK, 'LineWidth', 1.0); hold on;
        yline(0, '-', 'Color', C_DARK, 'LineWidth', 1.0);
        p1 = plot(real(eig_open), imag(eig_open), 'o', 'Color', C_BLACK, 'MarkerSize', 9, 'LineWidth', 1.8);
        p2 = plot(real(eig_uf), imag(eig_uf), 'd', 'Color', C_LIGHT, 'MarkerSize', 8, 'LineWidth', 1.6);
        p3 = plot(real(eig_cl), imag(eig_cl), 's', 'Color', C_DARK, 'MarkerFaceColor', C_DARK, 'MarkerSize', 8);
        p4 = plot(real(eig_obs), imag(eig_obs), '^', 'Color', C_BLACK, 'MarkerFaceColor', C_MID, 'MarkerSize', 8.5);
        grid on; box on;
        xlim([-50, 4]); ylim([-4, 4]);
        xlabel('实部 Re(s) (s^{-1})'); ylabel('虚部 Im(s) (s^{-1})');
        legend([p1, p2, p3, p4], ...
            {'原开环对象极点 {0, -5, -12.5}', ...
             '原单位负反馈闭环极点 {-13.19, -2.15±1.02j}', ...
             '状态反馈闭环极点 {-10, -12, -15}', ...
             '全维观测器极点 {-30, -36, -45}（3倍速）'}, ...
            'Location', 'northwest');
        saveDual(figB, figDir, svgDir, 'fig3_2_pole_map');

        % --- 保留图 3-3（原图 3-2）：原系统与状态反馈绝对对比 ---
        fig33 = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 400]);
        tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        n33 = numel(t_plot4);
        nexttile;
        plot(t_plot4, y_uf_p4, '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
        plot(t_plot4, y_sf_p4, '--^', 'Color', C_DARK, 'LineWidth', 1.7, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 16), 'MarkerFaceColor', 'none');
        yline(1.0, ':', 'Color', C_MID, 'LineWidth', 1.0);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
        title('(a) 原系统与直接状态反馈全局对比');
        legend({'原系统（单位负反馈）', '直接状态反馈 (u=-kx+r)', '参考输入 r=1 rad'}, 'Location', 'east');
        ylim([-0.05, 1.12]);

        n33s = numel(t_short);
        nexttile;
        plot(t_short, y_sf_short, '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
        yline(y_ss_sf, ':', 'Color', C_MID, 'LineWidth', 1.1);
        xline(info_sf_2pct.SettlingTime, '--', 'Color', C_DARK, 'LineWidth', 1.2);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
        title('(b) 直接状态反馈局部放大');
        legend({'状态反馈输出 y(t)', ...
                sprintf('稳态输出 y_{ss}=%.4f rad', y_ss_sf), ...
                sprintf('2%% 调节时间 t_s=%.4f s', info_sf_2pct.SettlingTime)}, ...
               'Location', 'southeast');
        ylim([0, 0.048]);
        saveDual(fig33, figDir, svgDir, 'fig3_3_step_comparison');

        % --- 图 C（图 3-4）：归一化动态响应与绝对参考跟踪误差（含前馈补偿） ---
        figC = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 400]);
        tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        nexttile;
        plot(t_plot4, y_uf_p4 / y_ss_uf, '-o', 'Color', C_BLACK, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 16), 'MarkerFaceColor', 'none'); hold on;
        plot(t_plot4, y_sf_p4 / y_ss_sf, '--s', 'Color', C_MID, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 16), 'MarkerFaceColor', C_MID);
        plot(t_plot4, y_ff_p4 / y_ss_ff, '-.^', 'Color', C_DARK, 'LineWidth', 1.4, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 20), 'MarkerFaceColor', 'none');
        yline(1.0, ':', 'Color', C_DARK, 'LineWidth', 1.0);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('归一化输出 y(t) / y_{ss}');
        title('(a) 按各自终值归一化的动态响应对比');
        legend({'原系统（单位负反馈）', ...
                '直接状态反馈 (u=-kx+r)', ...
                '扩展验证：前馈补偿 (u=-kx+24r，动态完全重合)'}, ...
               'Location', 'southeast');
        ylim([-0.05, 1.12]);

        nexttile;
        plot(t_plot4, 1.0 - y_uf_p4, '-o', 'Color', C_BLACK, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 16), 'MarkerFaceColor', 'none'); hold on;
        plot(t_plot4, 1.0 - y_sf_p4, '--s', 'Color', C_MID, 'LineWidth', 1.8, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 16), 'MarkerFaceColor', C_MID);
        plot(t_plot4, 1.0 - y_ff_p4, '-.^', 'Color', C_DARK, 'LineWidth', 1.6, ...
            'MarkerSize', 4.5, 'MarkerIndices', mk(n33, 20), 'MarkerFaceColor', 'none');
        yline(0, ':', 'Color', C_DARK, 'LineWidth', 1.0);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('参考跟踪误差 r(t) - y(t) (rad)');
        title('(b) 绝对参考跟踪误差随时间变化');
        legend({'原系统（稳态误差 0 rad）', ...
                '直接状态反馈（稳态误差 0.9583 rad）', ...
                '扩展验证：前馈补偿 N=24（稳态误差 0 rad）'}, ...
               'Location', 'east');
        ylim([-0.08, 1.10]);
        saveDual(figC, figDir, svgDir, 'fig3_4_normalized_and_tracking_error');

        % --- 保留图 4-2：观测误差三分量随时间变化 ---
        fig42 = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 840, 420]);
        n42 = numel(t_obs);
        plot(t_obs, e_hist(:,1), '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
        plot(t_obs, e_hist(:,2), '--', 'Color', C_MID, 'LineWidth', 1.9);
        plot(t_obs, e_hist(:,3), '-.o', 'Color', C_DARK, 'LineWidth', 1.6, ...
            'MarkerSize', 4.2, 'MarkerIndices', mk(n42, 16), 'MarkerFaceColor', 'none');
        yline(0, ':', 'Color', C_LIGHT, 'LineWidth', 1.2);
        xline(t_obs_sustained, '--', 'Color', C_DARK, 'LineWidth', 1.3);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('状态观测误差 e_i(t) (rad)');
        ylim([-0.20, 0.16]);
        legend({'e_1(t)（马达角位移误差）', ...
                'e_2(t)（传动角位移误差）', ...
                'e_3(t)（传感器测量值误差）', ...
                '零误差线', ...
                sprintf('严格持续收敛时刻 t=%.4f s (||e||_2<=10^{-3})', t_obs_sustained)}, ...
               'Location', 'southeast');
        saveDual(fig42, figDir, svgDir, 'fig4_2_observer_error');

        % --- 图 D（图 4-3）：观测误差 2-范数线性与半对数收敛图 ---
        figD = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 400]);
        tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        nexttile;
        plot(t_obs, e_norm, '-', 'Color', C_BLACK, 'LineWidth', 2.0); hold on;
        yline(thresh, '--', 'Color', C_MID, 'LineWidth', 1.2);
        xline(t_obs_sustained, ':', 'Color', C_DARK, 'LineWidth', 1.3);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('观测误差 2-范数 ||e(t)||_2 (rad)');
        title('(a) 观测误差 2-范数（线性坐标）');
        legend({'||e(t)||_2', '收敛阈值 10^{-3} rad', ...
                sprintf('严格持续收敛 t=%.4f s', t_obs_sustained)}, 'Location', 'northeast');

        nexttile;
        semilogy(t_obs, max(e_norm, 1e-12), '-', 'Color', C_BLACK, 'LineWidth', 2.0); hold on;
        yline(thresh, '--', 'Color', C_MID, 'LineWidth', 1.2);
        xline(t_obs_sustained, ':', 'Color', C_DARK, 'LineWidth', 1.3);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('观测误差 2-范数 ||e(t)||_2 (rad, 对数)');
        title('(b) 观测误差 2-范数（半对数坐标）');
        ylim([1e-5, 1.0]);
        legend({'||e(t)||_2', '阈值 10^{-3} rad', ...
                sprintf('严格持续收敛 t=%.4f s', t_obs_sustained)}, 'Location', 'northeast');
        saveDual(figD, figDir, svgDir, 'fig4_3_observer_error_norm');

        % --- 保留图 5-1：直接状态反馈与观测器状态反馈阶跃响应对比 ---
        fig51 = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 400]);
        tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

        nexttile;
        plot(t_short, y_sf_short, '-', 'Color', C_BLACK, 'LineWidth', 2.0); hold on;
        plot(t_short, y_aug_err, '--', 'Color', C_MID, 'LineWidth', 1.9);
        plot(t_short, y_aug_zero, ':o', 'Color', C_DARK, 'LineWidth', 1.4, ...
            'MarkerSize', 4.0, 'MarkerIndices', mk(n33s, 16), 'MarkerFaceColor', 'none');
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
        title('(a) 单位阶跃响应曲线对比');
        legend({'直接状态反馈', ...
                '观测器-状态反馈 (e(0)=[0.15,0.10,0.05]^T)', ...
                '观测器-状态反馈 (e(0)=0，完全重合)'}, ...
               'Location', 'southeast');

        nexttile;
        plot(t_short, dy_obs_vs_direct, '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
        yline(0, ':', 'Color', C_MID, 'LineWidth', 1.0);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('输出偏差 \Delta y(t) (rad)');
        title('(b) 初始估计偏差引起的输出暂态偏差');
        legend({'\Delta y(t) = y_{obs+sf}(t) - y_{sf}(t)', '零偏差线'}, 'Location', 'southeast');
        xlim([0, 0.8]);
        saveDual(fig51, figDir, svgDir, 'fig5_1_direct_vs_observer_sf');

        % --- 图 E（图 5-2）：真实状态与估计状态三分量对比 ---
        figE = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 840, 620]);
        tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
        stateLabels = {'x_1（马达角位移, rad）', 'x_2（传动角位移, rad）', 'x_3（传感器测量值, rad）'};
        for idxS = 1:3
            nexttile;
            plot(t_short, x_true(:, idxS), '-', 'Color', C_BLACK, 'LineWidth', 1.9); hold on;
            plot(t_short, x_hat(:, idxS), '--', 'Color', C_DARK, 'LineWidth', 1.7);
            grid on; box on;
            ylabel(stateLabels{idxS});
            if idxS == 3, xlabel('时间 t (s)'); end
            xlim([0, 0.6]);
            legend({sprintf('真实状态 x_%d(t)', idxS), sprintf('观测器估计值 x_{%d,hat}(t)', idxS)}, ...
                   'Location', 'southeast');
        end
        saveDual(figE, figDir, svgDir, 'fig5_2_true_vs_estimated_states');

        % --- 保留图 5-3（原图 5-2）：三种闭环稳态误差对比（含前馈扩展验证） ---
        fig53 = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 840, 420]);
        plot(t_plot4, y_uf_p4, '-o', 'Color', C_BLACK, 'LineWidth', 1.9, ...
            'MarkerSize', 4.6, 'MarkerIndices', mk(n33, 14), 'MarkerFaceColor', 'none'); hold on;
        plot(t_plot4, y_sf_p4, '--s', 'Color', C_MID, 'LineWidth', 1.9, ...
            'MarkerSize', 4.6, 'MarkerIndices', mk(n33, 14), 'MarkerFaceColor', C_MID);
        plot(t_plot4, y_ff_p4, '-.^', 'Color', C_DARK, 'LineWidth', 1.5, ...
            'MarkerSize', 4.6, 'MarkerIndices', mk(n33, 18), 'MarkerFaceColor', 'none');
        yline(1.0, ':', 'Color', C_LIGHT, 'LineWidth', 1.1);
        grid on; box on;
        xlabel('时间 t (s)'); ylabel('姿态角输出 y(t) (rad)');
        ylim([-0.05, 1.12]);
        legend({sprintf('广义被控对象 + 单位负反馈 (y_{ss}=%.4f, e_{ss}=%.4f rad)', y_ss_uf, e_ss_uf), ...
                sprintf('直接状态反馈 u=-kx+r (y_{ss}=%.4f, e_{ss}=%.4f rad)', y_ss_sf, e_ss_sf), ...
                sprintf('扩展验证：前馈补偿 u=-kx+24r (y_{ss}=%.4f, e_{ss}=%.4f rad)', y_ss_ff, abs(e_ss_ff)), ...
                '参考输入 r(t)=1 rad'}, ...
               'Location', 'east');
        saveDual(fig53, figDir, svgDir, 'fig5_3_unit_vs_state_feedback');

        %% ======================== 7. 导出表格与结构化核对文件 ==================
        T21 = table( ...
            ["可控性"; "可观测性"; "标准型构造条件"], ...
            ["完全可控"; "完全可观"; "均满足"], ...
            [sprintf("rank(Qc)=%d=n, det(Qc)=%.2f ~= 0", rank_Qc, det_Qc); ...
             sprintf("rank(Qo)=%d=n, det(Qo)=%.2f ~= 0", rank_Qo, det_Qo); ...
             "单输入单输出且完全可控、完全可观"], ...
            'VariableNames', {'检查项', '结果', '判定依据'});
        writetable(T21, fullfile(tblDir, 'table2_1_ctrb_obsv.csv'), 'Encoding', 'UTF-8');

        T31 = table( ...
            ["原系统（单位负反馈）"; "直接状态反馈 (u=-kx+r)"; "扩展验证：前馈补偿 (u=-kx+24r)"], ...
            [round(info_uf_2pct.RiseTime, 4); round(info_sf_2pct.RiseTime, 4); round(info_ff_2pct.RiseTime, 4)], ...
            [round(info_uf_2pct.Overshoot, 2); round(info_sf_2pct.Overshoot, 2); round(info_ff_2pct.Overshoot, 2)], ...
            [round(info_uf_2pct.SettlingTime, 4); round(info_sf_2pct.SettlingTime, 4); round(info_ff_2pct.SettlingTime, 4)], ...
            [round(info_uf_5pct.SettlingTime, 4); round(info_sf_5pct.SettlingTime, 4); round(info_sf_5pct.SettlingTime, 4)], ...
            [round(y_ss_uf, 4); round(y_ss_sf, 4); round(y_ss_ff, 4)], ...
            'VariableNames', {'比较对象', '上升时间_tr_s', '超调量_sigma_pct', '调节时间_ts_2pct_s', '调节时间_ts_5pct_s', '稳态输出_yss_rad'});
        writetable(T31, fullfile(tblDir, 'table3_1_dynamic_metrics.csv'), 'Encoding', 'UTF-8');

        T51 = table( ...
            ["单位负反馈"; "直接状态反馈 (u=-kx+r)"; "扩展验证：前馈补偿 (u=-kx+24r)"], ...
            [1.0; 1.0; 1.0], ...
            [round(y_ss_uf, 6); round(y_ss_sf, 6); round(y_ss_ff, 6)], ...
            [round(e_ss_uf, 6); round(e_ss_sf, 6); round(e_ss_ff, 6)], ...
            'VariableNames', {'比较对象', '参考值_rad', '稳态输出_rad', '稳态误差_rad'});
        writetable(T51, fullfile(tblDir, 'table5_1_steady_state_error.csv'), 'Encoding', 'UTF-8');

        results = struct();
        results.matlab_version = version;
        results.open_loop_eig = eig_open.';
        results.order4_vs_order3 = struct( ...
            'bw_3rd_rad_s', bw_3rd, 'sensor_mag_at_bw', mag_s, 'sensor_phase_deg_at_bw', phase_s, ...
            'tr_4th_s', info_4th.RiseTime, 'tr_3rd_s', info_3rd.RiseTime, ...
            'os_4th_pct', info_4th.Overshoot, 'os_3rd_pct', info_3rd.Overshoot, ...
            'ts2_4th_s', info_4th.SettlingTime, 'ts2_3rd_s', info_3rd.SettlingTime, ...
            'y4_at_4s_rad', y4_at_4s, 'y3_at_4s_rad', y3_at_4s, ...
            'max_abs_diff_rad', max_abs_4vs3, 'max_abs_diff_deg', rad2deg(max_abs_4vs3), 't_peak_s', t_4vs3_peak);
        results.ctrb_obsv = struct('rank_Qc', rank_Qc, 'det_Qc', det_Qc, 'rank_Qo', rank_Qo, 'det_Qo', det_Qo);
        results.state_feedback = struct( ...
            'K', K, 'K_place_acker_diff', K_diff, 'eig_cl', eig_cl.', ...
            'tr_s', info_sf_2pct.RiseTime, 'overshoot_pct', info_sf_2pct.Overshoot, ...
            'ts_2pct_s', info_sf_2pct.SettlingTime, 'ts_5pct_s', info_sf_5pct.SettlingTime, ...
            'y_ss_rad', y_ss_sf, 'e_ss_rad', e_ss_sf);
        results.feedforward_extension = struct( ...
            'N_ff', N_ff, 'tr_s', info_ff_2pct.RiseTime, 'overshoot_pct', info_ff_2pct.Overshoot, ...
            'ts_2pct_s', info_ff_2pct.SettlingTime, 'y_ss_rad', y_ss_ff, 'e_ss_rad', e_ss_ff);
        results.unit_feedback = struct( ...
            'eig_real', real(eig_uf).', 'eig_imag', imag(eig_uf).', ...
            'tr_s', info_uf_2pct.RiseTime, 'overshoot_pct', info_uf_2pct.Overshoot, ...
            'ts_2pct_s', info_uf_2pct.SettlingTime, 'ts_5pct_s', info_uf_5pct.SettlingTime, ...
            'y_ss_rad', y_ss_uf, 'e_ss_rad', e_ss_uf);
        results.observer = struct( ...
            'H', H.', 'H_place_acker_diff', H_diff, 'eig_obs', eig_obs.', ...
            'e0_rad', e0.', 'e_norm_peak_rad', e_norm_peak, 't_peak_s', t_en_pk, ...
            't_first_le_1e3_s', t_obs_first, 't_sustained_le_1e3_s', t_obs_sustained);
        results.closed_loop_aug = struct( ...
            'eig_aug', eig_aug.', 'sep_zero_e0_max_diff_rad', sep_max_diff, ...
            'max_abs_dy_rad', max_abs_dy, 't_dy_peak_s', t_dy_peak);

        fidJ = fopen(fullfile(outputRoot, 'results_summary_v3.json'), 'w', 'n', 'UTF-8');
        fprintf(fidJ, '%s\n', jsonencode(results, 'PrettyPrint', true));
        fclose(fidJ);

        logMsg(logFid, 'MATLAB_MAIN_SIMULATION_V3=PASS');
        fprintf('MATLAB_MAIN_SIMULATION_V3=PASS\n');
        fprintf('OUTPUT_DIR=%s\n', outputRoot);
    catch ME
        logMsg(logFid, ['ERROR: ' getReport(ME, 'extended', 'hyperlinks', 'off')]);
        rethrow(ME);
    end
end

function saveDual(fig, pngDir, svgDir, stem)
    exportgraphics(fig, fullfile(pngDir, [stem '.png']), 'Resolution', 300);
    try
        print(fig, '-dsvg', fullfile(svgDir, [stem '.svg']));
    catch
        % 若个别环境不支持 SVG 则保留 300 dpi PNG
    end
    close(fig);
end

function fontName = pickChineseFont()
    fonts = listfonts();
    candidates = {'Microsoft YaHei', 'SimHei', 'SimSun', 'PingFang SC', 'Noto Sans CJK SC'};
    fontName = 'Helvetica';
    for i = 1:numel(candidates)
        if any(strcmpi(fonts, candidates{i}))
            fontName = candidates{i};
            return;
        end
    end
end

function logMsg(fid, msg)
    if fid > 0
        fprintf(fid, '[%s] %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), msg);
    end
end

function safeClose(fid)
    if fid > 0
        fclose(fid);
    end
end
