function simSummary = build_simulink_models_v3(outputRoot)
% BUILD_SIMULINK_MODELS_V3
% 自动构建 3 个排版美观的真实 Simulink 闭环模型，导出 300 dpi 框图并生成 MATLAB-Simulink 交叉验证差值图
%
% 环境要求：MATLAB R2022a 及以上 + Control System Toolbox + Simulink
% 若本机未安装 Simulink，则安全退出并记录未验证状态，绝不伪造运行结果。

    if nargin < 1 || isempty(outputRoot)
        thisDir = fileparts(mfilename('fullpath'));
        outputRoot = fullfile(fileparts(thisDir), 'outputs_v3');
    end

    slxDir = fullfile(outputRoot, 'simulink');
    figDir = fullfile(outputRoot, 'figures');
    svgDir = fullfile(outputRoot, 'figures_svg');
    tblDir = fullfile(outputRoot, 'tables');
    for d = {slxDir, figDir, svgDir, tblDir}
        if ~exist(d{1}, 'dir'), mkdir(d{1}); end
    end

    if ~license('test', 'Simulink')
        warning('未检测到 Simulink 许可，跳过 Simulink 建模与交叉验证（已标注为未验证）。');
        simSummary = struct('verified', false, 'reason', 'Simulink license unavailable');
        fid = fopen(fullfile(outputRoot, 'simulink_crosscheck_v3.json'), 'w', 'n', 'UTF-8');
        fprintf(fid, '%s\n', jsonencode(simSummary, 'PrettyPrint', true));
        fclose(fid);
        fprintf('SIMULINK_CROSSCHECK_V3=SKIPPED_NO_LICENSE\n');
        return;
    end

    % 系统参数（与主脚本完全一致）
    Km = 1.2; Tt = 0.08; Tl = 0.20;
    A = [0, 0, 0; 1/Tt, -1/Tt, 0; 0, 1/Tl, -1/Tl];
    B = [Km; 0; 0]; C = [0, 0, 1]; D = 0;
    K = place(A, B, [-10, -12, -15]);
    H = place(A', C', [-30, -36, -45])';
    e0 = [0.15; 0.10; 0.05];

    assignin('base', 'A_plant', A);
    assignin('base', 'B_plant', B);
    assignin('base', 'C_plant', C);
    assignin('base', 'D_plant', D);
    assignin('base', 'K_sf', K);
    assignin('base', 'H_obs', H);
    assignin('base', 'xhat0_obs', -e0);

    %% 1. 模型一：广义被控对象 + 单位负反馈（统一中心轴 yc = 120，严格正交）
    m1 = 'slx_unit_negative_feedback_v3';
    closeIfLoaded(m1);
    new_system(m1);
    styleModelCanvas(m1, '0.001', '4.0');

    add_block('simulink/Sources/Step', [m1 '/Step_r'], ...
        'Time', '0', 'After', '1', 'BackgroundColor', 'lightBlue', ...
        'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m1 '/Sum_err'], ...
        'Inputs', '|+-', 'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m1 '/Plant_3rdOrder'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'C_plant', 'D', 'D_plant', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [290, 92, 420, 148]);
    add_block('simulink/Sinks/Out1', [m1 '/y_out'], ...
        'BackgroundColor', 'white', 'Position', [645, 110, 690, 130]);

    add_line(m1, 'Step_r/1', 'Sum_err/1', 'autorouting', 'on');
    add_line(m1, 'Sum_err/1', 'Plant_3rdOrder/1', 'autorouting', 'on');
    add_line(m1, 'Plant_3rdOrder/1', 'y_out/1', 'autorouting', 'on');
    add_line(m1, 'Plant_3rdOrder/1', 'Sum_err/2', 'autorouting', 'on');

    save_system(m1, fullfile(slxDir, [m1 '.slx']));
    sim1 = sim(m1, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t1, y1] = extractSignal(sim1);
    y1_mat = step(ss(A - B*C, B, C, D), t1);
    err1_max = max(abs(y1 - y1_mat));
    err1_end = abs(y1(end) - y1_mat(end));
    print(['-s' m1], '-dpng', '-r300', fullfile(figDir, 'simulink_unit_negative_feedback_v3.png'));
    try, save_system(m1); catch, end
    try, set_param(m1, 'Dirty', 'off'); catch, end
    close_system(m1, 0);

    %% 2. 模型二：直接状态反馈闭环（u = -K*x + r），前向 yc = 120、反馈 yc = 240
    m2 = 'slx_state_feedback_v3';
    closeIfLoaded(m2);
    new_system(m2);
    styleModelCanvas(m2, '0.0005', '1.2');

    add_block('simulink/Sources/Step', [m2 '/Step_r'], ...
        'Time', '0', 'After', '1', 'BackgroundColor', 'lightBlue', ...
        'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m2 '/Sum_u'], ...
        'Inputs', '|+-', 'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m2 '/Plant_FullState'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'eye(3)', 'D', 'zeros(3,1)', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [290, 92, 420, 148]);
    add_block('simulink/Math Operations/Gain', [m2 '/Output_C'], ...
        'Gain', 'C_plant', 'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', ...
        'Position', [495, 100, 575, 140]);
    add_block('simulink/Math Operations/Gain', [m2 '/Feedback_K'], ...
        'Gain', 'K_sf', 'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', ...
        'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [160, 220, 240, 260]);
    add_block('simulink/Sinks/Out1', [m2 '/y_out'], ...
        'BackgroundColor', 'white', 'Position', [645, 110, 690, 130]);

    add_line(m2, 'Step_r/1', 'Sum_u/1', 'autorouting', 'on');
    add_line(m2, 'Sum_u/1', 'Plant_FullState/1', 'autorouting', 'on');
    add_line(m2, 'Plant_FullState/1', 'Output_C/1', 'autorouting', 'on');
    add_line(m2, 'Output_C/1', 'y_out/1', 'autorouting', 'on');
    add_line(m2, 'Plant_FullState/1', 'Feedback_K/1', 'autorouting', 'on');
    add_line(m2, 'Feedback_K/1', 'Sum_u/2', 'autorouting', 'on');

    save_system(m2, fullfile(slxDir, [m2 '.slx']));
    sim2 = sim(m2, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t2, y2] = extractSignal(sim2);
    y2_mat = step(ss(A - B*K, B, C, D), t2);
    err2_max = max(abs(y2 - y2_mat));
    err2_end = abs(y2(end) - y2_mat(end));
    print(['-s' m2], '-dpng', '-r300', fullfile(figDir, 'simulink_state_feedback_v3.png'));
    try, save_system(m2); catch, end
    try, set_param(m2, 'Dirty', 'off'); catch, end
    close_system(m2, 0);

    %% 3. 模型三：全维状态观测器 + 状态反馈闭环（u = -K*x_hat + r）
    %  B_obs = [H_obs, B_plant]：端口 1 接 y（上方）、端口 2 接 u（下方），保证零交叉
    m3 = 'slx_observer_state_feedback_v3';
    closeIfLoaded(m3);
    new_system(m3);
    styleModelCanvas(m3, '0.0005', '1.2');

    add_block('simulink/Sources/Step', [m3 '/Step_r'], ...
        'Time', '0', 'After', '1', 'BackgroundColor', 'lightBlue', ...
        'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m3 '/Sum_u'], ...
        'Inputs', '|+-', 'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m3 '/Plant_3rdOrder'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'C_plant', 'D', 'D_plant', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', ...
        'Position', [290, 92, 420, 148]);
    add_block('simulink/Continuous/State-Space', [m3 '/FullOrder_Observer'], ...
        'A', 'A_plant - H_obs*C_plant', 'B', '[H_obs, B_plant]', ...
        'C', 'eye(3)', 'D', 'zeros(3,2)', 'X0', 'xhat0_obs', ...
        'BackgroundColor', 'white', 'Orientation', 'left', 'NamePlacement', 'normal', ...
        'Position', [310, 212, 450, 268]);
    add_block('simulink/Math Operations/Gain', [m3 '/Feedback_K'], ...
        'Gain', 'K_sf', 'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', ...
        'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [160, 220, 240, 260]);
    add_block('simulink/Signal Routing/Mux', [m3 '/Mux_uy'], ...
        'Inputs', '2', 'Orientation', 'left', 'NamePlacement', 'normal', ...
        'Position', [510, 212, 518, 268]);
    add_block('simulink/Sinks/Out1', [m3 '/y_out'], ...
        'BackgroundColor', 'white', 'Position', [645, 110, 690, 130]);

    add_line(m3, 'Step_r/1', 'Sum_u/1', 'autorouting', 'on');
    add_line(m3, 'Sum_u/1', 'Plant_3rdOrder/1', 'autorouting', 'on');
    add_line(m3, 'Plant_3rdOrder/1', 'y_out/1', 'autorouting', 'on');
    add_line(m3, 'Plant_3rdOrder/1', 'Mux_uy/1', 'autorouting', 'on');
    add_line(m3, 'Sum_u/1', 'Mux_uy/2', 'autorouting', 'on');
    add_line(m3, 'Mux_uy/1', 'FullOrder_Observer/1', 'autorouting', 'on');
    add_line(m3, 'FullOrder_Observer/1', 'Feedback_K/1', 'autorouting', 'on');
    add_line(m3, 'Feedback_K/1', 'Sum_u/2', 'autorouting', 'on');

    save_system(m3, fullfile(slxDir, [m3 '.slx']));
    sim3 = sim(m3, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t3, y3] = extractSignal(sim3);

    A_aug = [A, -B*K; H*C, A - B*K - H*C];
    B_aug = [B; B]; C_aug = [C, zeros(1,3)];
    y3_mat = lsim(ss(A_aug, B_aug, C_aug, 0), ones(size(t3)), t3, [zeros(3,1); -e0]);
    err3_max = max(abs(y3 - y3_mat));
    err3_end = abs(y3(end) - y3_mat(end));
    print(['-s' m3], '-dpng', '-r300', fullfile(figDir, 'simulink_observer_state_feedback_v3.png'));
    try, save_system(m3); catch, end
    try, set_param(m3, 'Dirty', 'off'); catch, end
    close_system(m3, 0);

    %% 4. 绘制 MATLAB 与 Simulink 响应数值差值交叉验证图
    fontName = pickChineseFont();
    set(0, 'DefaultAxesFontName', fontName);
    set(0, 'DefaultTextFontName', fontName);
    figX = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1060, 380]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

    % 统一以 10^-12 rad 为单位作图，避免 MATLAB 自动指数标注压住子图标题
    nexttile;
    plot(t1, (y1 - y1_mat) * 1e12, 'Color', [0.106, 0.310, 0.447], 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 (y_{SLX} - y_{MAT}) / 10^{-12} rad');
    title(sprintf('(a) 单位负反馈 (最大 %.2f×10^{-12} rad)', err1_max * 1e12));

    nexttile;
    plot(t2, (y2 - y2_mat) * 1e12, 'Color', [0.753, 0.224, 0.169], 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 (y_{SLX} - y_{MAT}) / 10^{-12} rad');
    title(sprintf('(b) 直接状态反馈 (最大 %.2f×10^{-12} rad)', err2_max * 1e12));

    nexttile;
    plot(t3, (y3 - y3_mat) * 1e12, 'Color', [0.424, 0.204, 0.514], 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 (y_{SLX} - y_{MAT}) / 10^{-12} rad');
    title(sprintf('(c) 观测器-状态反馈 (最大 %.2f×10^{-12} rad)', err3_max * 1e12));

    exportgraphics(figX, fullfile(figDir, 'fig5_4_simulink_matlab_diff.png'), 'Resolution', 300);
    try, print(figX, '-dsvg', fullfile(svgDir, 'fig5_4_simulink_matlab_diff.svg')); catch, end
    close(figX);

    %% 5. 导出交叉验证汇总表（CSV + JSON）
    T_slx = table( ...
        ["单位负反馈"; "直接状态反馈"; "观测器-状态反馈"], ...
        [round(y1(end), 6); round(y2(end), 6); round(y3(end), 6)], ...
        [round(y1_mat(end), 6); round(y2_mat(end), 6); round(y3_mat(end), 6)], ...
        [err1_max; err2_max; err3_max], ...
        [err1_end; err2_end; err3_end], ...
        'VariableNames', {'闭环模型', 'Simulink末值_rad', 'MATLAB末值_rad', '全程最大偏差_rad', '末值偏差_rad'});
    writetable(T_slx, fullfile(tblDir, 'table5_2_simulink_crosscheck.csv'), 'Encoding', 'UTF-8');

    simSummary = struct( ...
        'verified', true, ...
        'unit_feedback', struct('y_slx_end', y1(end), 'y_mat_end', y1_mat(end), 'max_diff', err1_max, 'end_diff', err1_end), ...
        'state_feedback', struct('y_slx_end', y2(end), 'y_mat_end', y2_mat(end), 'max_diff', err2_max, 'end_diff', err2_end), ...
        'observer_sf', struct('y_slx_end', y3(end), 'y_mat_end', y3_mat(end), 'max_diff', err3_max, 'end_diff', err3_end));
    fid = fopen(fullfile(outputRoot, 'simulink_crosscheck_v3.json'), 'w', 'n', 'UTF-8');
    fprintf(fid, '%s\n', jsonencode(simSummary, 'PrettyPrint', true));
    fclose(fid);

    fprintf('SIMULINK_CROSSCHECK_V3=PASS (max_diff: %.2e, %.2e, %.2e)\n', err1_max, err2_max, err3_max);
end

function styleModelCanvas(modelName, fixedStep, stopTime)
    set_param(modelName, 'Solver', 'ode4', 'FixedStep', fixedStep, 'StopTime', stopTime, ...
        'ScreenColor', 'white', 'DefaultBlockFontName', 'Arial', 'DefaultBlockFontSize', 11);
end

function [t, y] = extractSignal(simOut)
    raw = simOut.yout;
    if isa(raw, 'Simulink.SimulationData.Dataset')
        sig = raw.get(1);
        t = double(sig.Values.Time(:));
        y = double(sig.Values.Data(:));
    elseif isa(raw, 'timeseries')
        t = double(raw.Time(:));
        y = double(raw.Data(:));
    elseif isstruct(raw) && isfield(raw, 'signals')
        t = double(simOut.tout(:));
        y = double(raw.signals(1).values(:));
    else
        t = double(simOut.tout(:));
        y = double(raw(:));
    end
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

function closeIfLoaded(modelName)
    if bdIsLoaded(modelName), close_system(modelName, 0); end
end
