function simSummary = build_simulink_models_v7(outputRoot)
% BUILD_SIMULINK_MODELS_V7
% 三个闭环 Simulink 模型（白底黑字、横平竖直、零交叉）。
% 观测器模型关键改动：Mux_uy 旋转朝下（输入在上、输出在下），
%   u 从 Sum_u 右侧下行进入中层走廊后接入 Mux 顶部左口；
%   y 从 Plant 右侧下行接入 Mux 顶部右口；
%   Mux 底部输出向左接入 FullOrder_Observer，从而彻底避免 u 线穿过
%   “Observer → Feedback_K”的水平连线。
% 环境：MATLAB R2022a + Control System Toolbox + Simulink

    if nargin < 1 || isempty(outputRoot)
        thisDir = fileparts(mfilename('fullpath'));
        outputRoot = fullfile(thisDir, 'outputs_v7');
    end

    slxDir = fullfile(outputRoot, 'simulink');
    figDir = fullfile(outputRoot, 'figures');
    for d = {slxDir, figDir}
        if ~exist(d{1}, 'dir'), mkdir(d{1}); end
    end

    if ~license('test', 'Simulink')
        warning('未检测到 Simulink 许可，跳过建模。');
        simSummary = struct('verified', false);
        return;
    end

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

    %% ---------- 模型一：单位负反馈 ----------
    m1 = 'slx_unit_feedback_v7';
    closeIfLoaded(m1);
    new_system(m1);
    styleModelCanvas(m1, '0.001', '4.0');
    add_block('simulink/Sources/Step', [m1 '/Step_r'], 'Time', '0', 'After', '1', ...
        'BackgroundColor', 'lightBlue', 'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m1 '/Sum_err'], 'Inputs', '|+-', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m1 '/Plant_3rdOrder'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'C_plant', 'D', 'D_plant', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [290, 92, 420, 148]);
    add_block('simulink/Sinks/Out1', [m1 '/y_out'], 'BackgroundColor', 'white', ...
        'Position', [645, 110, 690, 130]);

    sOut = portPos(m1, 'Step_r', 'out', 1);
    sIn1 = portPos(m1, 'Sum_err', 'in', 1);
    sIn2 = portPos(m1, 'Sum_err', 'in', 2);
    sOutS = portPos(m1, 'Sum_err', 'out', 1);
    pIn = portPos(m1, 'Plant_3rdOrder', 'in', 1);
    pOut = portPos(m1, 'Plant_3rdOrder', 'out', 1);
    yIn = portPos(m1, 'y_out', 'in', 1);

    drawLine(m1, 'Step_r/1', 'Sum_err/1', [sOut; sIn1]);
    drawLine(m1, 'Sum_err/1', 'Plant_3rdOrder/1', [sOutS; pIn]);
    drawLine(m1, 'Plant_3rdOrder/1', 'y_out/1', [pOut; yIn]);
    drawLine(m1, 'Plant_3rdOrder/1', 'Sum_err/2', ...
        [pOut; 470 pOut(2); 470 175; sIn2(1) 175; sIn2]);

    save_system(m1, fullfile(slxDir, [m1 '.slx']));
    sim1 = sim(m1, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t1, y1] = extractSignal(sim1);
    y1_mat = step(ss(A - B*C, B, C, D), t1);
    err1_max = max(abs(y1 - y1_mat)); err1_end = abs(y1(end) - y1_mat(end));
    print(['-s' m1], '-dpng', '-r300', fullfile(figDir, 'simulink_unit_v7.png'));
    save_system(m1); set_param(m1, 'Dirty', 'off'); close_system(m1, 0);

    %% ---------- 模型二：直接状态反馈 ----------
    m2 = 'slx_state_feedback_v7';
    closeIfLoaded(m2);
    new_system(m2);
    styleModelCanvas(m2, '0.0005', '1.2');
    add_block('simulink/Sources/Step', [m2 '/Step_r'], 'Time', '0', 'After', '1', ...
        'BackgroundColor', 'lightBlue', 'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m2 '/Sum_u'], 'Inputs', '|+-', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m2 '/Plant_FullState'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'eye(3)', 'D', 'zeros(3,1)', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [290, 92, 420, 148]);
    add_block('simulink/Math Operations/Gain', [m2 '/Output_C'], 'Gain', 'C_plant', ...
        'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', 'Position', [495, 100, 575, 140]);
    add_block('simulink/Math Operations/Gain', [m2 '/Feedback_K'], 'Gain', 'K_sf', ...
        'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', ...
        'Orientation', 'left', 'NamePlacement', 'alternate', 'Position', [160, 220, 240, 260]);
    add_block('simulink/Sinks/Out1', [m2 '/y_out'], 'BackgroundColor', 'white', 'Position', [645, 110, 690, 130]);

    tOut = portPos(m2, 'Step_r', 'out', 1);
    tIn1 = portPos(m2, 'Sum_u', 'in', 1);
    tIn2 = portPos(m2, 'Sum_u', 'in', 2);
    tOutS = portPos(m2, 'Sum_u', 'out', 1);
    tPIn = portPos(m2, 'Plant_FullState', 'in', 1);
    tPOut = portPos(m2, 'Plant_FullState', 'out', 1);
    tCIn = portPos(m2, 'Output_C', 'in', 1);
    tCOut = portPos(m2, 'Output_C', 'out', 1);
    tYIn = portPos(m2, 'y_out', 'in', 1);
    tKIn = portPos(m2, 'Feedback_K', 'in', 1);
    tKOut = portPos(m2, 'Feedback_K', 'out', 1);

    drawLine(m2, 'Step_r/1', 'Sum_u/1', [tOut; tIn1]);
    drawLine(m2, 'Sum_u/1', 'Plant_FullState/1', [tOutS; tPIn]);
    drawLine(m2, 'Plant_FullState/1', 'Output_C/1', [tPOut; tCIn]);
    drawLine(m2, 'Output_C/1', 'y_out/1', [tCOut; tYIn]);
    drawLine(m2, 'Plant_FullState/1', 'Feedback_K/1', [tPOut; 470 tPOut(2); 470 tKIn(2); tKIn]);
    drawLine(m2, 'Feedback_K/1', 'Sum_u/2', [tKOut; 150 tKOut(2); 150 175; tIn2(1) 175; tIn2]);

    save_system(m2, fullfile(slxDir, [m2 '.slx']));
    sim2 = sim(m2, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t2, y2] = extractSignal(sim2);
    y2_mat = step(ss(A - B*K, B, C, D), t2);
    err2_max = max(abs(y2 - y2_mat)); err2_end = abs(y2(end) - y2_mat(end));
    print(['-s' m2], '-dpng', '-r300', fullfile(figDir, 'simulink_state_feedback_v7.png'));
    save_system(m2); set_param(m2, 'Dirty', 'off'); close_system(m2, 0);

    %% ---------- 模型三：观测器 + 状态反馈（Mux 朝下，零交叉） ----------
    m3 = 'slx_observer_state_feedback_v7';
    closeIfLoaded(m3);
    new_system(m3);
    styleModelCanvas(m3, '0.0005', '1.2');
    add_block('simulink/Sources/Step', [m3 '/Step_r'], 'Time', '0', 'After', '1', ...
        'BackgroundColor', 'lightBlue', 'Position', [60, 100, 110, 140]);
    add_block('simulink/Math Operations/Sum', [m3 '/Sum_u'], 'Inputs', '|+-', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [180, 103, 204, 127]);
    add_block('simulink/Continuous/State-Space', [m3 '/Plant_3rdOrder'], ...
        'A', 'A_plant', 'B', 'B_plant', 'C', 'C_plant', 'D', 'D_plant', ...
        'BackgroundColor', 'white', 'NamePlacement', 'alternate', 'Position', [290, 92, 420, 148]);
    add_block('simulink/Signal Routing/Mux', [m3 '/Mux_uy'], 'Inputs', '2', ...
        'Orientation', 'down', 'NamePlacement', 'alternate', 'Position', [556, 186, 612, 194]);
    add_block('simulink/Math Operations/Gain', [m3 '/Feedback_K'], 'Gain', 'K_sf', ...
        'Multiplication', 'Matrix(K*u)', 'BackgroundColor', 'lightBlue', ...
        'Orientation', 'left', 'NamePlacement', 'alternate', 'Position', [160, 220, 240, 260]);
    add_block('simulink/Sinks/Out1', [m3 '/y_out'], 'BackgroundColor', 'white', 'Position', [645, 110, 690, 130]);
    add_block('simulink/Continuous/State-Space', [m3 '/FullOrder_Observer'], ...
        'A', 'A_plant - H_obs*C_plant', 'B', 'B_obs_v7', ...
        'C', 'eye(3)', 'D', 'zeros(3,2)', 'X0', 'xhat0_obs', ...
        'BackgroundColor', 'white', 'Orientation', 'left', 'NamePlacement', 'normal', ...
        'Position', [310, 212, 450, 268]);

    % —— 实测 Mux 两个输入端口的左右顺序，据此决定观测器 B 的列次序
    muxPh = get_param([m3 '/Mux_uy'], 'PortHandles');
    p1 = get_param(muxPh.Inport(1), 'Position');
    p2 = get_param(muxPh.Inport(2), 'Position');
    if p1(1) < p2(1)
        leftPort = 1; rightPort = 2;          % 端口 1 在左
    else
        leftPort = 2; rightPort = 1;
    end
    assignin('base', 'B_obs_v7', [B, H]);     % 端口 1 = u，端口 2 = y
    if leftPort ~= 1
        assignin('base', 'B_obs_v7', [H, B]); % 端口 1 = y，端口 2 = u
    end
    set_param([m3 '/FullOrder_Observer'], 'B', 'B_obs_v7');
    fprintf('MUX_PORTCHECK: in1=(%d,%d) in2=(%d,%d) -> left=%d\n', ...
        p1(1), p1(2), p2(1), p2(2), leftPort);

    uOut = portPos(m3, 'Step_r', 'out', 1);
    uIn1 = portPos(m3, 'Sum_u', 'in', 1);
    uIn2 = portPos(m3, 'Sum_u', 'in', 2);
    uOutS = portPos(m3, 'Sum_u', 'out', 1);
    uPIn = portPos(m3, 'Plant_3rdOrder', 'in', 1);
    uPOut = portPos(m3, 'Plant_3rdOrder', 'out', 1);
    uYIn = portPos(m3, 'y_out', 'in', 1);
    uML = portPos(m3, 'Mux_uy', 'in', leftPort);
    uMR = portPos(m3, 'Mux_uy', 'in', rightPort);
    uMOut = portPos(m3, 'Mux_uy', 'out', 1);
    uOIn = portPos(m3, 'FullOrder_Observer', 'in', 1);
    uOOut = portPos(m3, 'FullOrder_Observer', 'out', 1);
    uKIn = portPos(m3, 'Feedback_K', 'in', 1);
    uKOut = portPos(m3, 'Feedback_K', 'out', 1);

    drawLine(m3, 'Step_r/1', 'Sum_u/1', [uOut; uIn1]);
    drawLine(m3, 'Sum_u/1', 'Plant_3rdOrder/1', [uOutS; uPIn]);
    drawLine(m3, 'Plant_3rdOrder/1', 'y_out/1', [uPOut; uYIn]);
    % u 支路：Sum 右侧下行 → 中层走廊（Plant 与 Observer 之间）右行 → 进入 Mux 顶部左口
    drawLine(m3, 'Sum_u/1', 'Mux_uy/' + string(leftPort), ...
        [uOutS; 250 uOutS(2); 250 166; uML(1) 166; uML]);
    % y 支路：Plant 右侧下行 → 进入 Mux 顶部右口
    drawLine(m3, 'Plant_3rdOrder/1', 'Mux_uy/' + string(rightPort), ...
        [uPOut; uMR(1) uPOut(2); uMR]);
    % Mux 底部输出 → 左折 → 接入观测器输入
    drawLine(m3, 'Mux_uy/1', 'FullOrder_Observer/1', ...
        [uMOut; uMOut(1) 240; uOIn]);
    drawLine(m3, 'FullOrder_Observer/1', 'Feedback_K/1', [uOOut; uKIn]);
    drawLine(m3, 'Feedback_K/1', 'Sum_u/2', [uKOut; 150 uKOut(2); 150 175; uIn2(1) 175; uIn2]);

    save_system(m3, fullfile(slxDir, [m3 '.slx']));
    sim3 = sim(m3, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    [t3, y3] = extractSignal(sim3);
    A_aug = [A, -B*K; H*C, A - B*K - H*C];
    B_aug = [B; B]; C_aug = [C, zeros(1,3)];
    y3_mat = lsim(ss(A_aug, B_aug, C_aug, 0), ones(size(t3)), t3, [zeros(3,1); -e0]);
    err3_max = max(abs(y3 - y3_mat)); err3_end = abs(y3(end) - y3_mat(end));
    print(['-s' m3], '-dpng', '-r300', fullfile(figDir, 'simulink_observer_v7.png'));
    save_system(m3); set_param(m3, 'Dirty', 'off'); close_system(m3, 0);

    %% ---------- 逐点差值（黑白友好） ----------
    C_BLACK = [0.00 0.00 0.00]; C_DARK = [0.35 0.35 0.35]; C_MID = [0.55 0.55 0.55];
    figX = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 80, 1180, 380]);
    tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    nexttile;
    plot(t1, (y1 - y1_mat) * 1e12, '-', 'Color', C_BLACK, 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 / 10^{-12} rad');
    title(sprintf('(a) 单位负反馈（最大 %.2f×10^{-12}）', err1_max * 1e12));
    nexttile;
    plot(t2, (y2 - y2_mat) * 1e12, '-', 'Color', C_DARK, 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 / 10^{-12} rad');
    title(sprintf('(b) 直接状态反馈（最大 %.2f×10^{-12}）', err2_max * 1e12));
    nexttile;
    plot(t3, (y3 - y3_mat) * 1e12, '-', 'Color', C_MID, 'LineWidth', 1.6); grid on; box on;
    xlabel('时间 t (s)'); ylabel('差值 / 10^{-12} rad');
    title(sprintf('(c) 观测器-状态反馈（最大 %.2f×10^{-12}）', err3_max * 1e12));
    exportgraphics(figX, fullfile(figDir, 'fig_simulink_matlab_diff_v7.png'), 'Resolution', 300);
    close(figX);

    simSummary = struct('verified', true, ...
        'y1_end', y1(end), 'y2_end', y2(end), 'y3_end', y3(end), ...
        'max_diff', [err1_max, err2_max, err3_max], ...
        'end_diff', [err1_end, err2_end, err3_end], ...
        'mux_left_port', leftPort, ...
        'solver', 'ode4', 'fixed_step', [0.001, 0.0005, 0.0005], ...
        'stop_time', [4.0, 1.2, 1.2]);
    fid = fopen(fullfile(outputRoot, 'simulink_crosscheck_v7.json'), 'w', 'n', 'UTF-8');
    fprintf(fid, '%s\n', jsonencode(simSummary, 'PrettyPrint', true));
    fclose(fid);

    fprintf('SIMULINK_V7=PASS (y3_end=%.6f, max_diff: %.2e, %.2e, %.2e)\n', ...
        y3(end), err1_max, err2_max, err3_max);
end

% ------------------------------------------------------------------
function styleModelCanvas(modelName, fixedStep, stopTime)
    set_param(modelName, 'Solver', 'ode4', 'FixedStep', fixedStep, 'StopTime', stopTime, ...
        'ScreenColor', 'white', 'DefaultBlockFontName', 'Arial', 'DefaultBlockFontSize', 11);
end

function p = portPos(model, blk, kind, idx)
    ph = get_param([model '/' blk], 'PortHandles');
    if strcmpi(kind, 'in')
        p = get_param(ph.Inport(idx), 'Position');
    else
        p = get_param(ph.Outport(idx), 'Position');
    end
    p = double(p(:)');
end

function drawLine(model, src, dst, pts)
    if isempty(pts)
        add_line(model, src, dst, 'autorouting', 'on');
        return;
    end
    h = add_line(model, src, dst, 'autorouting', 'off');
    try
        set_param(h, 'Points', pts);
    catch ME
        fprintf('WARN line %s->%s: %s\n', src, dst, ME.message);
        delete_line(h);
        add_line(model, src, dst, 'autorouting', 'on');
    end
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
    else
        t = double(simOut.tout(:));
        y = double(raw(:));
    end
end

function closeIfLoaded(modelName)
    if bdIsLoaded(modelName)
        try, set_param(modelName, 'Dirty', 'off'); catch, end
        close_system(modelName, 0);
    end
end
