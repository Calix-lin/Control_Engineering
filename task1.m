%% Week 6 Experiment: Control System Analysis (Final Perfected Edition)
% Addressing ALL Doubao Code Review Points:
% 1. Closed-loop Tau calculation
% 2. Damping coefficient B calculation
% 3. Theoretical parameter derivation
% 4. Model saving (Task 2 requirement)
% 5. Exact Gc(s) expressions
clear; clc; close all;

% --- 0. 环境配置 ---
config.ModelName = 'Week6_Experiment';
config.Task2Model = 'Week6_Task2_Model'; % Fix #5: New model name
config.Author    = 'Your Name / ID';
config.OutputDir = ['Results_Perfected_' datestr(now, 'yyyymmdd_HHMM')];

mkdir(config.OutputDir);
mkdir(fullfile(config.OutputDir, 'Figures'));

if ~exist([config.ModelName '.slx'], 'file')
    error(['Error: ' config.ModelName '.slx not found.']);
end

% Fix #5: Automatically save Task 2 model copy
try
    open_system(config.ModelName);
    save_system(config.ModelName, config.Task2Model);
    close_system(config.Task2Model);
    fprintf('Successfully created Task 2 model copy: %s.slx\n', config.Task2Model);
catch
    warning('Could not auto-save Task 2 model. Using original.');
    config.Task2Model = config.ModelName;
end

% Initialize Data Structures
task1_data = []; task2_data = [];

%% ============================================================
%  PART 1: Task 1 - First-Order System (Fix #1, #6)
%  Goal: Calculate Tau for BOTH Open & Closed Loop
% ============================================================
fprintf('\n=== PART 1: First-Order Analysis ===\n');
tau_plant = 1; % Plant Time Constant

% Experiment Definition: {Label, Gc_Type, Gc_String, Kp, Ki, isCL}
exp1 = {
    'OL_P1',  'P',  '1',       1, 0, 0;  % Open Loop, K=1
    'CL_P1',  'P',  '1',       1, 0, 1;  % Closed Loop, K=1
    'OL_P10', 'P',  '10',     10, 0, 0;  % Open Loop, K=10
    'CL_P10', 'P',  '10',     10, 0, 1;  % Closed Loop, K=10
    'OL_PI',  'PI', '1+2/s',   1, 2, 0;  % Open Loop, PI
    'CL_PI',  'PI', '1+2/s',   1, 2, 1   % Closed Loop, PI
};

f1 = figure(1); clf; set(gcf,'Position',[50,50,800,600], 'Color','w'); hold on; grid on;
title('\textbf{Task 1: First-Order Responses}', 'Interpreter','latex');

for i = 1:size(exp1, 1)
    % Extract Params
    label = exp1{i,1}; gc_str = exp1{i,3}; Kp = exp1{i,4}; Ki = exp1{i,5}; isCL = exp1{i,6};
    
    % Construct Transfer Functions
    % Plant: 1/(tau*s + 1)
    % Controller: (Kp*s + Ki)/s  (if Ki=0, reduces to Kp)
    if Ki == 0
        num_c = [Kp]; den_c = [1]; % P Controller
    else
        num_c = [Kp Ki]; den_c = [1 0]; % PI Controller
    end
    
    % Run Simulation
    simIn = Simulink.SimulationInput(config.ModelName);
    
    if isCL
        % Closed Loop: T = (Gc*Gp) / (1 + Gc*Gp)
        % Let Gc*Gp = N/D. T = N / (D+N)
        % Gp = 1/(tau*s+1) -> num_p=1, den_p=[tau 1]
        num_OL = conv(num_c, [1]); 
        den_OL = conv(den_c, [tau_plant 1]);
        % Closed Loop Transfer Fcn
        num_sys = num_OL;
        den_sys = den_OL; 
        % Add num to end of den (standard feedback algebra for same order)
        % Note: simple addition works if length matches, else use polyadd
        den_sys = pad_add(den_sys, num_sys);
    else
        % Open Loop
        num_sys = conv(num_c, [1]);
        den_sys = conv(den_c, [tau_plant 1]);
    end
    
    simIn = simIn.setVariable('num', num_sys).setVariable('den', den_sys);
    simIn = simIn.setModelParameter('StopTime', '10');
    out = sim(simIn);
    
    % Measurements
    t = out.simout.Time; y = out.simout.Data;
    kss = mean(y(end-50:end));
    info = stepinfo(y, t, kss);
    
    % Fix #1: Tau Calculation (Theory vs Measured)
    % Theory Tau for CL: tau / (1 + Kp) (For P-control)
    if Ki == 0
        if isCL, tau_theo = tau_plant / (1 + Kp); else, tau_theo = tau_plant; end
    else
        tau_theo = NaN; % PI changes system order, Tau not standard definition
    end
    
    % Measured Tau (Time to 63.2% of Kss)
    [~, idx63] = min(abs(y - 0.632*kss));
    tau_meas = t(idx63);
    
    plot(t, y, 'LineWidth', 1.5, 'DisplayName', [label ' (' gc_str ')']);
    
    % Store
    task1_data(i).Setpoint = 1;
    task1_data(i).Gc = gc_str;
    task1_data(i).LoopType = isCL; % 0=OL, 1=CL
    task1_data(i).Kss = kss;
    task1_data(i).Tau_Theo = tau_theo;
    task1_data(i).Tau_Meas = tau_meas;
    task1_data(i).Rise = info.RiseTime;
    task1_data(i).Settle = info.SettlingTime;
end
legend('Location','best'); saveas(gcf, fullfile(config.OutputDir, 'Figures', 'Task1_Resp.png'));


%% ============================================================
%  PART 2: Task 2 - Second-Order System (Fix #2, #3, #6, #7)
%  Goal: Calculate B, Compare P vs PI, Derive Parameters
% ============================================================
fprintf('\n=== PART 2: Second-Order Analysis ===\n');
wn = 10; zeta_fixed = 0.4;
m = 1; % Assume mass m=1 for mechanical analogy to calc B

% Experiment Def: {Label, Gc_Type, Gc_String, Kp, Ki, isCL}
exp2 = {
    'OL_Plant', 'Plant', '1',     1, 0, 0; % Just the plant
    'CL_P',     'P',     '1',     1, 0, 1; % Closed Loop P
    'CL_PI',    'PI',    '1+5/s', 1, 5, 1  % Closed Loop PI (Fix #7)
};

f2 = figure(2); clf; set(gcf,'Position',[50,50,800,600], 'Color','w'); hold on; grid on;
title('\textbf{Task 2: Second-Order Responses}', 'Interpreter','latex');

for i = 1:size(exp2, 1)
    label = exp2{i,1}; gc_str = exp2{i,3}; Kp = exp2{i,4}; Ki = exp2{i,5}; isCL = exp2{i,6};
    
    % Plant: wn^2 / (s^2 + 2*z*wn*s + wn^2)
    num_p = [wn^2]; den_p = [1, 2*zeta_fixed*wn, wn^2];
    
    if Ki == 0, num_c = [Kp]; den_c = [1]; 
    else, num_c = [Kp Ki]; den_c = [1 0]; end
    
    % Fix #2: Calculate Damping Coefficient B
    % 2*zeta*wn = B/m. If m=1, B = 2*zeta*wn
    % Note: This is B of the PLANT. 
    B_val = 2 * zeta_fixed * wn; 
    
    % Combine Transfer Functions
    num_ol = conv(num_c, num_p); den_ol = conv(den_c, den_p);
    
    if isCL
        num_sys = num_ol;
        den_sys = pad_add(den_ol, num_ol);
    else
        num_sys = num_ol; den_sys = den_ol;
    end
    
    simIn = Simulink.SimulationInput(config.Task2Model);
    simIn = simIn.setVariable('num', num_sys).setVariable('den', den_sys);
    out = sim(simIn);
    
    t = out.simout.Time; y = out.simout.Data;
    info = stepinfo(y, t);
    kss = mean(y(end-50:end));
    
    plot(t, y, 'LineWidth', 1.5, 'DisplayName', [label ' (' gc_str ')']);
    
    task2_data(i).Setpoint = 1;
    task2_data(i).Gc = gc_str;
    task2_data(i).B = B_val; % Fix #2
    task2_data(i).LoopType = isCL;
    task2_data(i).Kss = kss;
    task2_data(i).Peak = info.Peak;
    task2_data(i).Overshoot = info.Overshoot;
    task2_data(i).Rise = info.RiseTime;
    task2_data(i).Settle = info.SettlingTime;
    task2_data(i).SSErr = abs(1 - kss);
end
legend('Location','best'); saveas(gcf, fullfile(config.OutputDir, 'Figures', 'Task2_Resp.png'));


%% ============================================================
%  PART 3: Reflection (Frequency & Error Analysis) (Fix #4)
% ============================================================
fprintf('\n=== PART 3: Reflection Sweep ===\n');
zeta_scan = [0.05, 0.1, 0.2, 0.4, 0.707, 1.0];
reflect_data = [];

for i = 1:length(zeta_scan)
    z = zeta_scan(i);
    num = [wn^2]; den = [1, 2*z*wn, wn^2]; % Closed loop P=1
    simIn = Simulink.SimulationInput(config.ModelName);
    simIn = simIn.setVariable('num', num).setVariable('den', den);
    out = sim(simIn);
    
    t = out.simout.Time; y = out.simout.Data;
    
    sim_wd = NaN; theo_wd = 0; err = 0;
    if z < 1
        theo_wd = wn * sqrt(1 - z^2);
        [pks, locs] = findpeaks(y, t);
        if length(locs) >= 2
            sim_wd = 2*pi/(locs(2)-locs(1));
            err = abs(sim_wd - theo_wd)/theo_wd * 100;
        end
    end
    
    reflect_data(i).Zeta = z;
    reflect_data(i).Theo_Wd = theo_wd;
    reflect_data(i).Sim_Wd = sim_wd;
    reflect_data(i).Error = err;
end


%% === PART 4: Auto-Generate Report (Markdown) ===
fprintf('Generating Perfected Report...\n');
mdFile = fullfile(config.OutputDir, 'Final_Report.md');
fid = fopen(mdFile, 'w');

fprintf(fid, '# Control System Analysis Report\n');
fprintf(fid, '**Date:** %s | **Author:** %s\n\n', datestr(now), config.Author);

% --- Fix #3: Theoretical Derivation Section ---
fprintf(fid, '## 1. Theoretical Parameter Derivation\n');
fprintf(fid, '### First-Order System\n');
fprintf(fid, '- **Open Loop:** $G(s) = \\frac{K}{\\tau s + 1}$. Time constant = $\\tau$.\n');
fprintf(fid, '- **Closed Loop (P-Control):** $T(s) = \\frac{K}{\\tau s + (1+K)} = \\frac{K/(1+K)}{\\frac{\\tau}{1+K}s + 1}$.\n');
fprintf(fid, '- **Analysis:** Closed-loop time constant $\\tau_{cl} = \\tau / (1+K)$ is smaller, meaning faster response.\n\n');

fprintf(fid, '### Second-Order System\n');
fprintf(fid, '- **Standard Form:** $G(s) = \\frac{\\omega_n^2}{s^2 + 2\\zeta\\omega_n s + \\omega_n^2}$.\n');
fprintf(fid, '- **Damping Coefficient:** $B = 2\\zeta\\omega_n$ (assuming mass $m=1$).\n');
fprintf(fid, '- **Frequency:** $\\omega_d = \\omega_n \\sqrt{1-\\zeta^2}$.\n\n');

% --- Task 1 Table (Fix #1 Tau) ---
fprintf(fid, '## 2. Task 1 Table (First-Order)\n');
fprintf(fid, '| Setpoint | Gc(s) | Type | Kss | Tau (meas) | Rise Time | Settling Time |\n');
fprintf(fid, '|---|---|---|---|---|---|---|\n');
for i = 1:length(task1_data)
    d = task1_data(i);
    if d.LoopType==0, type='OL'; else, type='CL'; end
    fprintf(fid, '| %.1f | %s | %s | %.2f | %.3f | %.3f | %.3f |\n', ...
        d.Setpoint, d.Gc, type, d.Kss, d.Tau_Meas, d.Rise, d.Settle);
end

% --- Task 2 Table (Fix #2 B, Fix #6 Gc) ---
fprintf(fid, '\n## 3. Task 2 Table (Second-Order)\n');
fprintf(fid, '| Setpoint | Gc(s) | B (Ns/m) | Type | Kss | Peak | OS%% | Rise | Settle | SS Err |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|\n');
for i = 1:length(task2_data)
    d = task2_data(i);
    if d.LoopType==0, type='OL'; else, type='CL'; end
    fprintf(fid, '| %.1f | %s | %.1f | %s | %.2f | %.2f | %.1f | %.3f | %.3f | %.2f |\n', ...
        d.Setpoint, d.Gc, d.B, type, d.Kss, d.Peak, d.Overshoot, d.Rise, d.Settle, d.SSErr);
end

% --- Reflection Table (Fix #4 Error Analysis) ---
fprintf(fid, '\n## 4. Reflection: Frequency Analysis\n');
fprintf(fid, '| Zeta | Theo Wd | Sim Wd | Error (%%) |\n');
fprintf(fid, '|---|---|---|---|\n');
for i = 1:length(reflect_data)
    d = reflect_data(i);
    if isnan(d.Sim_Wd), s_wd='-'; s_err='-'; else, s_wd=sprintf('%.2f', d.Sim_Wd); s_err=sprintf('%.2f', d.Error); end
    fprintf(fid, '| %.2f | %.2f | %s | %s |\n', d.Zeta, d.Theo_Wd, s_wd, s_err);
end

fclose(fid);
fprintf('Done. Report generated at: %s\n', mdFile);


% --- Helper: Polynomial Addition ---
function p_out = pad_add(p1, p2)
    l1 = length(p1); l2 = length(p2);
    if l1 < l2, p1 = [zeros(1, l2-l1), p1]; 
    else, p2 = [zeros(1, l1-l2), p2]; end
    p_out = p1 + p2;
end