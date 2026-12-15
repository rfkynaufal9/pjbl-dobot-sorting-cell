function build_sorting_model()
% Membangun model Simulink/Stateflow "sorting_cell" (logika sortir + waktu konveyor) secara terprogram.
%   Blok Conveyor : MATLAB Function  -> posisi balok di sabuk, spawner, sensor proximity, balok terlewat.
%   Blok Cell     : Stateflow chart  -> IDLE -> APPROACH -> SETTLE -> WORK -> DONE -> IDLE (konveyor berhenti saat ambil).
% Parameter diisi oleh run_sorting_model.m (variabel workspace: v_belt, T_spawn, t_approach, t_settle, Twork, dt_s).
% Ditulis untuk MATLAB R2022b+ (Simulink + Stateflow). Bila ada error API, kirim pesan errornya.
mdl = 'sorting_cell';
% nilai awal agar nama variabel dikenali saat model disusun (run_sorting_model.m menimpa)
assignin('base','dt_s',0.01); assignin('base','T_stop',300); assignin('base','v_belt',0.05); assignin('base','T_spawn',17);
assignin('base','t_approach',0.3); assignin('base','t_settle',0.3); assignin('base','Twork',[10.2 11.5 12.8]);
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'dt_s', 'StopTime', 'T_stop');

%% --- Blok Conveyor (MATLAB Function) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Conveyor'], 'Position', [260 60 400 160]);
code = strjoin({
'function [prox, color, missed, spawned] = fcn(belt_on, done, v, T_spawn)'
'% Sabuk membawa balok ke -X; sensor proximity di x_pick melihat sisi depan balok.'
'persistent x col t nxt n miss seed'
'if isempty(x)'
'    x = nan(1,60); col = zeros(1,60); t = 0; nxt = 1.0; n = 0; miss = 0; seed = 42;'
'end'
'dt = 0.01; x_spawn = 0.50; x_pick = 0.15; x_end = -0.20; blk = 0.03;'
't = t + dt;'
'if T_spawn > 0 && t >= nxt'
'    idx = find(isnan(x), 1);'
'    if ~isempty(idx)'
'        x(idx) = x_spawn; seed = mod(seed*16807, 2147483647); col(idx) = mod(seed,3) + 1; n = n + 1;'
'    end'
'    nxt = t + T_spawn;'
'end'
'if belt_on > 0.5'
'    x = x - v*dt;'
'    gone = x <= x_end;'
'    miss = miss + sum(gone);'
'    x(gone) = nan;'
'end'
'if done > 0.5'
'    [m, k] = min(abs(x - x_pick));'
'    if ~isnan(m) && m <= blk, x(k) = nan; end'
'end'
'ins = find(x <= x_pick + blk/2 & x > x_pick - blk/2, 1);'
'if isempty(ins), prox = 0; color = 0; else, prox = 1; color = col(ins); end'
'missed = miss; spawned = n;'
}, newline);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Conveyor']);
em.Script = code;

%% --- Chart Cell (Stateflow) ---
add_block('sflib/Chart', [mdl '/Cell'], 'Position', [520 60 680 200]);
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', [mdl '/Cell']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = 'dt_s';
mk = @(name, scope) set_data(ch, name, scope);
mk('prox', 'Input'); mk('color', 'Input');                       % urutan = nomor port masukan
mk('belt_on', 'Output'); mk('done', 'Output'); mk('sorted_n', 'Output');   % urutan = nomor port keluaran
mk('t_approach', 'Parameter'); mk('t_settle', 'Parameter'); mk('Twork', 'Parameter'); mk('dt_s', 'Parameter');
mk('tmr', 'Local'); mk('c', 'Local'); mk('tw', 'Local');
ch.find('-isa', 'Stateflow.Data', 'Name', 'sorted_n').Props.InitialValue = '0';
ch.find('-isa', 'Stateflow.Data', 'Name', 'belt_on').Props.InitialValue = '1';

sI = mk_state(ch, sprintf('IDLE\nentry: belt_on = 1; done = 0; tmr = 0;'), [40 40 200 80]);
sA = mk_state(ch, sprintf('APPROACH\nentry: tmr = 0; c = color;\nduring: tmr = tmr + dt_s;'), [320 40 220 80]);
sS = mk_state(ch, sprintf('SETTLE\nentry: belt_on = 0; tmr = 0;\nduring: tmr = tmr + dt_s;'), [320 190 220 80]);
sW = mk_state(ch, sprintf('WORK\nentry: tmr = 0; tw = Twork(c);\nduring: tmr = tmr + dt_s;'), [40 190 200 80]);
sD = mk_state(ch, sprintf('DONE\nentry: done = 1; sorted_n = sorted_n + 1;'), [180 330 200 70]);
mk_tr(ch, sI, sA, '[prox > 0.5]');
mk_tr(ch, sA, sS, '[tmr >= t_approach]');
mk_tr(ch, sS, sW, '[tmr >= t_settle]');
mk_tr(ch, sW, sD, '[tmr >= tw]');
mk_tr(ch, sD, sI, '');
d0 = Stateflow.Transition(ch); d0.Destination = sI; d0.DestinationOClock = 0;
d0.SourceEndpoint = d0.DestinationEndpoint - [0 25];

%% --- Unit delay (putus loop aljabar), konstanta, pencatat ---
add_block('simulink/Discrete/Unit Delay', [mdl '/Z_belt'], 'InitialCondition', '1', 'SampleTime', 'dt_s', 'Position', [450 230 490 260], 'Orientation', 'left');
add_block('simulink/Discrete/Unit Delay', [mdl '/Z_done'], 'InitialCondition', '0', 'SampleTime', 'dt_s', 'Position', [450 280 490 310], 'Orientation', 'left');
add_block('simulink/Sources/Constant', [mdl '/v'], 'Value', 'v_belt', 'SampleTime', 'dt_s', 'Position', [60 100 110 120]);
add_block('simulink/Sources/Constant', [mdl '/Tspawn'], 'Value', 'T_spawn', 'SampleTime', 'dt_s', 'Position', [60 140 110 160]);
add_line(mdl, 'v/1', 'Conveyor/3'); add_line(mdl, 'Tspawn/1', 'Conveyor/4');
add_line(mdl, 'Conveyor/1', 'Cell/1'); add_line(mdl, 'Conveyor/2', 'Cell/2');
add_line(mdl, 'Cell/1', 'Z_belt/1'); add_line(mdl, 'Z_belt/1', 'Conveyor/1', 'autorouting', 'on');
add_line(mdl, 'Cell/2', 'Z_done/1'); add_line(mdl, 'Z_done/1', 'Conveyor/2', 'autorouting', 'on');
names = {'y_sorted', 'y_missed', 'y_spawned'};
srcs = {'Cell/3', 'Conveyor/3', 'Conveyor/4'};
for i = 1:3
    add_block('simulink/Sinks/To Workspace', [mdl '/' names{i}], 'VariableName', names{i}, 'SaveFormat', 'Array', ...
        'Position', [760 40+50*i 830 65+50*i]);
    add_line(mdl, srcs{i}, [names{i} '/1'], 'autorouting', 'on');
end
add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'NumInputPorts', '3', 'Position', [760 220 800 280]);
add_line(mdl, 'Cell/1', 'Scope/1', 'autorouting', 'on');
add_line(mdl, 'Conveyor/1', 'Scope/2', 'autorouting', 'on');
add_line(mdl, 'Cell/3', 'Scope/3', 'autorouting', 'on');
save_system(mdl, fullfile(fileparts(mfilename('fullpath')), mdl));
fprintf('Model %s dibuat dan disimpan.\n', mdl);
end

function d = set_data(ch, name, scope)
d = Stateflow.Data(ch); d.Name = name; d.Scope = scope;
end
function s = mk_state(ch, label, pos)
s = Stateflow.State(ch); s.LabelString = label; s.Position = pos;
end
function mk_tr(ch, a, b, label)
t = Stateflow.Transition(ch); t.Source = a; t.Destination = b;
if ~isempty(label), t.LabelString = label; end
end
