function run_sorting_model(varargin)
% Menjalankan model sorting_cell, mengisi parameter dari log CoppeliaSim, membandingkan throughput.
%   run_sorting_model                              % satu sesi: kecepatan 0.05, spawn 17 s, 300 s
%   run_sorting_model('Speed',0.08,'Spawn',17)
%   run_sorting_model('Sweep',[0.03 0.05 0.08 0.12 0.2])   % prediksi throughput vs kecepatan sabuk (Tahap 7)
% Parameter T_work per warna = median(cycle_time_s - (blok/2)/v - t_settle) dari logs/sort_v*.csv (baris picked=1).
p = inputParser;
addParameter(p, 'Speed', 0.05); addParameter(p, 'Spawn', 17); addParameter(p, 'Duration', 300);
addParameter(p, 'Sweep', []); addParameter(p, 'Logs', fullfile('..', 'logs', 'sort_v*.csv'));
parse(p, varargin{:}); a = p.Results;
here = fileparts(mfilename('fullpath')); cd(here);
if ~isfile('sorting_cell.slx'), build_sorting_model(); end
load_system('sorting_cell');
blk = 0.03; t_settle_s = 0.3;
Tw = [10.2 11.5 12.8]; src = 'default (median sesi v=0.05)';
fs = dir(a.Logs);
if ~isempty(fs)
    T = table();
    for i = 1:numel(fs)
        x = read_log(fullfile(fs(i).folder, fs(i).name));
        if ~isempty(x), T = [T; x]; end %#ok<AGROW>
    end
    if ~isempty(T)
        cols = ["red" "green" "blue"];
        for k = 1:3
            r = T(T.true_color == cols(k), :);
            if ~isempty(r), Tw(k) = median(r.cycle_time_s - blk/2 ./ r.belt_speed - t_settle_s); end
        end
        src = sprintf('median log (%d percobaan)', height(T));
    end
end
fprintf('T_work [s] red/green/blue = %.2f / %.2f / %.2f  (%s)\n', Tw, src);
assignin('base', 'Twork', Tw); assignin('base', 'dt_s', 0.01); assignin('base', 't_settle', t_settle_s);
assignin('base', 'T_stop', a.Duration);

speeds = a.Sweep; if isempty(speeds), speeds = a.Speed; end
res = zeros(numel(speeds), 5);
for i = 1:numel(speeds)
    v = speeds(i);
    assignin('base', 'v_belt', v); assignin('base', 'T_spawn', a.Spawn); assignin('base', 't_approach', blk/2/v);
    so = sim('sorting_cell', 'ReturnWorkspaceOutputs', 'on');
    sorted = so.get('y_sorted'); missed = so.get('y_missed'); spawned = so.get('y_spawned');
    res(i, :) = [v, spawned(end), sorted(end), missed(end), sorted(end) / (a.Duration/60)];
    fprintf('v=%.3f m/s: spawned=%d sorted=%d missed=%d throughput=%.2f /menit\n', res(i, :));
end
out = array2table(res, 'VariableNames', {'belt_speed','spawned','sorted','missed','throughput_simulink'});

% Pembanding: ringkasan CoppeliaSim (logs/*_summary.json)
js = dir(fullfile('..', 'logs', 'sort_v*_summary.json'));
if ~isempty(js)
    cs = zeros(0, 3);
    for i = 1:numel(js), s = jsondecode(fileread(fullfile(js(i).folder, js(i).name)));
        if s.elapsed_s > 250, cs(end+1, :) = [s.belt_speed, s.throughput_per_min, s.sorted_correct]; end, end %#ok<AGROW>
    if ~isempty(cs)
        cmp = array2table(cs, 'VariableNames', {'belt_speed','throughput_coppelia','sorted_coppelia'});
        out = outerjoin(out, cmp, 'Keys', 'belt_speed', 'MergeKeys', true);
        out.selisih_pct = 100 * (out.throughput_simulink - out.throughput_coppelia) ./ out.throughput_coppelia;
    end
end
disp(out);
writetable(out, fullfile('..', 'data', 'compare_throughput.csv'));
figure('Name', 'Throughput'); plot(out.belt_speed, out.throughput_simulink, 'o-', 'LineWidth', 1.5); hold on;
if ismember('throughput_coppelia', out.Properties.VariableNames)
    plot(out.belt_speed, out.throughput_coppelia, 's', 'MarkerSize', 9, 'LineWidth', 1.5); legend('Simulink', 'CoppeliaSim'); end
xlabel('kecepatan sabuk [m/s]'); ylabel('throughput [balok/menit]'); grid on; title('Throughput: Simulink vs CoppeliaSim');
saveas(gcf, fullfile('..', 'data', 'compare_throughput.png'));
end

function x = read_log(fp)
% Baca satu log CSV dengan tipe kolom dipaksa. File tanpa data (hanya header) atau kolom tidak lengkap dilewati.
x = table();
need = {'trial', 'true_color', 'picked', 'cycle_time_s', 'belt_speed'};
try
    opts = detectImportOptions(fp);
    if ~all(ismember(need, opts.VariableNames)), return; end
    opts = setvartype(opts, {'trial', 'true_color'}, 'string');
    opts = setvartype(opts, {'picked', 'cycle_time_s', 'belt_speed'}, 'double');
    t = readtable(fp, opts);
    keep = t.trial ~= "SUMMARY" & ~ismissing(t.true_color) & t.picked == 1 & ~isnan(t.cycle_time_s);
    x = t(keep, {'true_color', 'picked', 'cycle_time_s', 'belt_speed'});
catch
    x = table();      % file rusak/kosong: abaikan
end
end
