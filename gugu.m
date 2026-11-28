%% =========================================================
%  读取 matlab_data.js，筛选最佳 PID 点，计算全部指标
% =========================================================
clear; clc;

%% 1. 读数据库
fname = 'matlab_data.js';
txt = fileread(fname);
txt = regexprep(txt, 'window\.MATLAB_DATA\s*=\s*\{', '');
txt = regexprep(txt, '\}\s*;?\s*$', '}');

pat = ['"([0-9.]+)_([0-9.]+)_([0-9.]+)"\s*:\s*' ...
       '\{"over"\s*:\s*([0-9.]+)\s*,\s*"ts"\s*:\s*([0-9.]+)\s*\}'];
res = regexp(txt, pat, 'tokens');

n = numel(res);
D = zeros(n, 5);
for i = 1:n
    r = res{i};
    D(i,:) = [str2double(r{1}), str2double(r{2}), str2double(r{3}), ...
              str2double(r{4}), str2double(r{5})];
end
fprintf('Total records      : %d\n', n);

%% 2. 过滤发散
conv = D(D(:,4) < 100 & D(:,5) < 50, :);
fprintf('Converged records  : %d\n', size(conv,1));

%% 3. 按超调门槛筛选候选点
limits = [15, 35, 10000];
for li = 1:numel(limits)
    cand = conv(conv(:,4) < limits(li), :);
    if ~isempty(cand), break; end
end
if isempty(cand)
    error('没有可用候选点：数据库可能全是发散数据，请扩大 Kp 范围重跑生成脚本。');
end
fprintf('Candidates (<%g%%)  : %d\n\n', limits(li), size(cand,1));

%% 4. 选三个代表点
cost      = cand(:,5) .* (1 + cand(:,4)/10);   % 兼顾快与平稳
[~, iBal] = min(cost);
[~, iFst] = min(cand(:,5));
[~, iSmt] = min(cand(:,4));

idx  = [iFst; iBal; iSmt];
lab  = {'Fastest', 'Balanced', 'Smoothest'};

[pick, ~, ic] = unique(cand(idx,:), 'rows', 'stable');
newlab = cell(size(pick,1), 1);
for k = 1:size(pick,1)
    newlab{k} = strjoin(lab(ic == k)', '+');
end

%% 5. 逐点重算全部指标
s = tf('s');
G = 1 / (s * (s + 1) * (s + 3));

nP = size(pick, 1);
M  = zeros(nP, 7);   % Kp Ki Kd Over Ts Zeta PM

for k = 1:nP
    Kp = pick(k,1);  Ki = pick(k,2);  Kd = pick(k,3);
    C  = Kp + Ki/s + Kd*s;
    L  = G * C;
    T  = feedback(L, 1);

    st = stepinfo(T, 'SettlingTimeThreshold', 0.02);
    [~, Pm, ~, ~] = margin(L);

    ov = st.Overshoot;
    ts = st.SettlingTime;
    if isempty(ov) || isnan(ov), ov = NaN; end
    if isempty(ts) || isnan(ts), ts = NaN; end

    % 由超调折算出等效二阶阻尼比
    if ov > 0
        sig  = ov / 100;
        zeta = -log(sig) / sqrt(pi^2 + log(sig)^2);
    else
        zeta = 1;
    end

    M(k,:) = [Kp, Ki, Kd, ov, ts, zeta, Pm];
end

%% 6. 打印
fprintf('%-12s %5s %5s %5s %8s %8s %7s %8s\n', ...
    'Label', 'Kp', 'Ki', 'Kd', 'Over_pct', 'Ts_s', 'Zeta', 'PM_deg');
fprintf('%s\n', repmat('-', 1, 66));
for k = 1:nP
    fprintf('%-12s %5.1f %5.1f %5.1f %8.2f %8.2f %7.3f %8.1f\n', ...
        newlab{k}, M(k,1), M(k,2), M(k,3), M(k,4), M(k,5), M(k,6), M(k,7));
end

%% 7. 导出 CSV
Tout = array2table(M, 'VariableNames', ...
    {'Kp','Ki','Kd','Overshoot_pct','Ts_s','Zeta','PhaseMargin_deg'});
Tout.Label = newlab;
Tout = Tout(:, {'Label','Kp','Ki','Kd','Overshoot_pct','Ts_s','Zeta','PhaseMargin_deg'});
writetable(Tout, '那个最优解那个.csv');
fprintf('\n已导出 那个最优解那个.csv\n');