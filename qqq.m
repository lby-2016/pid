% =========================================================
% 被控对象：G(s) = 1 / (s*(s+1)*(s+3))
% =========================================================
clear; clc;
disp('将分 100 次计算并整合到 1 个文件...');

filename = 'matlab_data.js';
% 初始化文件
fid = fopen(filename, 'w', 'n', 'utf-8');
fprintf(fid, 'window.MATLAB_DATA = {\n');
fclose(fid);

s = tf('s');
G = 1 / (s * (s + 1) * (s + 3));

Kp_range = 0:0.1:20;    % 201
Ki_range = 0.1:0.1:5;   % 50
Kd_range = 0:0.1:10;    % 101

% 将 Kp 分成 100 份
chunk_size = ceil(length(Kp_range) / 100);

count_total = 0;

for c = 1:100
    start_idx = (c-1) * chunk_size + 1;
    end_idx = min(c * chunk_size, length(Kp_range));
    
    if start_idx > length(Kp_range), break; end
    current_Kp = Kp_range(start_idx:end_idx);
    
    % 追加模式打开文件
    fid = fopen(filename, 'a', 'n', 'utf-8');
    
    for i = 1:length(current_Kp)
        for j = 1:length(Ki_range)
            for k = 1:length(Kd_range)
                Kp = current_Kp(i);
                Ki = Ki_range(j);
                Kd = Kd_range(k);
                
                C = Kp + Ki/s + Kd*s;
                T = feedback(G*C, 1);
                
                info = stepinfo(T, 'SettlingTimeThreshold', 0.02);
                ov = info.Overshoot;
                ts = info.SettlingTime;
               
                if isinf(ov) || isnan(ov) || ov > 100
                    ov = 100;
                end
                if isinf(ts) || isnan(ts) || ts > 50
                    ts = 50;
                end
                
                key = sprintf('%.1f_%.1f_%.1f', Kp, Ki, Kd);
                fprintf(fid, '"%s":{"over":%.2f,"ts":%.2f},\n', key, ov, ts);
                count_total = count_total + 1;
            end
        end
    end
    fclose(fid);
    
    if mod(c, 10) == 0
        fprintf('已完成 %d/100 块，共写入 %d 组数据...\n', c, count_total);
    end
end


fid = fopen(filename, 'r+', 'n', 'utf-8');
fseek(fid, -2, 'eof');
fprintf(fid, '\n};');
fclose(fid);

disp('数据已全部整合到 matlab_data.js 中。');