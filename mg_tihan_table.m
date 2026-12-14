% Build mg_tihan_per.mat: TiHAN-V2X measured mean PER vs distance (bin midpoints), used as a PER floor.
T = readtable('../TiHanX_V2XDataset-main/FinalV2V_Dataset.csv','VariableNamingRule','preserve');
T.Properties.VariableNames = strtrim(T.Properties.VariableNames);
d = T.('distance (m)');  p = T.Packet_Error_Rate;  e = [0 25 50 100 200 300 500 750 1000];
mid = (e(1:end-1)+e(2:end))/2;  per = arrayfun(@(i) mean(p(d>=e(i) & d<e(i+1))), 1:numel(mid));
assert(all(isfinite(per)) && per(1) < per(end), 'table not sane');
save(fullfile(fileparts(mfilename('fullpath')),'mg_tihan_per.mat'),'mid','per');  disp([mid; per]);
