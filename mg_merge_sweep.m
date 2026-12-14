%% Merge the three sweep workers; print/save the one-at-a-time sensitivity table  (SIMULATION ONLY)
root = fullfile(fileparts(fileparts(mfilename('fullpath'))),'sweep_work');
Rall = {};  cfg = [];
for w = ["w1","w2","w3"]
    f = fullfile(root,w,"mg_sweep_"+w+".mat");  if ~isfile(f), continue; end
    X = load(f);  cfg = X.cfg;
    for s = 1:size(X.R,1), if ~isempty(X.R{s,end}), Rall(end+1,:) = X.R(s,:); end, end   %#ok<AGROW>
end
n = size(Rall,1);  tq = tinv(0.975,max(n-1,1));  d = 2;  ix = find(Rall{1,1}.dList == d);
fid = fopen(fullfile(fileparts(mfilename('fullpath')),'sweep_summary.csv'),'w');
fprintf(fid,'config,n_seeds,radar_recall,fused_recall,gain_pts,gain_ci,lead_gain_s,false_warn_per_ego_h,raw_v2x_recall\n');
fprintf('%d seeds complete for every config (V2X threshold d<=%g m)\n',n,d);
for c = 1:numel(cfg)
    g = @(fn) arrayfun(@(s) Rall{s,c}.(fn)(min(end,ix)), 1:n);
    gain = g('recF') - g('recR');
    fprintf('%-15s radar %5.1f | fused %5.1f | gain %+5.1f +/- %4.1f pts | lead %+.2f s | false warn %5.0f | raw V2X %5.1f\n', ...
        cfg(c).name, mean(g('recR')), mean(g('recF')), mean(gain), tq*std(gain)/sqrt(n), mean(g('ldF')-g('ldR')), mean(g('faF')), mean(g('recV')));
    fprintf(fid,'%s,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%.0f,%.2f\n',cfg(c).name,n,mean(g('recR')),mean(g('recF')),mean(gain),tq*std(gain)/sqrt(n),mean(g('ldF')-g('ldR')),mean(g('faF')),mean(g('recV')));
end
fclose(fid);
