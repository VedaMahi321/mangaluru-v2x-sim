%% C-V2X vs 802.11p-era assumed link: 10-seed paired comparison; writes seeds10_cv2x.csv  (SIMULATION ONLY)
cd(fileparts(mfilename('fullpath')));
A = load('mg_batch_floor_results.mat');  B = load('mg_batch_floor_results_s6to10.mat');  C = load('mg_batch_cv2x_results.mat');
Rb = [A.R(:,1); B.R(:,1)];                       % logistic baseline, seeds 1-10
n = numel(C.seeds);  d = 2;  ix = find(Rb{1}.dList == d);  tq = tinv(0.975,n-1);
f = {'recR','recV','recF','recC','ldR','ldV','ldF','ldC','faR','faV','faF','faC'};
fid = fopen('seeds10_cv2x.csv','w');  fprintf(fid,'seed,mode,nEv,%s\n',strjoin(f,','));
for s = 1:n
    for m = 1:numel(C.modes)
        r = C.R{s,m};  v = zeros(1,numel(f));
        for q = 1:numel(f), x = r.(f{q}); if numel(x)>1, x = x(ix); end, v(q) = x; end
        fprintf(fid,'%d,%s,%d,%s\n',C.seeds(s),C.modes{m},r.nEv,strjoin(arrayfun(@(z) sprintf('%.4f',z),v,'UniformOutput',false),','));
    end
end
fclose(fid);
gb = @(fn) cellfun(@(r) r.(fn)(min(end,ix)), Rb)';
gc = @(m,fn) arrayfun(@(s) C.R{s,m}.(fn)(min(end,ix)), 1:n);
fprintf('=== %d seeds, GNSS 3 m, d<=%g m ===\nRadar alone recall %.1f +/- %.1f %%\n', n, d, mean(gb('recR')), tq*std(gb('recR'))/sqrt(n));
fprintf('Assumed logistic link: fused recall %.1f +/- %.1f | lead gain %+.2f s | false warn/ego-h %.0f\n', mean(gb('recF')), tq*std(gb('recF'))/sqrt(n), mean(gb('ldF')-gb('ldR')), mean(gb('faF')));
for m = 1:numel(C.modes)
    a = gc(m,'recF')-gb('recF');  b = gc(m,'recF')-gb('recR');  l = gc(m,'ldF')-gb('ldR');
    fprintf('%-16s fused recall %.1f +/- %.1f | raw V2X recall %.1f | gain over radar %+.1f +/- %.1f pts | lead gain %+.2f +/- %.2f s | false warn/ego-h %.0f | vs logistic (paired) %+.1f +/- %.1f pts\n', ...
        C.modes{m}, mean(gc(m,'recF')), tq*std(gc(m,'recF'))/sqrt(n), mean(gc(m,'recV')), mean(b), tq*std(b)/sqrt(n), mean(l), tq*std(l)/sqrt(n), mean(gc(m,'faF')), mean(a), tq*std(a)/sqrt(n));
end
