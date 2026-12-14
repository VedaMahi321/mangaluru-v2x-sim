%% Merge seeds 1-5 and 6-10 of the per-floor batch; print 10-seed stats; write seeds10.csv  (SIMULATION ONLY)
cd(fileparts(mfilename('fullpath')));
A = load('mg_batch_floor_results.mat');  B = load('mg_batch_floor_results_s6to10.mat');
assert(isequal(A.modes,B.modes));
R = [A.R; B.R];  seeds = [A.seeds B.seeds];  modes = A.modes;  n = numel(seeds);  d = 2;
ix = find(R{1,1}.dList == d);  tq = tinv(0.975,n-1);
f = {'recR','recV','recF','recC','ldR','ldV','ldF','ldC','faR','faV','faF','faC'};
fid = fopen('seeds10.csv','w');  fprintf(fid,'seed,mode,nEv,%s\n',strjoin(f,','));
for s = 1:n
    for m = 1:numel(modes)
        r = R{s,m};  v = zeros(1,numel(f));
        for q = 1:numel(f)
            x = r.(f{q});  if numel(x)>1, x = x(ix); end
            v(q) = x;
        end
        fprintf(fid,'%d,%s,%d,%s\n',seeds(s),modes{m},r.nEv,strjoin(arrayfun(@(z) sprintf('%.4f',z),v,'UniformOutput',false),','));
    end
end
fclose(fid);
g = @(m,fn) arrayfun(@(s) R{s,m}.(fn)(min(end,ix)), 1:n);
fprintf('=== %d seeds, GNSS 3 m, d<=%g m, total events %d ===\n', n, d, sum(arrayfun(@(s) R{s,1}.nEv,1:n)));
fprintf('Radar alone: recall %.1f +/- %.1f %% (min %.1f, max %.1f)\n', mean(g(1,'recR')), tq*std(g(1,'recR'))/sqrt(n), min(g(1,'recR')), max(g(1,'recR')));
for m = 1:numel(modes)
    a = g(m,'recF')-g(1,'recR');
    fprintf('%-15s fused recall %.1f +/- %.1f | gain over radar %+.1f +/- %.1f pts | lead gain %+.2f +/- %.2f s | false warn/ego-h %.0f\n', modes{m}, ...
        mean(g(m,'recF')), tq*std(g(m,'recF'))/sqrt(n), mean(a), tq*std(a)/sqrt(n), ...
        mean(g(m,'ldF')-g(1,'ldR')), tq*std(g(m,'ldF')-g(1,'ldR'))/sqrt(n), mean(g(m,'faF')));
end
