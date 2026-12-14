%% PER-FLOOR BATCH (TiHAN measured PER vs distance as a minimum)  (SIMULATION ONLY)
% Same traffic seeds, same fusion v2 layer, three packet-error models:
%   logistic : the assumed curve used so far
%   awgn     : 802.11p link-level PER vs SNR, AWGN   (mg_wlan_per.m)
%   fade     : 802.11p link-level PER vs SNR, 3-tap Rayleigh fading, 300 Hz Doppler (ASSUMED profile)
% Differences are PAIRED BY SEED with 95% t-CIs. Needs mg_wlan_per.mat. Saved to mg_batch_floor_results.mat.
% Run time: roughly 1 hour for the defaults.

seeds = 6:10;  sigG = 3;  modes = {'logistic','logistic_floor','fade_floor'};  d = 2;   % d: V2X CPA threshold shown (m)
cd(fileparts(mfilename('fullpath')));
assert(isfile('mg_tihan_per.mat') && isfile('mg_wlan_per.mat'), 'Run mg_tihan_table and mg_wlan_per first.');
setappdata(0,'mgBatch',true);  setappdata(0,'mgSigG',sigG);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);
cleanup = onCleanup(@() cleanBatch());
R = cell(numel(seeds), numel(modes));  t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    for m = 1:numel(modes)
        setappdata(0,'mgPerMode',modes{m});
        runIsolated('mg_fusion2_layer');
        R{s,m} = getappdata(0,'mgResult');
        fprintf('seed %d, %s done (%.1f min)\n', seeds(s), modes{m}, toc(t0)/60);
    end
end
save('mg_batch_floor_results_s6to10.mat','R','seeds','modes','sigG');

n = numel(seeds);  tq = tinv(0.975, n-1);
ix = find(R{1,1}.dList == d);
get = @(m,f) arrayfun(@(s) R{s,m}.(f)(ix), 1:n);
fprintf('\n=== GNSS %.1f m, V2X threshold d<=%g m, %d seeds (mean +/- 95%% CI) ===\n', sigG, d, n);
fprintf('Radar alone (same in all models): recall %.1f%%\n', mean(arrayfun(@(s) R{s,1}.recR, 1:n)));
for m = 1:numel(modes)
    fprintf('%-9s  raw V2X recall %5.1f +/- %.1f | fused V2X recall %5.1f +/- %.1f | fused false warn/ego-h %5.0f\n', modes{m}, ...
        mean(get(m,'recV')), tq*std(get(m,'recV'))/sqrt(n), mean(get(m,'recF')), tq*std(get(m,'recF'))/sqrt(n), mean(get(m,'faF')));
end
for m = 2:numel(modes)
    a = get(m,'recF') - get(1,'recF');  b = get(m,'ldF') - get(1,'ldF');
    fprintf('fused V2X, %s minus logistic (paired): recall %+.1f +/- %.1f pts, lead %+.2f +/- %.2f s\n', modes{m}, ...
        mean(a), tq*std(a)/sqrt(n), mean(b), tq*std(b)/sqrt(n));
end
fprintf('\nAll values are SIMULATION; the fading profile and the rest of the link budget are ASSUMED.\n');

function runIsolated(name)
eval(name);
end

function cleanBatch()
for nm = ["mgBatch","mgEquip","mgUseEgo","mgPerMode"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
