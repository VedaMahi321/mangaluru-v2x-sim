%% DENSITY SWEEP: phantom background V2X transmitters (density x(1+m)), MAC on, sensing blindness on, 5 subchannels  (SIMULATION ONLY)
% Seeds 1-3 only (about 41 min per seed at m = 5). Paired against the same seeds at real density from mg_batch_blind_results.mat
% (column 1 = Nc 5, blindness on) and against MAC off from mg_batch_mac_results.mat (column 1). Saves after every run.

seeds = 1:3;  mults = [2 5];  sigG = 3;  d = 2;
cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);  setappdata(0,'mgSigG',sigG);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);
cleanup = onCleanup(@() cleanBatch());
R = cell(numel(seeds), numel(mults));  t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    setappdata(0,'mgPerMode','cv2x_fade');  setappdata(0,'mgMac',true);  setappdata(0,'mgMacNc',5);  setappdata(0,'mgMacBlind',true);
    for m = 1:numel(mults)
        setappdata(0,'mgPhantom',mults(m));
        runIsolated('mg_fusion2_layer');
        R{s,m} = getappdata(0,'mgResult');
        fprintf('seed %d, phantom x%g done (%.1f min)\n', seeds(s), mults(m), toc(t0)/60);
        save('mg_batch_density_results.mat','R','seeds','mults','sigG');
    end
end

n = numel(seeds);  tq = tinv(0.975, n-1);
ix = find(R{1,1}.dList == d);
get = @(m,f) arrayfun(@(s) R{s,m}.(f)(ix), 1:n);
B = load('mg_batch_blind_results.mat');  A = load('mg_batch_mac_results.mat');
base = arrayfun(@(s) B.R{s,1}.recF(ix), 1:n);   % real density, MAC on, blind, Nc 5
off  = arrayfun(@(s) A.R{s,1}.recF(ix), 1:n);   % MAC off
fprintf('\n=== GNSS %.1f m, d<=%g m, seeds %s (mean +/- 95%% CI, n=%d; wide because n is small) ===\n', sigG, d, mat2str(seeds), n);
fprintf('MAC off (same seeds)            : fused V2X recall %5.1f\n', mean(off));
fprintf('MAC on, real density, blind     : fused V2X recall %5.1f\n', mean(base));
for m = 1:numel(mults)
    a = get(m,'recF') - base;  c = get(m,'recF') - off;
    fprintf('phantom x%-2g (density x%g)       : fused V2X recall %5.1f +/- %.1f | lead %.2f s | vs real density %+.1f +/- %.1f | vs MAC off %+.1f +/- %.1f\n', ...
        mults(m), 1+mults(m), mean(get(m,'recF')), tq*std(get(m,'recF'))/sqrt(n), mean(get(m,'ldF')), mean(a), tq*std(a)/sqrt(n), mean(c), tq*std(c)/sqrt(n));
    L = zeros(size(R{1,m}.lk));  for s = 1:n, L = L + R{s,m}.lk; end
    fprintf('loss share by distance bin (rows: received, half-duplex, collision, noise/prop):\n');  disp(round(1000*L./sum(L,1))/10);
end
fprintf('\nAll values are SIMULATION; phantoms copy real trajectories with random offsets (not road-constrained); link profile and MAC details are ASSUMED.\n');

function runIsolated(name)
eval(name);
end

function cleanBatch()
for nm = ["mgBatch","mgEquip","mgUseEgo","mgPerMode","mgMac","mgMacNc","mgMacBlind","mgPhantom"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
