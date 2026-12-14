%% MAC-LAYER BATCH WITH SENSING BLINDNESS: half-duplex + same-resource collisions, paired by seed  (SIMULATION ONLY)
% Same traffic per seed, C-V2X fading link (assumed 3-tap 300 Hz), GNSS 3 m. Configs: MAC off, MAC on with 5 and 2 subchannels
% (2 subchannels = 100% resource use, a load stand-in for a denser city). Differences paired by seed, 95% t-CIs.
% Saves after every seed to mg_batch_blind_results.mat (partial results survive a crash). Roughly 3 hours.

seeds = 1:10;  sigG = 3;  d = 2;
cfgs = [1 5; 1 2];                 % [mac Nc], all with sensing blindness ON; compare with mg_batch_blind_results.mat
cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);  setappdata(0,'mgSigG',sigG);  setappdata(0,'mgUseEgo',1);  setappdata(0,'mgEquip',1);
cleanup = onCleanup(@() cleanBatch());
R = cell(numel(seeds), size(cfgs,1));  t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    setappdata(0,'mgPerMode','cv2x_fade');
    for m = 1:size(cfgs,1)
        setappdata(0,'mgMacBlind',true);  setappdata(0,'mgMac',logical(cfgs(m,1)));  setappdata(0,'mgMacNc',cfgs(m,2));
        runIsolated('mg_fusion2_layer');
        R{s,m} = getappdata(0,'mgResult');
        fprintf('seed %d, mac %d Nc %d done (%.1f min)\n', seeds(s), cfgs(m,1), cfgs(m,2), toc(t0)/60);
    end
    save('mg_batch_blind_results.mat','R','seeds','cfgs','sigG');
end

n = numel(seeds);  tq = tinv(0.975, n-1);
ix = find(R{1,1}.dList == d);
get = @(m,f) arrayfun(@(s) R{s,m}.(f)(ix), 1:n);
fprintf('\n=== GNSS %.1f m, V2X threshold d<=%g m, %d seeds (mean +/- 95%% CI) ===\n', sigG, d, n);
fprintf('Radar alone: recall %.1f%%\n', mean(arrayfun(@(s) R{s,1}.recR, 1:n)));
for m = 1:size(cfgs,1)
    fprintf('MAC %d Nc %d: fused V2X recall %5.1f +/- %.1f | lead %.2f s | false warn/ego-h %5.0f\n', cfgs(m,1), cfgs(m,2), ...
        mean(get(m,'recF')), tq*std(get(m,'recF'))/sqrt(n), mean(get(m,'ldF')), mean(get(m,'faF')));
end
B = load('mg_batch_mac_results.mat');   % earlier run: columns MAC off, Nc5, Nc2 (no blindness)
for m = 1:size(cfgs,1)
    ob = 1 + m;  g = @(f) arrayfun(@(s) B.R{s,ob}.(f)(ix), 1:n);   % same Nc without blindness
    off = arrayfun(@(s) B.R{s,1}.recF(ix), 1:n);
    a = get(m,'recF') - g('recF');  c = get(m,'recF') - off;
    fprintf('Nc %d: blind minus no-blind (paired) %+.1f +/- %.1f pts | blind minus MAC off %+.1f +/- %.1f pts\n', cfgs(m,2), ...
        mean(a), tq*std(a)/sqrt(n), mean(c), tq*std(c)/sqrt(n));
end
for m = 1:size(cfgs,1)      % loss split, summed over seeds, per distance bin
    L = zeros(size(R{1,m}.lk));  for s = 1:n, L = L + R{s,m}.lk; end
    fprintf('Nc %d loss share by distance bin (rows: received, half-duplex, collision, noise/prop):\n', cfgs(m,2));
    disp(round(1000*L./sum(L,1))/10);
end
fprintf('\nAll values are SIMULATION; link profile and MAC details are ASSUMED.\n');

function runIsolated(name)
eval(name);
end

function cleanBatch()
for nm = ["mgBatch","mgEquip","mgUseEgo","mgPerMode","mgMac","mgMacNc","mgMacBlind"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
