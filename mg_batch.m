%% MANGALORE BATCH  (SIMULATION ONLY)
% Runs mg_traffic_sim + mg_v2x_layer for several traffic seeds and GNSS errors
% with no figures, then reports mean and 95% confidence interval across seeds.
% Expect roughly 5-10 minutes per seed. Results saved to mg_batch_results.mat.
% Each seed is a different random traffic, route set and noise draw, so the
% spread reflects scenario variability, not just noise on one scenario.

seeds   = 1:5;
sigList = [3 1];                       % GNSS error (m), ASSUMED
dShow   = [1 2 3];                     % V2X thresholds (m) to report

cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);
cleanup = onCleanup(@() cleanBatch());

R = cell(numel(seeds), numel(sigList));
t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    for g = 1:numel(sigList)
        setappdata(0,'mgSigG',sigList(g));
        runIsolated('mg_v2x_layer');
        R{s,g} = getappdata(0,'mgResult');
        fprintf('seed %d, GNSS %.1f m done (%.1f min elapsed)\n', seeds(s), sigList(g), toc(t0)/60);
    end
end
save(fullfile(pwd,'mg_batch_results.mat'),'R','seeds','sigList');

%% Summary: mean +/- 95% CI across seeds
n = numel(seeds);  tq = tinv(0.975, n-1);
ci = @(x) tq*std(x)/sqrt(numel(x));
fmt = @(x) sprintf('%6.1f +/- %4.1f', mean(x), ci(x));
for g = 1:numel(sigList)
    Rg = [R{:,g}];
    [~,ix] = ismember(dShow, R{1,g}.dList);
    fprintf('\n=== GNSS error %.1f m, %d seeds, %d events total, %.1f ego-hours total ===\n', ...
        sigList(g), n, sum([Rg.nEv]), sum([Rg.hours]));
    fprintf('%-24s %-16s %-16s %-16s\n', 'method', 'recall %', 'lead s', 'false warn /ego-h');
    fprintf('%-24s %-16s %-16s %-16s\n', 'Radar (real gate)', fmt([Rg.recR]), fmt([Rg.ldR]), fmt([Rg.faR]));
    for q = 1:numel(dShow)
        rv = arrayfun(@(r) r.recV(ix(q)), Rg);  lv = arrayfun(@(r) r.ldV(ix(q)), Rg);  fv = arrayfun(@(r) r.faV(ix(q)), Rg);
        rc = arrayfun(@(r) r.recC(ix(q)), Rg);  lc = arrayfun(@(r) r.ldC(ix(q)), Rg);  fc = arrayfun(@(r) r.faC(ix(q)), Rg);
        fprintf('%-24s %-16s %-16s %-16s\n', sprintf('V2X d<=%g m', dShow(q)), fmt(rv), fmt(lv), fmt(fv));
        fprintf('%-24s %-16s %-16s %-16s\n', sprintf('Radar+V2X d<=%g m', dShow(q)), fmt(rc), fmt(lc), fmt(fc));
    end
end
fprintf('\nAll sensor, link and GNSS parameters are ASSUMED; trends only, not field results.\n');

%% Local functions
function runIsolated(name)
% Scripts start with "clear"; running them in their own workspace protects this file's variables.
eval(name);
end

function cleanBatch()
if isappdata(0,'mgBatch'), rmappdata(0,'mgBatch'); end
end
