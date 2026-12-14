%% MANGALORE FUSION BATCH  (SIMULATION ONLY)
% Runs mg_traffic_sim + mg_fusion_layer for several traffic seeds, GNSS errors and
% V2X penetration rates, no figures. Reports differences from radar alone PAIRED BY
% SEED (same traffic) with 95% confidence intervals, plus position-error RMSE.
% Expect roughly 10-15 minutes per seed per GNSS/penetration pair set. Saved to
% mg_batch_fusion_results.mat. Use seeds 1:5 to reuse the traffic of mg_batch.

seeds     = 1:5;
sigList   = [3 1];            % GNSS error (m), ASSUMED
equipList = 1;                % V2X penetration; try [1 0.3] for a mixed fleet (doubles run time)
dShow     = [1 2 3];

cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);
cleanup = onCleanup(@() cleanBatch());

R = cell(numel(seeds), numel(sigList), numel(equipList));
t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    for g = 1:numel(sigList)
        for e = 1:numel(equipList)
            setappdata(0,'mgSigG',sigList(g));  setappdata(0,'mgEquip',equipList(e));
            runIsolated('mg_fusion_layer');
            R{s,g,e} = getappdata(0,'mgResult');
            fprintf('seed %d, GNSS %.1f m, penetration %.0f%% done (%.1f min elapsed)\n', seeds(s), sigList(g), 100*equipList(e), toc(t0)/60);
        end
    end
end
save(fullfile(pwd,'mg_batch_fusion_results.mat'),'R','seeds','sigList','equipList');

n = numel(seeds);  tq = tinv(0.975, n-1);
for g = 1:numel(sigList)
    for e = 1:numel(equipList)
        Rg = [R{:,g,e}];
        [~,ix] = ismember(dShow, R{1,g,e}.dList);
        fprintf('\n=== GNSS %.1f m, V2X penetration %.0f%%, %d seeds, %d events, %.1f ego-hours ===\n', ...
            sigList(g), 100*equipList(e), n, sum([Rg.nEv]), sum([Rg.hours]));
        sse = zeros(2,3);  cnt = zeros(1,3);
        for q = 1:numel(Rg), sse = sse + Rg(q).sse;  cnt = cnt + Rg(q).cnt; end
        rm = sqrt(sse./max(cnt,1));
        fprintf('Relative-position RMSE (m): radar-visible raw %.2f -> fused %.2f | not visible (bias-corrected) raw %.2f -> fused %.2f | n = %d / %d / %d\n', ...
            rm(1,1), rm(2,1), rm(1,2), rm(2,2), cnt);
        fprintf('Radar alone: recall %.1f +/- %.1f %%, lead %.2f s, false warn %.0f /ego-h\n', ...
            mean([Rg.recR]), tq*std([Rg.recR])/sqrt(n), mean([Rg.ldR]), mean([Rg.faR]));
        fprintf('Differences from radar alone, paired by seed (mean +/- 95%% CI):\n');
        fprintf('%-26s %-20s %-18s %-20s\n', 'method', 'recall (pts)', 'lead (s)', 'false warn /ego-h');
        for q = 1:numel(dShow)
            for m = 1:3
                switch m
                    case 1, nm = 'raw V2X';          rec = 'recV'; ld = 'ldV'; fa = 'faV';
                    case 2, nm = 'fused V2X';        rec = 'recF'; ld = 'ldF'; fa = 'faF';
                    case 3, nm = 'radar + fused V2X'; rec = 'recC'; ld = 'ldC'; fa = 'faC';
                end
                a = arrayfun(@(r) r.(rec)(ix(q)), Rg) - [Rg.recR];
                b = arrayfun(@(r) r.(ld)(ix(q)),  Rg) - [Rg.ldR];
                c = arrayfun(@(r) r.(fa)(ix(q)),  Rg) - [Rg.faR];
                fprintf('%-26s %+6.1f +/- %-8.1f %+5.1f +/- %-8.1f %+6.0f +/- %-6.0f\n', sprintf('%s d<=%g m', nm, dShow(q)), ...
                    mean(a), tq*std(a)/sqrt(n), mean(b), tq*std(b)/sqrt(n), mean(c), tq*std(c)/sqrt(n));
            end
        end
    end
end
fprintf('\nAll sensor, link, GNSS and fusion-tuning values are ASSUMED; trends only, not field results.\n');

%% Local functions
function runIsolated(name)
% Scripts start with "clear"; running them in their own workspace protects this file's variables.
eval(name);
end

function cleanBatch()
for nm = ["mgBatch","mgEquip"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
