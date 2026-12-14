%% MANGALORE FUSION v2 BATCH  (SIMULATION ONLY)
% Runs mg_traffic_sim + mg_fusion2_layer for several traffic seeds, GNSS errors and
% with the ego-level bias filter on and off (so the weighted blend and the ego
% filter can be told apart). Differences are PAIRED BY SEED with 95% CIs.
% Expect about 10-15 minutes per seed per (GNSS, ego on/off) pair, roughly 1 hour
% for the defaults. Saved to mg_batch_fusion2_results.mat.

seeds     = 1:5;
sigList   = [3 1];            % GNSS error (m), ASSUMED
egoList   = [1 0];            % ego-level bias filter on / off
equipList = 1;                % V2X penetration; try [1 0.3] for a mixed fleet
dShow     = [1 2 3];

cd(fileparts(mfilename('fullpath')));
setappdata(0,'mgBatch',true);
cleanup = onCleanup(@() cleanBatch());

R = cell(numel(seeds), numel(sigList), numel(egoList), numel(equipList));
t0 = tic;
for s = 1:numel(seeds)
    setappdata(0,'mgSeed',seeds(s));
    runIsolated('mg_traffic_sim');
    for g = 1:numel(sigList)
        for u = 1:numel(egoList)
            for e = 1:numel(equipList)
                setappdata(0,'mgSigG',sigList(g));  setappdata(0,'mgUseEgo',egoList(u));  setappdata(0,'mgEquip',equipList(e));
                runIsolated('mg_fusion2_layer');
                R{s,g,u,e} = getappdata(0,'mgResult');
                fprintf('seed %d, GNSS %.1f m, ego bias %d, penetration %.0f%% done (%.1f min elapsed)\n', ...
                    seeds(s), sigList(g), egoList(u), 100*equipList(e), toc(t0)/60);
            end
        end
    end
end
save(fullfile(pwd,'mg_batch_fusion2_results.mat'),'R','seeds','sigList','egoList','equipList');

n = numel(seeds);  tq = tinv(0.975, n-1);
names = {'radar-visible (Kalman blend)','pair bias','ego bias','no correction'};
for g = 1:numel(sigList)
    for e = 1:numel(equipList)
        fprintf('\n=== GNSS %.1f m, V2X penetration %.0f%%, %d seeds ===\n', sigList(g), 100*equipList(e), n);
        for u = 1:numel(egoList)
            Rg = [R{:,g,u,e}];
            sse = zeros(2,4);  cnt = zeros(1,4);
            for q = 1:numel(Rg), sse = sse + Rg(q).sse;  cnt = cnt + Rg(q).cnt; end
            rm = sqrt(sse./max(cnt,1));
            fprintf('\n-- ego-level bias %d: %d events. Position RMSE raw -> fused (share of reports):\n', egoList(u), sum([Rg.nEv]));
            for q = 1:4
                fprintf('     %-30s %5.2f -> %5.2f  (%4.1f%%)\n', names{q}, rm(1,q), rm(2,q), 100*cnt(q)/sum(cnt));
            end
            fprintf('     ALL reports: %5.2f -> %5.2f\n', sqrt(sum(sse(1,:))/sum(cnt)), sqrt(sum(sse(2,:))/sum(cnt)));
            [~,ix] = ismember(dShow, R{1,g,u,e}.dList);
            fprintf('   Radar alone: recall %.1f +/- %.1f %%, lead %.2f s, false warn %.0f /ego-h\n', ...
                mean([Rg.recR]), tq*std([Rg.recR])/sqrt(n), mean([Rg.ldR]), mean([Rg.faR]));
            fprintf('   Paired differences (mean +/- 95%% CI)    recall pts        lead s          false warn /ego-h\n');
            for q = 1:numel(dShow)
                for m = 1:3
                    switch m
                        case 1, nm = 'fused V2X vs radar';       rec = 'recF'; ld = 'ldF'; fa = 'faF'; base = 'R';
                        case 2, nm = 'radar+fused vs radar';     rec = 'recC'; ld = 'ldC'; fa = 'faC'; base = 'R';
                        case 3, nm = 'fused vs raw V2X';         rec = 'recF'; ld = 'ldF'; fa = 'faF'; base = 'V';
                    end
                    if base == 'R'
                        a = arrayfun(@(r) r.(rec)(ix(q)), Rg) - [Rg.recR];
                        b = arrayfun(@(r) r.(ld)(ix(q)),  Rg) - [Rg.ldR];
                        c = arrayfun(@(r) r.(fa)(ix(q)),  Rg) - [Rg.faR];
                    else
                        a = arrayfun(@(r) r.recF(ix(q)) - r.recV(ix(q)), Rg);
                        b = arrayfun(@(r) r.ldF(ix(q))  - r.ldV(ix(q)),  Rg);
                        c = arrayfun(@(r) r.faF(ix(q))  - r.faV(ix(q)),  Rg);
                    end
                    fprintf('   %-22s d<=%g m   %+6.1f +/- %-6.1f %+5.1f +/- %-5.1f %+6.0f +/- %-6.0f\n', nm, dShow(q), ...
                        mean(a), tq*std(a)/sqrt(n), mean(b), tq*std(b)/sqrt(n), mean(c), tq*std(c)/sqrt(n));
                end
            end
        end
    end
end
fprintf('\nAll sensor, link, GNSS and fusion values are ASSUMED; trends only, not field results.\n');

%% Local functions
function runIsolated(name)
% Scripts start with "clear"; running them in their own workspace protects this file's variables.
eval(name);
end

function cleanBatch()
for nm = ["mgBatch","mgEquip","mgUseEgo"]
    if isappdata(0,nm), rmappdata(0,nm); end
end
end
