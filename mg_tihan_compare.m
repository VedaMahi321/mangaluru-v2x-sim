%% LINK-BUDGET CHECK vs TiHAN-V2X (IEEE DataPort, DOI 10.21227/f2kd-9g03)  (SIMULATION vs MEASURED)
% Compares our line-of-sight V2X link model (mg_fusion2_layer.m: 5.9 GHz, Pt 23 dBm, G 3 dBi, 10 MHz,
% noise figure 9 dB, 3 dB shadowing) with the measured V2V records: SNR vs distance and PER vs distance.
% Usage:  mg_tihan_compare('FinalV2V_Dataset.csv')   % file from the dataset zip (needs a DataPort login)
%         mg_tihan_compare('selftest')                % synthetic file, only checks the code runs
% FOUND 31 Oct 2026: the dataset SNR, Path_Loss, Rx_Power columns are NOT physical (noise -347 dBm, path loss ~60 dB above free space), so the SNR rows below are meaningless; only the PER-vs-distance columns are usable.
% Caveat: TiHAN is C-V2X with its own power/antennas, ours is an 802.11p-style stand-in, so a gap in
% ABSOLUTE SNR says "re-tune Pt/G/noise to the measured radio", not "model wrong". The SLOPE of SNR vs
% log10(distance) (path-loss exponent) is the transferable check.
function mg_tihan_compare(csv)
if nargin < 1, csv = 'FinalV2V_Dataset.csv'; end
here = fileparts(mfilename('fullpath'));  rng(1);
if strcmp(csv,'selftest')
    n = 4000;  d = 5 + 295*rand(n,1);  snr = 23+6-(20*log10(4*pi*d*5.9e9/3e8)) - (-174+70+9) + 4*randn(n,1);
    T = table(d, snr, 1./(1+exp((snr-3)/1.2)), 'VariableNames', {'Distance_m','SNR_dB','PER'});
    csv = fullfile(tempdir,'tihan_selftest.csv');  writetable(T, csv);
end
T = readtable(csv, 'VariableNamingRule','preserve');
dc = findCol(T,'dist');  sc = findCol(T,'snr');  pc = findCol(T,'per|packet.?error');
d = T.(dc);  snr = T.(sc);  per = T.(pc);
if max(per) > 1.5, per = per/100; end                         % percent -> fraction
ok = isfinite(d) & isfinite(snr) & isfinite(per) & d > 0;  d = d(ok); snr = snr(ok); per = per(ok);
fprintf('TiHAN rows used: %d | distance %.0f-%.0f m | SNR %.1f to %.1f dB | mean PER %.3f\n', ...
    numel(d), min(d), max(d), min(snr), max(snr), mean(per));

% --- our model, line of sight only (no building penalty), same formulas as v2xRx ---
f = 5.9e9; Pt = 23; G = 3; noise = -174 + 10*log10(10e6) + 9;
mSNR = @(dd) Pt + 2*G - 20*log10(4*pi*max(dd,1)*f/3e8) - noise + 3*randn(size(dd));
W = load(fullfile(here,'mg_wlan_per.mat'));
edges = linspace(min(d), min(max(d),1000), 11);  mid = (edges(1:end-1)+edges(2:end))/2;
r = struct('dS',nan(1,10),'mS',nan(1,10),'dP',nan(1,10),'lP',nan(1,10),'aP',nan(1,10),'fP',nan(1,10));
for b = 1:10
    k = d >= edges(b) & d < edges(b+1);
    if nnz(k) < 5, continue; end
    r.dS(b) = mean(snr(k));  r.dP(b) = mean(per(k));
    x = mSNR(mid(b)*ones(5000,1));  r.mS(b) = mean(x);
    r.lP(b) = mean(1./(1+exp((x-4)/1.2)));
    r.aP(b) = mean(interp1(W.snr, W.perA, x, 'linear', 0) .* (x >= 0) + (x < 0));
    r.fP(b) = mean(interp1(W.snr, W.perF, x, 'linear', 0) .* (x >= 0) + (x < 0));
end
v = ~isnan(r.dS);
pd = polyfit(log10(mid(v)), r.dS(v), 1);  pm = polyfit(log10(mid(v)), r.mS(v), 1);
fprintf('SNR slope per decade of distance: measured %.1f dB, model %.1f dB (free space = -20)\n', pd(1), pm(1));
fprintf('Mean SNR offset (model - measured): %+.1f dB  -> shift Pt/G by this to match the measured radio\n', mean(r.mS(v)-r.dS(v)));
fprintf('%8s %9s %9s | %9s %9s %9s %9s\n','dist m','SNR meas','SNR mod','PER meas','logistic','11p AWGN','11p fade');
for b = find(v), fprintf('%8.0f %9.1f %9.1f | %9.3f %9.3f %9.3f %9.3f\n', mid(b), r.dS(b), r.mS(b), r.dP(b), r.lP(b), r.aP(b), r.fP(b)); end
figure('Name','TiHAN vs model'); subplot(1,2,1); plot(mid(v),r.dS(v),'ko-',mid(v),r.mS(v),'b.-'); grid on
xlabel('distance (m)'); ylabel('mean SNR (dB)'); legend('TiHAN measured','our model (LOS)'); title('Link budget');
subplot(1,2,2); plot(mid(v),r.dP(v),'ko-',mid(v),r.lP(v),'b.-',mid(v),r.aP(v),'g.-',mid(v),r.fP(v),'r.-'); grid on
xlabel('distance (m)'); ylabel('PER'); legend('TiHAN measured','logistic','802.11p AWGN','802.11p fading'); title('Packet error');
save(fullfile(here,'mg_tihan_compare.mat'),'r','mid','pd','pm');
end

function c = findCol(T, pat)
names = T.Properties.VariableNames;  i = find(~cellfun(@isempty, regexpi(names, pat, 'once')), 1);
assert(~isempty(i), 'No column matching "%s". Columns: %s', pat, strjoin(names, ', '));
c = names{i};
end
