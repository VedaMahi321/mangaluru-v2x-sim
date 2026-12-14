%% 802.11p (DSRC, 10 MHz) PACKET ERROR RATE vs SNR  (SIMULATION, WLAN Toolbox)
% Replaces the assumed logistic packet-error curve of the V2X layer by a link-level result.
% Safety message: PSDU 200 bytes, 6 Mb/s (BPSK 1/2), 10 MHz. Two channels:
%   AWGN             : ideal reference
%   V2V fading       : 3-tap Rayleigh, delays [0 100 200] ns, gains [0 -3 -6] dB, 300 Hz Doppler
%                      (ASSUMED profile, not a measured V2V channel); channel estimated from the
%                      preamble only, as 802.11p does, so fast fading degrades the data symbols.
% Output: mg_wlan_per.mat  (snr dB, per_awgn, per_fade, nPkt). Self-check at the end.
% Run time: a few minutes with Parallel Computing Toolbox (parfor over SNR).
function mg_wlan_per(nPkt)
if nargin < 1, nPkt = 1500; end
rng(1);
cfg = wlanNonHTConfig('ChannelBandwidth','CBW10','MCS',0,'PSDULength',200);
fs  = wlanSampleRate(cfg);
ind = wlanFieldIndices(cfg);
snr = 0:1:16;
perA = zeros(size(snr));  perF = zeros(size(snr));
parfor i = 1:numel(snr)
    ch = comm.RayleighChannel('SampleRate',fs,'PathDelays',[0 100 200]*1e-9, ...
        'AveragePathGains',[0 -3 -6],'MaximumDopplerShift',300,'PathGainsOutputPort',false);
    eA = 0;  eF = 0;
    for p = 1:nPkt
        bits = randi([0 1], cfg.PSDULength*8, 1, 'int8');
        tx = wlanWaveformGenerator(bits, cfg);
        tx = [tx; zeros(40,1)];                         % tail so the channel delay does not clip
        sp = mean(abs(tx).^2);  nv = sp/10^(snr(i)/10);
        rxA = tx + sqrt(nv/2)*(randn(size(tx)) + 1i*randn(size(tx)));
        reset(ch);  rxF = ch(tx);  rxF = rxF*sqrt(sp/mean(abs(rxF).^2));     % unit mean power per packet
        rxF = rxF + sqrt(nv/2)*(randn(size(tx)) + 1i*randn(size(tx)));
        eA = eA + ~decodeOK(rxA, cfg, ind, nv, bits);
        eF = eF + ~decodeOK(rxF, cfg, ind, nv, bits);
    end
    perA(i) = eA/nPkt;  perF(i) = eF/nPkt;
    fprintf('SNR %2d dB: PER AWGN %.3f | fading %.3f\n', snr(i), perA(i), perF(i));
end
save(fullfile(fileparts(mfilename('fullpath')),'mg_wlan_per.mat'),'snr','perA','perF','nPkt');
% self-check: PER must fall with SNR and the fading curve must not beat AWGN overall
assert(perA(1) > 0.9 && perA(end) < 0.05, 'AWGN curve not sane');
assert(mean(perF) >= mean(perA), 'fading better than AWGN: receiver/channel bug');
disp('mg_wlan_per self-check passed.');
end

function ok = decodeOK(rx, cfg, ind, nv, bits)
lltf = rx(ind.LLTF(1):ind.LLTF(2));
chEst = wlanLLTFChannelEstimate(wlanLLTFDemodulate(lltf, cfg), cfg);
data = rx(ind.NonHTData(1):ind.NonHTData(2));
out = wlanNonHTDataRecover(data, chEst, nv, cfg);
ok = isequal(out, bits);
end
