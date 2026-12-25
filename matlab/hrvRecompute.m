function [valid, meanRr, sdnn, rmssd, pnn50] = hrvRecompute(rrWin, idxNextWrite, nWin, MIN_N, NN50_MS)
%HRVRECOMPUTE Port of hrv.c's static hrv_recompute(): SDNN/RMSSD/pNN50 over
%   the current ring window, walked in chronological order (RMSSD/pNN50
%   depend on successive-difference order, unlike the plain mean/SDNN).
%
%   rrWin          the ring buffer (1 x WIN), values only meaningful in
%                   [1:nWin] positions once known chronologically via idx
%   idxNextWrite    h->idx AFTER this beat's insertion (1-indexed; the
%                   position the NEXT beat will overwrite)
%   nWin            h->n (entries valid so far, saturates at WIN)

    WIN = numel(rrWin);
    if nWin < MIN_N
        valid = false; meanRr = 0; sdnn = 0; rmssd = 0; pnn50 = 0;
        return
    end

    if nWin == WIN
        start0 = idxNextWrite - 1;   % oldest sits where the next write will land
    else
        start0 = 0;                  % still filling from the front
    end

    ord = mod(start0 + (0:nWin - 1), WIN) + 1;
    v = rrWin(ord);

    meanRr = sum(v) / nWin;
    dev = v - meanRr;
    varAcc = sum(dev .^ 2);

    d = diff(v);
    diffAcc = sum(d .^ 2);
    nn50 = sum(abs(d) > NN50_MS);

    sdnn  = sqrt(varAcc / nWin);
    rmssd = sqrt(diffAcc / (nWin - 1));
    pnn50 = 100 * nn50 / (nWin - 1);
    valid = true;
end
