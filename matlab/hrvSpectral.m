function [ok, lf, hf] = hrvSpectral(bt, br, bIdxNext, bN, BEATS, MIN_BEATS, ...
    SPAN_MS, MIN_SPAN_MS, FFT_N, FS_HZ, LF_LO, LF_HI, HF_HI)
%HRVSPECTRAL Port of hrv.c's tachogram_resample() + the spectral half of
%   HRV_UpdateSpectral(): resample the beat history onto an even 4 Hz
%   grid, detrend, Hann-window, real FFT, integrate LF/HF band power.
%
%   bt, br          beat-history ring buffers (1 x BEATS): time (ms), RR (ms)
%   bIdxNext        h->b_idx AFTER the latest beat's insertion (1-indexed)
%   bN              h->b_n (entries valid so far, saturates at BEATS)
%
%   ok = false (lf/hf undefined) if there isn't enough history yet, exactly
%   mirroring tachogram_resample()'s two refusal conditions.

    ok = false; lf = 0; hf = 0;
    if bN < MIN_BEATS, return; end

    if bN == BEATS
        start0 = bIdxNext - 1;
    else
        start0 = 0;
    end
    last0 = mod(start0 + bN - 1, BEATS);

    tEnd = bt(last0 + 1);
    tBeg = bt(start0 + 1);
    if (tEnd - tBeg) < MIN_SPAN_MS, return; end

    if tEnd >= SPAN_MS
        g0 = tEnd - SPAN_MS;
    else
        g0 = 0;   % clamp: window not yet full SPAN_MS wide (see hrv.c comment)
    end
    dtMs = 1000 / FS_HZ;

    grid = zeros(FFT_N, 1);
    j = 0;   % 0-indexed offset from start0, walked forward once (as in the C)
    for i = 0:(FFT_N - 1)
        tg = g0 + i * dtMs;

        while (j + 1) < bN
            k1 = mod(start0 + j + 1, BEATS);
            if bt(k1 + 1) > tg, break; end
            j = j + 1;
        end

        ka = mod(start0 + j, BEATS);
        ta = bt(ka + 1); ra = br(ka + 1);

        if (j + 1) >= bN
            grid(i + 1) = ra;   % past the end of the beat history
            continue
        end

        kb = mod(start0 + j + 1, BEATS);
        tb = bt(kb + 1); rb = br(kb + 1);

        if tg <= ta
            grid(i + 1) = ra;          % before the first beat
        elseif tb <= ta
            grid(i + 1) = ra;          % degenerate, no divide
        else
            frac = (tg - ta) / (tb - ta);
            grid(i + 1) = ra + frac * (rb - ra);
        end
    end

    % --- Detrend, Hann window (accumulate S2 = sum(w^2) for PSD norm) ----
    grid = grid - mean(grid);
    w  = 0.5 * (1 - cos(2 * pi * (0:FFT_N - 1)' / (FFT_N - 1)));
    s2 = sum(w .^ 2);
    grid = grid .* w;

    % --- Real FFT + one-sided PSD band integration ----
    % arm_rfft_fast_f32 is an unnormalized forward DFT, same convention as
    % MATLAB's fft() -- X(k+1) here is X[k] in hrv.c's 0-indexed bin math.
    X = fft(grid);
    df = FS_HZ / FFT_N;
    scale = 2 / (FS_HZ * s2);

    lfAcc = 0; hfAcc = 0;
    for k = 1:(FFT_N / 2 - 1)
        f = k * df;
        if f >= HF_HI, break; end
        if f < LF_LO, continue; end
        p = (abs(X(k + 1))^2) * scale * df;
        if f < LF_HI
            lfAcc = lfAcc + p;
        else
            hfAcc = hfAcc + p;
        end
    end

    lf = lfAcc; hf = hfAcc;
    ok = true;
end
