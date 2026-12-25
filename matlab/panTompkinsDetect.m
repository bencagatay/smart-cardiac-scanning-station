function pt = panTompkinsDetect(rawEcg)
%PANTOMPKINSDETECT Port of pan_tompkins.c/.h, the primary QRS detector.
%   Input: raw ADC-count column vector -- Pan-Tompkins is fed RAW counts
%   in process_half() (its own 5-15 Hz band-pass rejects baseline drift;
%   do NOT pre-filter with ecgFilterProcess.m here, see that file's header).
%
%   Stages 1-4 (band-pass, derivative, squaring, moving-window integration,
%   slope tracker) are pure LTI/elementwise operations, provably identical
%   whether computed sample-by-sample or vectorized (CMSIS block calls are
%   just batched recursion), so they are vectorized for speed. Stage 5
%   (dual adaptive threshold, refractory, T-wave discrimination, search-
%   back, RR averaging, BPM smoothing) is inherently sequential and is
%   transliterated line-for-line from pan_tompkins.c's per-sample loop --
%   including its edge cases (e.g. the warmup-end sample still skipping
%   detection once, exactly as PT_ProcessBlock's `continue` does).
%
%   Returns a struct with per-sample bp/mwi/r_peak/rr_ms/searchback/
%   peak_age/bpm and the spki/npki/n_beats/n_searchback traces sqi.c's
%   port needs (SQI_Update reads g_pt.spki/npki *after* that sample's
%   beat, if any, was confirmed -- these traces already reflect that).

    x = double(rawEcg(:));
    n = numel(x);

    % ---- Constants (pan_tompkins.h) ----
    MWI_WIN       = 150;
    REFRACTORY    = 200;
    SLOPE_WIN     = 30;
    RR_HIST       = 8;
    TWAVE_RR_MS   = 360;
    TWAVE_SLOPE   = 0.5;
    RR_LOW_FRAC   = 0.92;
    RR_HIGH_FRAC  = 1.16;
    RR_MISS_FRAC  = 1.66;
    RR_MISS_CAP   = 1800;
    WARMUP_N      = 1500;

    ALPHA_PEAK    = 0.125;
    ALPHA_KEEP    = 0.875;
    ALPHA_SB_PEAK = 0.25;
    ALPHA_SB_KEEP = 0.75;
    THR_FRACTION  = 0.25;
    THR2_FRACTION = 0.5;
    BPM_SMOOTH    = 0.6;

    % ---- Stage 1: band-pass, 5-15 Hz Butterworth, 2 biquad sections ----
    % scipy.signal.butter(2,[5,15],'bandpass',fs=1000). CMSIS DF1 convention
    % here is y = b0 x + b1 x1 + b2 x2 + a1 y1 + a2 y2 (a1/a2 already sign-
    % negated per pan_tompkins.c's comment) -> filter() denominator is
    % [1, -a1, -a2] (opposite sign convention from ecg_filter.h's notch,
    % which uses the "minus A1/A2" form directly -- don't mix them up).
    sec = [0.0009446918,  0.0018893837,  0.0009446918,  1.9328425837, -0.9395859542;
           1.0000000000, -2.0000000000,  1.0000000000,  1.9725637120, -0.9738074848];
    bp = x;
    for s = 1:size(sec, 1)
        bp = filter(sec(s, 1:3), [1, -sec(s, 4), -sec(s, 5)], bp);
    end

    % ---- Stage 2: 5-point derivative {2,1,0,-1,-2}/8, zero initial history ----
    dv = filter([2 1 0 -1 -2] / 8, 1, bp);

    % ---- Stage 3: squaring ----
    sq = dv .^ 2;

    % ---- Stage 4: 150-sample moving window integration, causal, zero-
    % padded before the start (matches the ring buffer's zero init) ----
    mwi = filter(ones(1, MWI_WIN), 1, sq) / MWI_WIN;

    % ---- Slope tracker: max|d| over the trailing 30 samples (including the
    % current one). movmax's default shrinking edge behaviour is exact here
    % because |d| >= 0 always, so an implicit zero-padded ramp-up never
    % changes the max. ----
    slopeNow = movmax(abs(dv), [SLOPE_WIN - 1, 0]);

    % ---- Stage 5 state (PT_Handle fields) ----
    spki = 0; npki = 0; prev_mwi = 0; ascending = false;
    samples_since_r = REFRACTORY;
    sb_peak = 0; sb_age = 0; sb_slope = 0;
    last_r_slope = 0;
    rr1 = zeros(1, RR_HIST); rr1_idx = 1; rr1_n = 0; rr_avg1 = 0;
    rr2 = zeros(1, RR_HIST); rr2_idx = 1; rr2_n = 0; rr_avg2 = 0;
    warmup = WARMUP_N; warm_max = 0;
    bpm = 0; last_rr = 0; n_beats = 0; n_searchback = 0;

    r_peak      = false(n, 1);
    searchback  = false(n, 1);
    rr_out      = zeros(n, 1);
    peak_age    = zeros(n, 1);
    bpmTrace    = zeros(n, 1);
    spkiTrace   = zeros(n, 1);
    npkiTrace   = zeros(n, 1);
    nBeatsTrace = zeros(n, 1);
    nSbTrace    = zeros(n, 1);

    for i = 1:n
        samples_since_r = samples_since_r + 1;
        going_up = mwi(i) > prev_mwi;

        if warmup > 0
            if warmup < (WARMUP_N - 400)
                if mwi(i) > warm_max, warm_max = mwi(i); end
                npki = 0.98 * npki + 0.02 * mwi(i);
            end
            warmup = warmup - 1;
            if warmup == 0
                spki = warm_max;
                if npki < (0.001 * warm_max), npki = 0.25 * warm_max; end
            end
            ascending = going_up;
            prev_mwi  = mwi(i);
        else
            if samples_since_r > RR_MISS_CAP
                spki = 0.999 * spki + 0.001 * npki;
            end

            thr1 = npki + THR_FRACTION * (spki - npki);
            thr2 = THR2_FRACTION * thr1;
            beatThisSample = false;

            if ascending && ~going_up
                peak = prev_mwi;
                age  = max(samples_since_r - 1, 0);

                if peak > thr1 && age >= REFRACTORY
                    tooSoon = (last_rr > 0) && (age < TWAVE_RR_MS);
                    isTwave = tooSoon && (slopeNow(i) < TWAVE_SLOPE * last_r_slope);

                    if isTwave
                        npki = ALPHA_PEAK * peak + ALPHA_KEEP * npki;
                    else
                        confirmBeat(peak, slopeNow(i), age, false);
                        r_peak(i) = true;
                        rr_out(i) = min(age, 65535);
                        samples_since_r = 0;
                        beatThisSample = true;
                    end
                elseif peak > thr2 && age >= REFRACTORY
                    if peak > sb_peak
                        sb_peak = peak; sb_age = age; sb_slope = slopeNow(i);
                    end
                    npki = ALPHA_PEAK * peak + ALPHA_KEEP * npki;
                else
                    npki = ALPHA_PEAK * peak + ALPHA_KEEP * npki;
                end
            end

            if ~beatThisSample && sb_peak > 0 && samples_since_r > rrMissLimit()
                elapsed = samples_since_r - sb_age;
                confirmBeat(sb_peak, sb_slope, sb_age, true);
                r_peak(i)     = true;
                searchback(i) = true;
                rr_out(i)     = min(sb_age, 65535);
                peak_age(i)   = min(elapsed, 65535);
                samples_since_r = elapsed;
            end

            ascending = going_up;
            prev_mwi  = mwi(i);
        end

        spkiTrace(i)   = spki;
        npkiTrace(i)   = npki;
        nBeatsTrace(i) = n_beats;
        nSbTrace(i)    = n_searchback;
        bpmTrace(i)    = bpm;
    end

    pt.bp           = bp;
    pt.mwi          = mwi;
    pt.r_peak       = r_peak;
    pt.rr_ms        = rr_out;
    pt.searchback   = searchback;
    pt.peak_age     = peak_age;
    pt.bpm          = bpmTrace;
    pt.spki         = spkiTrace;
    pt.npki         = npkiTrace;
    pt.n_beats      = nBeatsTrace;
    pt.n_searchback = nSbTrace;

    % ---- Nested helpers: operate on the shared state above by reference,
    % mirroring pan_tompkins.c's static helpers on PT_Handle*. ----
    function confirmBeat(peak, slope, rr, viaSearchback)
        if viaSearchback
            spki = ALPHA_SB_PEAK * peak + ALPHA_SB_KEEP * spki;
            n_searchback = n_searchback + 1;
        else
            spki = ALPHA_PEAK * peak + ALPHA_KEEP * spki;
        end
        last_r_slope = slope;
        n_beats = n_beats + 1;

        if rr > 0
            rrUpdate(rr);
            last_rr = rr;
            instBpm = 60000 / rr;
            if instBpm >= 20 && instBpm <= 250
                if bpm > 1
                    bpm = BPM_SMOOTH * bpm + (1 - BPM_SMOOTH) * instBpm;
                else
                    bpm = instBpm;
                end
            end
        end
        sb_peak = 0;
    end

    function rrUpdate(rr)
        rr1(rr1_idx) = rr;
        rr1_idx = mod(rr1_idx, RR_HIST) + 1;
        if rr1_n < RR_HIST, rr1_n = rr1_n + 1; end
        rr_avg1 = floor(sum(rr1(1:rr1_n)) / rr1_n);

        regular = true;
        if rr_avg2 ~= 0
            lo = floor(RR_LOW_FRAC  * rr_avg2);
            hi = floor(RR_HIGH_FRAC * rr_avg2);
            regular = (rr >= lo) && (rr <= hi);
        end

        if regular
            rr2(rr2_idx) = rr;
            rr2_idx = mod(rr2_idx, RR_HIST) + 1;
            if rr2_n < RR_HIST, rr2_n = rr2_n + 1; end
            rr_avg2 = floor(sum(rr2(1:rr2_n)) / rr2_n);
        end
    end

    function lim = rrMissLimit()
        if rr_avg2 == 0
            lim = RR_MISS_CAP;
        else
            lim = min(floor(RR_MISS_FRAC * rr_avg2), RR_MISS_CAP);
        end
    end
end
