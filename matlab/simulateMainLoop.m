function sim = simulateMainLoop(rec, pt, bqrsBeat, leadOff)
%SIMULATEMAINLOOP Ports the beat-processing section of APP_Loop() in
%   app.c: the bqrs witness match window, HRV_PushRR/HRV_UpdateSpectral
%   (hrv.c), and SQI_Update/SQI_GateBPM (sqi.c) -- run together, in the
%   firmware's exact order, once per confirmed Pan-Tompkins beat. Kept as
%   one function (not split like the C files) because they are tightly
%   coupled in app.c: HRV's rr_cv feeds directly into that same beat's
%   SQI_Update call.
%
%   rec       struct from loadRecording.m (needs rec.t_ms)
%   pt        struct from panTompkinsDetect.m
%   bqrsBeat  logical vector from bqrsDetect.m (fed ECGF_Step's output)
%   leadOff   logical vector, this port's rail_stuck lead-off proxy
%             (railStuck.m) -- see that file for the GPIO-coverage caveat.
%
%   Approximation, noted once here rather than at each call site: app.c
%   calls HRV_UpdateSpectral() and updates lead-off on EVERY main-loop
%   pass (many times faster than the 1 kHz sample grid), not once per
%   beat. Since main-loop passes vastly outnumber beats, running both
%   at each beat event instead is equivalent in what gets computed --
%   the 30 s spectral rate limiter and the lead-off state are both still
%   driven by real elapsed t_ms -- just not bit-exact in the (unloggable,
%   non-deterministic) exact pass boundaries.
%
%   Returns a struct, one row per confirmed PT beat (sampleIdx into rec/pt).

    n = numel(rec.t_ms);
    tMs = double(rec.t_ms);

    % ---- BQRS witness ring (app.c APP_Loop, BQRS_HIST=4) ----
    BQRS_HIST = 4; MATCH_LEAD_MS = 100; MATCH_LAG_MS = 10; MIN_BEATS_BSQI = 5;
    bqrsHistT = -1e9 * ones(1, BQRS_HIST);
    bqrsHistI = 1;
    bqrsTotalN = 0; bqrsMatchN = 0;

    % ---- HRV state (hrv.c) ----
    HRV_WIN = 64; HRV_MIN_N = 8; HRV_NN50_MS = 50;
    HRV_RR_MIN_MS = 300; HRV_RR_MAX_MS = 2000;
    HRVF_FFT_N = 512; HRVF_FS_HZ = 4.0; HRVF_SPAN_MS = 128000;
    HRVF_MIN_SPAN_MS = 100000; HRVF_BEATS = 320; HRVF_MIN_BEATS = 60;
    HRVF_PERIOD_MS = 30000;
    HRVF_LF_LO = 0.04; HRVF_LF_HI = 0.15; HRVF_HF_HI = 0.40;
    FLAG_BRADY = uint8(1); FLAG_TACHY = uint8(2); FLAG_MISSED = uint8(4);
    FLAG_ECTOPIC = uint8(8); FLAG_IRREGULAR = uint8(16); FLAG_LEAD_OFF = uint8(32);
    BRADY_BPM = 50; TACHY_BPM = 120;
    IRREG_PNN50_ON = 50; IRREG_PNN50_OFF = 35;   % hrv.h hysteresis, see its comment
    ECTOPIC_FRAC = 0.80; MISSED_FRAC = 1.66;

    rrWin = zeros(1, HRV_WIN); rrIdx = 1; rrN = 0;
    hValid = false; meanRr = 0; sdnn = 0; rmssd = 0; pnn50 = 0;
    bt = zeros(1, HRVF_BEATS); br = zeros(1, HRVF_BEATS);
    bIdx = 1; bN = 0;
    fValid = false; fLastMs = -inf;
    lfLast = NaN; hfLast = NaN; lfHfLast = NaN; fComputedLast = false;
    hFlags = uint8(0);
    leadOffPrev = false;

    % ---- SQI state (sqi.c) ----
    SMOOTH = 0.75; W_SNR = 0.40; W_SB = 0.25; W_CV = 0.15; W_BSQI = 0.20;
    FREEZE_BELOW = 40; BLANK_BELOW = 20; STALE_MS = 8000;
    sScore = 0; sSeeded = false;
    sSnr = 0; sSb = 0; sCv = 0; sBsqi = 0;
    lastBeats = 0; lastSb = 0;
    bpmHeld = 0; bpmHeldMs = 0;

    % ---- Outputs, one row per confirmed PT beat ----
    beatIdxList = find(pt.r_peak(:) & pt.rr_ms(:) > 0);
    nb = numel(beatIdxList);
    out.sampleIdx  = beatIdxList;
    out.t_ms       = tMs(beatIdxList);
    out.hrv_flags  = zeros(nb, 1, 'uint8');
    out.sdnn_ms    = nan(nb, 1);
    out.rmssd_ms   = nan(nb, 1);
    out.pnn50_pct  = nan(nb, 1);
    out.mean_rr_ms = nan(nb, 1);
    out.rr_cv      = zeros(nb, 1);
    out.bsqi_pct   = -ones(nb, 1);
    out.sqi_score  = zeros(nb, 1);
    out.s_snr      = zeros(nb, 1);
    out.s_searchback = zeros(nb, 1);
    out.s_rrcv     = zeros(nb, 1);
    out.s_bsqi     = zeros(nb, 1);
    out.bpm_gated  = zeros(nb, 1);
    out.lf_ms2     = nan(nb, 1);
    out.hf_ms2     = nan(nb, 1);
    out.lf_hf      = nan(nb, 1);
    out.spectral_computed = false(nb, 1);

    kOut = 0;

    for i = 1:n
        if bqrsBeat(i)
            bqrsHistT(bqrsHistI) = tMs(i);
            bqrsHistI = mod(bqrsHistI, BQRS_HIST) + 1;
        end

        if pt.r_peak(i) && pt.rr_ms(i) > 0
            kOut = kOut + 1;
            curLeadOff = logical(leadOff(i));

            if leadOffPrev && ~curLeadOff
                hrvReset();
            end
            leadOffPrev = curLeadOff;

            beatTMs = tMs(i) - double(pt.peak_age(i));
            pushRR(double(pt.rr_ms(i)), double(pt.bpm(i)), beatTMs, curLeadOff);
            updateSpectral(tMs(i));

            matched = false;
            for kk = 1:BQRS_HIST
                dt = tMs(i) - bqrsHistT(kk);
                if dt >= -MATCH_LAG_MS && dt <= MATCH_LEAD_MS
                    matched = true;
                    break
                end
            end
            bqrsTotalN = bqrsTotalN + 1;
            if matched, bqrsMatchN = bqrsMatchN + 1; end
            bsqiPct = -1;
            if bqrsTotalN >= MIN_BEATS_BSQI
                bsqiPct = 100 * bqrsMatchN / bqrsTotalN;
                bqrsMatchN = 0; bqrsTotalN = 0;
            end

            rrCv = 0;
            if hValid && meanRr >= 1, rrCv = sdnn / meanRr; end
            sqiUpdate(double(pt.spki(i)), double(pt.npki(i)), ...
                      double(pt.n_beats(i)), double(pt.n_searchback(i)), ...
                      rrCv, curLeadOff, bsqiPct);

            bpmGated = sqiGateBpm(double(pt.bpm(i)), tMs(i));

            out.hrv_flags(kOut)  = hFlags;
            out.sdnn_ms(kOut)    = sdnn;
            out.rmssd_ms(kOut)   = rmssd;
            out.pnn50_pct(kOut)  = pnn50;
            out.mean_rr_ms(kOut) = meanRr;
            out.rr_cv(kOut)      = rrCv;
            out.bsqi_pct(kOut)   = bsqiPct;
            out.sqi_score(kOut)  = sScore;
            out.s_snr(kOut)      = sSnr;
            out.s_searchback(kOut) = sSb;
            out.s_rrcv(kOut)     = sCv;
            out.s_bsqi(kOut)     = sBsqi;
            out.bpm_gated(kOut)  = bpmGated;
            out.lf_ms2(kOut)     = lfLast;
            out.hf_ms2(kOut)     = hfLast;
            out.lf_hf(kOut)      = lfHfLast;
            out.spectral_computed(kOut) = fComputedLast;
        end
    end

    sim = out;

    % ================= nested: HRV (hrv.c) =================
    function hrvReset()
        rrIdx = 1; rrN = 0; hValid = false;
        sdnn = 0; rmssd = 0; pnn50 = 0; meanRr = 0;
        bIdx = 1; bN = 0;
        % f_last_ms / fValid deliberately NOT reset -- mirrors
        % HRV_ResetWindow()'s own comment in hrv.h.
    end

    function pushRR(rr, bpmLive, tBeat, curLeadOff)
        wasIrregular = bitand(hFlags, FLAG_IRREGULAR) ~= 0;   % snapshot before hFlags is rebuilt
        if curLeadOff
            % HRV_SetLeadOff(1) is `|=`, preserving other stale bits;
            % HRV_PushRR itself then returns 0u untouched.
            hFlags = bitor(hFlags, FLAG_LEAD_OFF);
            return
        end
        % HRV_SetLeadOff(0) only clears the LEAD_OFF bit; HRV_PushRR then
        % rebuilds `flags` fresh from lead_off(=0) on every path below.

        if rr < HRV_RR_MIN_MS || rr > HRV_RR_MAX_MS
            hFlags = FLAG_MISSED;
            return
        end

        flags = uint8(0);
        if hValid && meanRr > 1
            r = rr / meanRr;
            if r < ECTOPIC_FRAC, flags = bitor(flags, FLAG_ECTOPIC); end
            if r > MISSED_FRAC,  flags = bitor(flags, FLAG_MISSED);  end
        end

        rrWin(rrIdx) = rr;
        rrIdx = mod(rrIdx, HRV_WIN) + 1;
        if rrN < HRV_WIN, rrN = rrN + 1; end

        bt(bIdx) = tBeat; br(bIdx) = rr;
        bIdx = mod(bIdx, HRVF_BEATS) + 1;
        if bN < HRVF_BEATS, bN = bN + 1; end

        [hValid, meanRr, sdnn, rmssd, pnn50] = ...
            hrvRecompute(rrWin, rrIdx, rrN, HRV_MIN_N, HRV_NN50_MS);

        if bpmLive > 1
            if bpmLive < BRADY_BPM, flags = bitor(flags, FLAG_BRADY); end
            if bpmLive > TACHY_BPM, flags = bitor(flags, FLAG_TACHY); end
        end
        if hValid && rrN >= (HRV_WIN / 2)
            if wasIrregular, onThr = IRREG_PNN50_OFF; else, onThr = IRREG_PNN50_ON; end
            if pnn50 > onThr, flags = bitor(flags, FLAG_IRREGULAR); end
        end

        hFlags = flags;
    end

    function updateSpectral(nowMs)
        fComputedLast = false;
        if fValid && (nowMs - fLastMs) < HRVF_PERIOD_MS, return; end
        if ~fValid && bN < HRVF_MIN_BEATS, return; end

        [ok, lf, hf] = hrvSpectral(bt, br, bIdx, bN, HRVF_BEATS, HRVF_MIN_BEATS, ...
            HRVF_SPAN_MS, HRVF_MIN_SPAN_MS, HRVF_FFT_N, HRVF_FS_HZ, ...
            HRVF_LF_LO, HRVF_LF_HI, HRVF_HF_HI);
        if ~ok, return; end

        lfLast = lf; hfLast = hf;
        lfHfLast = 0; if hf > 1e-6, lfHfLast = lf / hf; end
        fValid = true; fLastMs = nowMs; fComputedLast = true;
    end

    % ================= nested: SQI (sqi.c) =================
    function sqiUpdate(spki, npki, nBeats, nSb, rrCvIn, leadOffIn, bsqiPctIn)
        if leadOffIn
            sScore = 0; sSnr = 0; sSb = 0; sCv = 0; sBsqi = 0;
            return
        end

        denom = npki; if denom <= 1e-6, denom = 1e-6; end
        snr = spki / denom;
        sSnr = rampFn(snr, 3.0, 15.0);

        dBeats = nBeats - lastBeats;
        dSb    = nSb - lastSb;
        lastBeats = nBeats; lastSb = nSb;
        if dBeats > 0
            frac = dSb / dBeats;
            sSb = rampInvFn(frac, 0.05, 0.35);
        end

        if rrCvIn > 0
            sCv = rampInvFn(rrCvIn, 0.08, 0.35);
        else
            sCv = 50;
        end

        if bsqiPctIn >= 0
            v = bsqiPctIn;
            if v > 100, v = 100; end
            if v < 0,   v = 0;   end
            sBsqi = floor(v);
        end

        composite = W_SNR * sSnr + W_SB * sSb + W_CV * sCv + W_BSQI * sBsqi;
        if ~sSeeded
            sScore = floor(composite); sSeeded = true;
        else
            sScore = floor(SMOOTH * sScore + (1 - SMOOTH) * composite);
        end
    end

    function bpmOut = sqiGateBpm(bpmLive, nowMs)
        if sScore >= FREEZE_BELOW && bpmLive > 1
            bpmHeld = bpmLive; bpmHeldMs = nowMs;
            bpmOut = bpmLive;
            return
        end
        if sScore < BLANK_BELOW, bpmOut = 0; return; end
        if bpmHeld < 1,          bpmOut = 0; return; end
        if (nowMs - bpmHeldMs) > STALE_MS, bpmOut = 0; return; end
        bpmOut = bpmHeld;
    end

    function r = rampFn(v, lo, hi)
        if v <= lo, r = 0;   return; end
        if v >= hi, r = 100; return; end
        r = floor(100 * (v - lo) / (hi - lo));
    end

    function r = rampInvFn(v, good, bad)
        if v <= good, r = 100; return; end
        if v >= bad,  r = 0;   return; end
        r = floor(100 * (bad - v) / (bad - good));
    end
end
