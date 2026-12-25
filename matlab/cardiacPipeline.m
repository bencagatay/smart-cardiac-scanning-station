function report = cardiacPipeline(csvPath, varargin)
%CARDIACPIPELINE Replay one host_tool/recordings/*.csv through the MATLAB
%   port of the firmware's signal chain (ecgFilterProcess, panTompkinsDetect,
%   bqrsDetect, railStuck, simulateMainLoop) and diff the result against
%   what the real board decided -- the firmware logs its own bp/bpm/rr_ms/
%   r_peak/sqi/flags into the CSV, and a once-a-second "# HRV ..." line
%   with sdnn/rmssd/pnn50/lf/hf and sqi.c's individual sub-scores (see
%   loadRecording.m) -- so this is a replay against real ground truth, not
%   just a plausibility check.
%
%   report = CARDIACPIPELINE(csvPath) runs the full comparison, prints a
%   text report, plots, and returns everything in `report`.
%
%   report = CARDIACPIPELINE(csvPath, 'Plot', false) suppresses figures
%   (used by runAllRecordings.m to batch through every recording).
%   CARDIACPIPELINE(csvPath, 'PlotWindowSec', [10 20]) changes the raw-ECG
%   window shown in Figure 1 (default: the first 10 s).
%
%   IMPORTANT CAVEAT -- these recordings do not start at MCU boot (t_ms
%   starts well above 0: the board had already been streaming for minutes
%   before the "record" button was pressed). The firmware's filters/
%   adaptive thresholds were therefore already converged on real prior
%   data throughout the WHOLE file, but this MATLAB replay has no access
%   to that pre-history and must cold-start at row 1 -- PT_WARMUP (1.5 s),
%   the bandpass biquads' own settle time, and HRV's 64-beat window all
%   replay a startup transient the real firmware never had at this point.
%   Confirmed by direct measurement: bp RMSE drops from ~22 counts (whole
%   file) to ~0.005 counts (float32-vs-double noise) once the first
%   WARMUP_SKIP_SAMPLES are excluded, and both of one test file's 2 missed
%   beats fall inside that window. Metrics below are reported BOTH ways
%   -- see 'whole file' vs 'steady-state' in the printed report -- so this
%   isn't silently hidden inside one misleading aggregate number.
%
%   A SECOND, RARER FAILURE MODE -- not just a slower version of the above
%   -- shows up on recording_20260718_133253 (steady-state beat match stuck
%   at ~25% even with a 60 s skip): some beats there have TWO genuine local
%   maxima in the MWI roughly 30 ms apart with a ~5x amplitude gap (verified
%   directly: e.g. mwi=137 at sample 2689 vs mwi=718 at sample 2721, both
%   real peaks -- bp/mwi themselves match the firmware to float precision
%   at every sample in this file, so this is not a filter-stage bug). Once
%   a detector picks one of the two, SPKI is pulled toward that peak's own
%   amplitude, which makes it more likely to pick the SAME one again next
%   beat -- a self-reinforcing, bistable equilibrium. This MATLAB replay
%   and the firmware locked onto OPPOSITE peaks (MATLAB: always the strong
%   one; firmware: always the weak one, every single mismatch, no
%   exceptions) because each started from a different SPKI/NPKI seed --
%   this replay's cold start vs. the firmware's true (unrecoverable)
%   pre-recording history -- and once locked in, neither reconciles no
%   matter how long the file runs. This is a genuine, previously
%   undocumented property of pan_tompkins.c's adaptive threshold on
%   double-peaked/notched QRS morphology, not a MATLAB translation defect
%   -- worth knowing about the firmware itself, separate from this port's
%   own validation.

    WARMUP_SKIP_SAMPLES = 2000;   % PT_WARMUP=1500 + settle margin

    p = inputParser;
    addParameter(p, 'Plot', true);
    addParameter(p, 'PlotWindowSec', [0 10]);
    parse(p, varargin{:});
    doPlot = p.Results.Plot;
    winSec = p.Results.PlotWindowSec;

    [~, recName] = fileparts(csvPath);
    fprintf('\n=== %s ===\n', recName);

    rec      = loadRecording(csvPath);
    ecgFilt  = ecgFilterProcess(rec.ecg_raw);
    pt       = panTompkinsDetect(rec.ecg_raw);
    bqrsBeat = bqrsDetect(ecgFilt);
    leadOff  = railStuck(rec.ecg_raw);
    sim      = simulateMainLoop(rec, pt, bqrsBeat, leadOff);

    n = rec.n;
    fs = 1000;   % PT_FS_HZ

    skip = min(WARMUP_SKIP_SAMPLES, max(n - 1, 0));
    ss = (skip + 1):n;   % steady-state sample range

    % ---- 1) bp: Pan-Tompkins band-pass output, logged every row ----
    bpErr = pt.bp - rec.bp;
    m.bp_rmse = sqrt(mean(bpErr .^ 2));
    m.bp_maxabs = max(abs(bpErr));
    m.bp_rmse_ss = sqrt(mean(bpErr(ss) .^ 2));

    % ---- 2) ecg_filt: firmware truncates to int16 before logging (see
    % process_half(): r.ecg_f = (int16_t)ecg_hp[i]) -- truncate the same
    % way here for a fair comparison, not a rounded one. ----
    filtErr = fix(ecgFilt) - rec.ecg_filt;
    m.ecg_filt_rmse = sqrt(mean(filtErr .^ 2));
    m.ecg_filt_rmse_ss = sqrt(mean(filtErr(ss) .^ 2));

    % ---- 3) Beat detection agreement vs the firmware's logged r_peak ----
    % float32 (firmware) vs double (MATLAB) can flip an occasional detection
    % right at a threshold crossing -- allow a small sample tolerance before
    % calling something a genuine miss/extra, same spirit as bqrs.h's own
    % witness-match window.
    TOL = 3;
    logIdx = find(rec.r_peak);
    myIdx  = find(pt.r_peak);
    m.n_logged_beats  = numel(logIdx);
    m.n_detected_beats = numel(myIdx);
    m.beats_matched = nnz(arrayfun(@(k) any(abs(myIdx - k) <= TOL), logIdx));
    m.pct_logged_matched = 100 * m.beats_matched / max(m.n_logged_beats, 1);
    m.beats_extra = m.n_detected_beats - nnz(arrayfun(@(k) any(abs(logIdx - k) <= TOL), myIdx));

    logIdxSs = logIdx(logIdx > skip);
    myIdxSs  = myIdx(myIdx > skip);
    m.beats_matched_ss = nnz(arrayfun(@(k) any(abs(myIdxSs - k) <= TOL), logIdxSs));
    m.pct_logged_matched_ss = 100 * m.beats_matched_ss / max(numel(logIdxSs), 1);

    % ---- 4) BPM (ungated live value; firmware updates it once per 8-sample
    % ISR block, so expect a small staircase-vs-continuous discrepancy). ----
    bpmErr = pt.bpm - rec.bpm;
    m.bpm_mae = mean(abs(bpmErr));
    m.bpm_mae_ss = mean(abs(bpmErr(ss)));

    % ---- 5) SQI + flags at confirmed-beat samples ----
    sqiLogged = rec.sqi(sim.sampleIdx);
    m.sqi_mae = mean(abs(sim.sqi_score - sqiLogged));
    flagsLogged = double(rec.flags(sim.sampleIdx));
    m.flags_bit_agreement_pct = 100 * mean(double(sim.hrv_flags) == flagsLogged);

    % Several flag bits (MISSED/ECTOPIC ratio to meanRR, IRREGULAR from
    % pNN50) only become meaningful once HRV's own 64-beat ring has filled
    % from this replay's cold start (same root cause as the sample-based
    % warmup, just counted in beats instead of samples) -- report that
    % subset separately rather than let it drag down the headline number.
    beatSs = (sim.sampleIdx > skip) & ((1:numel(sim.sampleIdx))' >= 64);
    if any(beatSs)
        m.flags_bit_agreement_pct_ss = 100 * mean(double(sim.hrv_flags(beatSs)) == flagsLogged(beatSs));
    else
        m.flags_bit_agreement_pct_ss = NaN;
    end

    % ---- 6) "# HRV" ground-truth line comparison (loadRecording.m) ----
    hrvCmp = table();
    if height(rec.hrvLog) > 0 && numel(sim.t_ms) > 0
        gi = interp1(sim.t_ms, 1:numel(sim.t_ms), rec.hrvLog.t_ms, 'nearest', 'extrap');
        gi = round(gi);
        hrvCmp.t_ms        = rec.hrvLog.t_ms;
        hrvCmp.sdnn_err    = sim.sdnn_ms(gi)    - rec.hrvLog.sdnn_ms;
        hrvCmp.rmssd_err   = sim.rmssd_ms(gi)   - rec.hrvLog.rmssd_ms;
        hrvCmp.pnn50_err   = sim.pnn50_pct(gi)  - rec.hrvLog.pnn50_pct;
        hrvCmp.lf_err      = sim.lf_ms2(gi)     - rec.hrvLog.lf_ms2;
        hrvCmp.hf_err      = sim.hf_ms2(gi)     - rec.hrvLog.hf_ms2;
        hrvCmp.sqi_err     = sim.sqi_score(gi)  - rec.hrvLog.sqi;
        hrvCmp.snr_err     = sim.s_snr(gi)      - rec.hrvLog.s_snr;
        hrvCmp.sb_err      = sim.s_searchback(gi) - rec.hrvLog.s_searchback;
        hrvCmp.rrcv_err    = sim.s_rrcv(gi)     - rec.hrvLog.s_rrcv;
        hrvCmp.bsqi_err    = sim.s_bsqi(gi)     - rec.hrvLog.s_bsqi;
    end
    % HRV's own 64-beat window (HRV_WIN) needs ~64 beats to refill from a
    % cold start too, same root cause as the sample-based warmup above --
    % exclude "# HRV" ground-truth rows before whichever beat fills it.
    %
    % THIS IS ONLY A PARTIAL FIX, NOT A GUARANTEE, and that residual gap is
    % NOT a bug anywhere -- verified directly on recording_20260718_015757:
    % RR values match the firmware exactly for every steady-state beat (0
    % mismatches), yet firmware's own logged SDNN sits at a suspiciously
    % constant ~275ms for 10+ seconds even 99% through the file, while this
    % replay computes ~88ms from the identical in-file RR sequence. Cause:
    % hrv.c's 64-beat ring is CONTINUOUS since MCU boot -- it does not reset
    % when a recording starts -- so at the moment any of these files begins
    % (t_ms already >> 0, see this file's header), the real ring is already
    % carrying up to 64 real beats from BEFORE the CSV, invisible to any
    % replay. A single large pre-file outlier RR can sit in that 64-slot
    % FIFO for up to 64 more beats before rolling off, easily outlasting an
    % entire short recording. No sample- or beat-count skip fixes this --
    % the data to reconstruct it simply isn't in the file. It only fully
    % resolves once enough NEW in-file beats accumulate to flush the ring
    % (confirmed: recording_20260718_030216, 392 beats, matches to 0.4ms).
    % Treat SDNN/RMSSD/pNN50/flags agreement as validated with confidence
    % only on recordings long enough to run past this; on short ones,
    % disagreement here is expected and uninformative, not a defect.
    hrvSettleTMs = -inf;
    if numel(sim.t_ms) >= 64
        hrvSettleTMs = sim.t_ms(64);
    end
    m.hrvlog_rows = height(rec.hrvLog);
    if m.hrvlog_rows > 0
        ssRows = hrvCmp.t_ms > max(rec.t_ms(skip + 1), hrvSettleTMs);
        m.hrvlog_rows_ss  = nnz(ssRows);
        m.hrvlog_sdnn_mae = mean(abs(hrvCmp.sdnn_err), 'omitnan');
        m.hrvlog_sqi_mae  = mean(abs(hrvCmp.sqi_err), 'omitnan');
        m.hrvlog_lf_mae   = mean(abs(hrvCmp.lf_err), 'omitnan');
        m.hrvlog_sdnn_mae_ss = mean(abs(hrvCmp.sdnn_err(ssRows)), 'omitnan');
        m.hrvlog_sqi_mae_ss  = mean(abs(hrvCmp.sqi_err(ssRows)), 'omitnan');
        m.hrvlog_lf_mae_ss   = mean(abs(hrvCmp.lf_err(ssRows)), 'omitnan');
    else
        m.hrvlog_rows_ss = 0;
        m.hrvlog_sdnn_mae = NaN; m.hrvlog_sqi_mae = NaN; m.hrvlog_lf_mae = NaN;
        m.hrvlog_sdnn_mae_ss = NaN; m.hrvlog_sqi_mae_ss = NaN; m.hrvlog_lf_mae_ss = NaN;
    end

    % ---- Text report (whole file, then steady-state = excluding the first
    % ~2s cold-start transient this replay can't avoid -- see this
    % function's header). ----
    fprintf('  bp             RMSE whole=%.4f  steady-state=%.4f  max|err|=%.4f\n', ...
        m.bp_rmse, m.bp_rmse_ss, m.bp_maxabs);
    fprintf('  ecg_filt       RMSE whole=%.2f  steady-state=%.2f  counts (int16-truncated)\n', ...
        m.ecg_filt_rmse, m.ecg_filt_rmse_ss);
    fprintf('  beats          logged=%d  detected=%d  matched=%d (%.1f%%)  extra=%d  |  steady-state matched=%.1f%%\n', ...
        m.n_logged_beats, m.n_detected_beats, m.beats_matched, m.pct_logged_matched, m.beats_extra, m.pct_logged_matched_ss);
    fprintf('  bpm            MAE whole=%.2f  steady-state=%.2f  bpm\n', m.bpm_mae, m.bpm_mae_ss);
    fprintf('  sqi (@beats)   MAE=%.2f\n', m.sqi_mae);
    fprintf('  flags (@beats) bitwise agreement whole=%.1f%%  steady-state(beat>=64)=%.1f%%\n', ...
        m.flags_bit_agreement_pct, m.flags_bit_agreement_pct_ss);
    fprintf('  "# HRV" lines  n=%d (%d steady-state)  sdnn MAE whole=%.1f steady=%.1f ms  lf MAE steady=%.1f ms^2  sqi MAE steady=%.1f\n', ...
        m.hrvlog_rows, m.hrvlog_rows_ss, m.hrvlog_sdnn_mae, m.hrvlog_sdnn_mae_ss, m.hrvlog_lf_mae_ss, m.hrvlog_sqi_mae_ss);
    if m.pct_logged_matched_ss < 99 || m.bp_rmse_ss > 1.0
        fprintf(['  ** NOTE: steady-state mismatches beyond ~1%% of beats / bp RMSE > 1\n' ...
                 '     count are larger than expected float32-vs-double noise -- worth\n' ...
                 '     investigating as a real port discrepancy, not hand-waving away. **\n']);
    end

    report.recording = recName;
    report.rec = rec; report.pt = pt; report.sim = sim; report.hrvCmp = hrvCmp;
    report.metrics = m;

    if ~doPlot, return; end

    % ---- Figure 1: raw ECG window with detected-vs-logged R-peaks ----
    i0 = max(1, round(winSec(1) * fs) + 1);
    i1 = min(n, round(winSec(2) * fs));
    idxw = i0:i1;
    tw = (rec.t_ms(idxw) - rec.t_ms(i0)) / 1000;

    figure('Name', [recName ' - ECG window']);
    plot(tw, rec.ecg_raw(idxw), 'Color', [0.6 0.6 0.6]); hold on
    plot(tw, pt.bp(idxw) + double(rec.ecg_raw(i0)), 'b');
    logPk = idxw(rec.r_peak(idxw));
    myPk  = idxw(pt.r_peak(idxw));
    xline((rec.t_ms(logPk) - rec.t_ms(i0)) / 1000, 'r-');
    xline((rec.t_ms(myPk)  - rec.t_ms(i0)) / 1000, 'b--');
    hold off
    xlabel(sprintf('s (offset from file t=%.1fs)', winSec(1))); ylabel('ADC counts');
    title(sprintf('%s: raw ECG (grey), PT bandpass (blue) -- red=logged R, blue dash=MATLAB R', recName), ...
        'Interpreter', 'none');
    legend({'raw', 'bandpass'}, 'Location', 'best');

    % ---- Figure 2: BPM trend, mine vs logged ----
    dec = max(1, floor(n / 20000));
    figure('Name', [recName ' - BPM']);
    tAll = (rec.t_ms - rec.t_ms(1)) / 1000;
    plot(tAll(1:dec:end), rec.bpm(1:dec:end), 'r'); hold on
    plot(tAll(1:dec:end), pt.bpm(1:dec:end), 'b--'); hold off
    xlabel('s'); ylabel('BPM'); legend({'firmware (logged)', 'MATLAB'});
    title([recName ' - BPM (ungated)'], 'Interpreter', 'none');

    % ---- Figure 3: SQI score at beat resolution ----
    figure('Name', [recName ' - SQI']);
    tb = (sim.t_ms - rec.t_ms(1)) / 1000;
    plot(tb, sqiLogged, 'r'); hold on
    plot(tb, sim.sqi_score, 'b--'); hold off
    xlabel('s'); ylabel('SQI score'); legend({'firmware (logged)', 'MATLAB'});
    title([recName ' - composite SQI'], 'Interpreter', 'none');

    % ---- Figure 4: HRV time-domain + LF/HF vs the "# HRV" ground truth ----
    if height(rec.hrvLog) > 0
        figure('Name', [recName ' - HRV vs ground truth']);
        thl = (rec.hrvLog.t_ms - rec.t_ms(1)) / 1000;

        subplot(2, 1, 1);
        plot(tb, sim.sdnn_ms, 'b--'); hold on
        plot(thl, rec.hrvLog.sdnn_ms, 'ro'); hold off
        xlabel('s'); ylabel('SDNN (ms)'); legend({'MATLAB (continuous)', 'firmware "# HRV" line'});
        title([recName ' - SDNN'], 'Interpreter', 'none');

        subplot(2, 1, 2);
        plot(tb, sim.lf_ms2, 'b--'); hold on
        plot(tb, sim.hf_ms2, 'g--');
        plot(thl, rec.hrvLog.lf_ms2, 'ro');
        plot(thl, rec.hrvLog.hf_ms2, 'ms'); hold off
        xlabel('s'); ylabel('power (ms^2)');
        legend({'LF (MATLAB)', 'HF (MATLAB)', 'LF (firmware)', 'HF (firmware)'});
        title([recName ' - LF/HF'], 'Interpreter', 'none');
    end
end
