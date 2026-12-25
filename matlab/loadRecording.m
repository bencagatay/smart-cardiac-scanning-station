function rec = loadRecording(csvPath)
%LOADRECORDING Read one host_tool/recordings/*.csv into a struct of columns.
%
%   The host GUI (monitor.py, _on_line()) writes EVERY line it receives
%   verbatim to the recording file, including the '#'-prefixed boot/log
%   lines and the once-a-second "# HRV sdnn=... lf=... sqi=... snr=..."
%   summary line app.c emits (see app.c's step 6 comment). That summary
%   line is real firmware ground truth for hrv.c's SDNN/RMSSD/pNN50/LF/HF
%   and for sqi.c's individual sub-scores (s_snr/s_searchback/s_rrcv/
%   s_bsqi) - none of which otherwise appear as CSV columns - so it is
%   parsed here too, not discarded as a comment.
%
%   rec.t_ms, .ecg_raw, .ecg_filt, .red, .ir, .bp, .bpm, .spo2, .rr_ms,
%       .flags, .sqi, .r_peak, .sb   -- the per-sample CSV columns.
%   rec.hrvLog  -- table, one row per "# HRV" line: t_ms (inferred: the
%       most recent data row at/just before the line), sdnn_ms, rmssd_ms,
%       pnn50_pct, mean_rr_ms, lf_ms2, hf_ms2, lf_hf, lf_nu (NaN before
%       the spectrum is valid), sqi, s_snr, s_searchback, s_rrcv, s_bsqi,
%       n_beats, n_searchback, s_drops.

    raw = fileread(csvPath);
    lines = splitlines(string(raw));
    lines = lines(strlength(lines) > 0);

    isHash   = startsWith(lines, "#");
    isHeader = startsWith(lines, "t_ms,");
    isData   = ~isHash & ~isHeader;

    dataLines = lines(isData);
    parts = split(dataLines, ",");
    if size(parts, 1) == 1
        parts = reshape(parts, 1, []);   % split() quirk for a single row
    end
    num = str2double(parts);

    rec.path     = csvPath;
    rec.t_ms     = num(:, 1);
    rec.ecg_raw  = num(:, 2);
    rec.ecg_filt = num(:, 3);
    rec.red      = num(:, 4);
    rec.ir       = num(:, 5);
    rec.bp       = num(:, 6);
    rec.bpm      = num(:, 7);
    rec.spo2     = num(:, 8);
    rec.rr_ms    = num(:, 9);
    rec.flags    = uint8(num(:, 10));
    rec.sqi      = num(:, 11);
    rec.r_peak   = logical(num(:, 12));
    rec.sb       = logical(num(:, 13));
    rec.n        = size(num, 1);

    dt = diff(rec.t_ms);
    if any(dt ~= 1)
        bad = find(dt ~= 1, 1);
        warning('loadRecording:nonUniformTms', ...
            '%s: t_ms is not strictly +1 per data row at row %d (dt=%g). ', ...
            csvPath, bad, dt(bad));
    end

    % ---- "# HRV ..." ground-truth lines (app.c APP_Loop step 6) ----
    tAtLine = nan(numel(lines), 1);
    tAtLine(isData) = num(:, 1);
    tAtLine = fillmissing(tAtLine, 'previous');

    isHrv = isHash & startsWith(lines, "# HRV");
    hrvLines = lines(isHrv);
    hrvTMs   = tAtLine(isHrv);

    keys = {'sdnn', 'rmssd', 'pnn50', 'meanRR', 'lf', 'hf', 'lf_hf', 'lfnu', ...
            'sqi', 'snr', 'sbq', 'rrcv', 'bsqi', 'beats', 'sb', 'drops'};
    cols = {'sdnn_ms', 'rmssd_ms', 'pnn50_pct', 'mean_rr_ms', 'lf_ms2', 'hf_ms2', ...
            'lf_hf', 'lf_nu', 'sqi', 's_snr', 's_searchback', 's_rrcv', 's_bsqi', ...
            'n_beats', 'n_searchback', 's_drops'};

    nh = numel(hrvLines);
    vals = nan(nh, numel(keys));
    for r = 1:nh
        ln = hrvLines(r);
        for c = 1:numel(keys)
            tok = regexp(ln, keys{c} + "=(-?[\d.]+|-)", 'tokens', 'once');
            if ~isempty(tok) && tok{1} ~= "-"
                vals(r, c) = str2double(tok{1});
            end
        end
    end

    hrvLog = array2table(vals, 'VariableNames', cols);
    hrvLog = addvars(hrvLog, hrvTMs, 'Before', 1, 'NewVariableNames', 't_ms');
    rec.hrvLog = hrvLog;
end
