function stuck = railStuck(ecgRaw)
%RAILSTUCK Port of app.c's rail_update()/rail_stuck (the "reference lead
%   pulled" ADC-rail proxy for lead-off, fully derived from ecg_raw -- see
%   app.c's "Rail-pinned signal detection" comment for the hardware
%   finding that motivated it: LO+/LO- never trips on this 3-wire cable's
%   reference lead, so this is the ONLY lead-off signal this MATLAB port
%   can see).
%
%   NOTE ON COVERAGE: the firmware's real lead_off is
%   `lead_off_debounced() || rail_stuck` -- lead_off_debounced() reads the
%   AD8232 LO+/LO- GPIO pins live and has no CSV column, so it cannot be
%   replayed here. This function returns rail_stuck only. Per the comment
%   above, that is actually the more load-bearing half for this hardware's
%   dominant failure mode; simulateMainLoop.m's lead-off handling will
%   still diverge from the firmware's logged flags whenever a genuine
%   RA/LA electrode came off WITHOUT railing the ADC.
%
%   Returns a logical column vector.

    x = double(ecgRaw(:));
    n = numel(x);
    LO = 150; HI = 3950; STUCK_MS = 200; CLEAR_MS = 200;

    bad = (x <= LO) | (x >= HI);
    stuck = false(n, 1);
    bad_run = 0; good_run = 0; s = false;
    for i = 1:n
        if bad(i)
            bad_run = bad_run + 1; good_run = 0;
            if bad_run >= STUCK_MS, s = true; end
        else
            good_run = good_run + 1; bad_run = 0;
            if good_run >= CLEAR_MS, s = false; end
        end
        stuck(i) = s;
    end
end
