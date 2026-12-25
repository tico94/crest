function [run_ids, y_all] = crest_read_gt_batch(in_file)
% CREST_READ_GT_BATCH  Read a simulated GT batch file, format (a) (docs/data_formats.md).
%
%   [run_ids, y_all] = crest_read_gt_batch(in_file)
%
%   Returns the run ids and, per run, the states in the column layout of the solver
%   (rows [p, R(:)', v, u, s]), so that crest_write_gt_batch(file, run_ids, y_all) reproduces the
%   file byte for byte. Rejects truncated files and trailing bytes.

    fid = fopen(in_file, 'r');
    if fid == -1
        error('crest_read_gt_batch: cannot open %s', in_file);
    end
    cleaner = onCleanup(@() fclose(fid));
    N_runs = fread(fid, 1, 'int32=>double');
    if isempty(N_runs) || N_runs < 0
        error('crest_read_gt_batch: %s: missing or invalid run count', in_file);
    end
    run_ids = zeros(N_runs, 1);
    y_all = cell(N_runs, 1);
    for i = 1:N_runs
        hdr = fread(fid, 2, 'int32=>double');
        if numel(hdr) ~= 2 || hdr(2) < 0
            error('crest_read_gt_batch: %s: truncated header of run %d', in_file, i);
        end
        run_ids(i) = hdr(1);
        rec = fread(fid, [19, hdr(2)], 'double=>double');
        if size(rec, 2) ~= hdr(2)
            error('crest_read_gt_batch: %s: truncated run %d', in_file, i);
        end
        rec = rec';
        % file record: s, p(3), R(9), u(3), v(3)  ->  solver row: p, R, v, u, s
        y_all{i} = [rec(:, 2:4), rec(:, 5:13), rec(:, 17:19), rec(:, 14:16), rec(:, 1)];
    end
    extra = fread(fid, 1, 'uint8');
    if ~isempty(extra)
        error('crest_read_gt_batch: %s: trailing bytes after %d runs', in_file, N_runs);
    end
end
