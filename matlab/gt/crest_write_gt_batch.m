function crest_write_gt_batch(out_file, run_ids, y_all)
% CREST_WRITE_GT_BATCH  Write a simulated GT batch file, format (a) (docs/data_formats.md).
%
%   crest_write_gt_batch(out_file, run_ids, y_all)
%
%   run_ids: vector of run ids; y_all: cell array of dense solver states (rows [p, R(:)', v, u, s],
%   crest_tdcr_solve_1seg). Layout: int32 n_runs; per run int32 run_id, int32 n_nodes, then per
%   node the doubles s, p(3), R(9) (column-major), u(3), v(3). The caller makes the write atomic
%   (crest_generate_gt).

    fid = fopen(out_file, 'w');
    if fid == -1
        error('crest_write_gt_batch: cannot open %s', out_file);
    end
    cleaner = onCleanup(@() fclose(fid));
    N_runs = numel(y_all);
    fwrite(fid, int32(N_runs), 'int32');
    for i = 1:N_runs
        y = y_all{i};
        fwrite(fid, int32(run_ids(i)), 'int32');
        fwrite(fid, int32(size(y,1)), 'int32');
        for k = 1:size(y,1)
            row = y(k, :);
            fwrite(fid, row(19), 'double');      % s
            fwrite(fid, row(1:3), 'double');     % p
            fwrite(fid, row(4:12), 'double');    % R
            fwrite(fid, row(16:18), 'double');   % u
            fwrite(fid, row(13:15), 'double');   % v
        end
    end
end
