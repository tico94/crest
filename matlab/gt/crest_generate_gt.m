function summary = crest_generate_gt(robot_json, out_dir, opts)
% CREST_GENERATE_GT  Certified simulated ground truth for a single-segment TDCR.
%
%   summary = crest_generate_gt(robot_json, out_dir, opts)
%
%   robot_json : robot file (crest/robot-matlab/v1, crest_robot_from_json).
%   out_dir    : output folder; must not exist. Files are written to a temporary sibling folder
%                and moved into place only if every run is certified: gt.bin (format a),
%                certificate.csv (format g), loads.csv (format h plus a
%                `source` column), robot.json (copy), generation.json.
%   opts fields (defaults in brackets):
%     loads_file        load-case CSV [run_id, F1..FT, Ftex_x, Ftex_y, Ftex_z] (format h); further
%                       columns are ignored. Empty: sample n_runs cases with `seed`.            ['']
%     loads_label       loads_file as recorded in generation.json (a repository-relative path;
%                       empty: loads_file), so that datasets hold no absolute paths    ['']
%     case_label        `source` of the cases taken from loads_file                       ['input']
%     n_runs            number of load cases: with loads_file, the first n_runs rows of the
%                       file (empty: all rows); otherwise the number of cases drawn      [[]: 60]
%     seed              sampling of new load cases (rng(seed, 'twister'))                     [[]]
%     tension           [min max] N, i.i.d. uniform per tendon ([Ticozzi2026, Sec. IV-A])            [0 20]
%     tip_force         [min max] N, i.i.d. uniform per component, base frame       [-1.5 1.5]
%     tip_moment        [min max] Nm; not drawn when min == max                         [0 0]
%     replacement_seed  rng(replacement_seed, 'twister') before the first replacement draw;
%                       empty: continue the sampling stream                                   [[]]
%     max_attempts      replacement draws per failed case (main_CosseratRod_Helical.m:
%                       max_attempts = N_runs * 5)                                            [5]
%     prefer            crest_solve_certified option                                      ['direct']
%     parallel          parfor over the initial cases (false: for loop)                     [true]
%     test_force_fail   (tests only) run ids treated as not certified in the initial solve    [[]]
%     test_fail_replacements (tests only) treat every replacement as not certified        [false]
%
%   Sampling restates main_CosseratRod_Helical.m: F = Fmin + (Fmax - Fmin) * rand(1, T), then
%   Ftex = Fmin + (Fmax - Fmin) * rand(3, 1), per case. A case that fails certification is
%   replaced by fresh draws, in run-id order, at most max_attempts per case; if a case gets no
%   certified replacement, nothing is written and an error is raised.

    t_start = tic;
    if nargin < 3, opts = struct(); end
    defaults = struct('loads_file', '', 'loads_label', '', 'case_label', 'input', 'n_runs', [], 'seed', [], ...
                      'tension', [0 20], 'tip_force', [-1.5 1.5], 'tip_moment', [0 0], ...
                      'replacement_seed', [], 'max_attempts', 5, 'prefer', 'direct', ...
                      'parallel', true, 'test_force_fail', [], 'test_fail_replacements', false);
    fn = fieldnames(defaults);
    for i = 1:numel(fn)
        if ~isfield(opts, fn{i}), opts.(fn{i}) = defaults.(fn{i}); end
    end
    if exist(out_dir, 'dir') || exist(out_dir, 'file')
        error('crest_generate_gt: %s exists; choose a new output folder', out_dir);
    end
    fprintf('crest_generate_gt: start %s, robot %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), robot_json);

    %% 1. Robot
    [param, L, n, info] = crest_robot_from_json(robot_json);
    T = info.num_tendons;
    fprintf('crest_generate_gt: %s, L = %g m, %d disks, %d tendons\n', info.name, L, n, T);

    %% 2. Load cases
    if ~isempty(opts.loads_file)
        raw = readmatrix(opts.loads_file);
        if size(raw, 2) < 4 + T || any(any(isnan(raw(:, 1:4+T))))
            error('crest_generate_gt: %s needs columns run_id, F1..F%d, Ftex_x, Ftex_y, Ftex_z', ...
                  opts.loads_file, T);
        end
        loads = raw(:, 1:4+T);                 % [run_id, F1..FT, Ftex_x, Ftex_y, Ftex_z]
        if ~isempty(opts.n_runs)
            if opts.n_runs > size(loads, 1)
                error('crest_generate_gt: n_runs = %d, but %s has %d load cases', ...
                      opts.n_runs, opts.loads_file, size(loads, 1));
            end
            loads = loads(1:opts.n_runs, :);   % the first n_runs cases, in file order
        end
        N_runs = size(loads, 1);
        Mtex_all = zeros(N_runs, 3);
        source = repmat({opts.case_label}, N_runs, 1);
    else
        if isempty(opts.seed)
            error('crest_generate_gt: sampling new load cases needs opts.seed');
        end
        rng(opts.seed, 'twister');
        N_runs = opts.n_runs;
        if isempty(N_runs), N_runs = 60; end
        loads = zeros(N_runs, 4 + T);
        Mtex_all = zeros(N_runs, 3);
        for i = 1:N_runs
            [F_i, Ftex_i, Mtex_i] = draw_loads(opts, T);
            loads(i, :) = [i, F_i, Ftex_i'];
            Mtex_all(i, :) = Mtex_i';
        end
        source = repmat({'sampled'}, N_runs, 1);
    end
    if numel(unique(loads(:, 1))) ~= N_runs
        error('crest_generate_gt: run ids must be unique');
    end

    %% 3. Solve all cases
    y_all = cell(N_runs, 1);
    certs = cell(N_runs, 1);
    F_all = loads(:, 2:1+T);
    Ftex_all = loads(:, 2+T:4+T);
    prefer = opts.prefer;
    fprintf('crest_generate_gt: solving %d shapes (%s)...\n', N_runs, datestr(now, 'HH:MM:SS'));
    t_solve = tic;
    % Progress: one line per finished solve. With the Parallel Computing Toolbox the workers send
    % their results through a DataQueue whose callback prints on the client while parfor runs;
    % without it (or with parallel = false) a for loop prints directly. Numerics are identical.
    run_ids = loads(:, 1);
    progress_report('reset', N_runs, run_ids);
    q = [];
    if opts.parallel
        try
            q = parallel.pool.DataQueue;
            afterEach(q, @progress_report);
        catch
            q = [];
            fprintf('crest_generate_gt: parallel pool not available; solving serially\n');
        end
    end
    if ~isempty(q)
        parfor i = 1:N_runs
            t_i = tic;
            [y_i, c_i] = crest_solve_certified(F_all(i, :), Ftex_all(i, :)', Mtex_all(i, :)', ...
                                               L, param, n, struct('prefer', prefer));
            y_all{i} = y_i;
            certs{i} = c_i;
            send(q, progress_item(i, c_i, toc(t_i)));
        end
    else
        for i = 1:N_runs
            t_i = tic;
            [y_all{i}, certs{i}] = crest_solve_certified(F_all(i, :), Ftex_all(i, :)', Mtex_all(i, :)', ...
                                                         L, param, n, struct('prefer', prefer));
            progress_report(progress_item(i, certs{i}, toc(t_i)));
        end
    end
    fprintf('crest_generate_gt: solved in %.1f s\n', toc(t_solve));
    certs = [certs{:}];
    ok = [certs.ok];
    ok(ismember(loads(:, 1)', opts.test_force_fail)) = false;   % test hook

    %% 4. Replacements (run-id order)
    attempts = zeros(N_runs, 1);
    replaced = struct('run_id', {}, 'original', {}, 'attempts', {}, 'reasons', {});
    [~, order] = sort(loads(:, 1));
    failed = order(~ok(order))';
    if ~isempty(failed)
        fprintf('crest_generate_gt: %d case(s) not certified: %s; drawing replacements\n', ...
                numel(failed), mat2str(loads(failed, 1)'));
        if ~isempty(opts.replacement_seed)
            rng(opts.replacement_seed, 'twister');
        end
    end
    for i = failed
        reasons = {certs(i).reason};
        original = [loads(i, 2:end), Mtex_all(i, :)];
        success = false;
        for a = 1:opts.max_attempts
            [F_r, Ftex_r, Mtex_r] = draw_loads(opts, T);
            fprintf('crest_generate_gt: run %d, replacement draw %d of %d (%s)...\n', loads(i, 1), a, ...
                    opts.max_attempts, datestr(now, 'HH:MM:SS'));
            t_r = tic;
            [y_r, c_r] = crest_solve_certified(F_r, Ftex_r, Mtex_r, L, param, n, struct('prefer', prefer));
            fprintf('crest_generate_gt: run %d, replacement draw %d: %s (%.1f s)\n', loads(i, 1), a, ...
                    c_r.reason, toc(t_r));
            if c_r.ok && ~opts.test_fail_replacements
                y_all{i} = y_r; certs(i) = c_r;
                loads(i, 2:end) = [F_r, Ftex_r'];
                Mtex_all(i, :) = Mtex_r';
                source{i} = 'replacement';
                attempts(i) = a;
                success = true;
                break
            end
            reasons{end+1} = c_r.reason; %#ok<AGROW>
        end
        replaced(end+1) = struct('run_id', loads(i, 1), 'original', original, ...
                                 'attempts', a, 'reasons', {reasons}); %#ok<AGROW>
        if ~success
            error('crest_generate_gt: run %d: no certified replacement in %d attempts. Dataset NOT written.', ...
                  loads(i, 1), opts.max_attempts);
        end
        fprintf('crest_generate_gt: run %d replaced (attempt %d)\n', loads(i, 1), a);
    end

    %% 5. Certification report (format g)
    fprintf('\n run | ok | steps | max|res| [N,Nm] | sign chg | sigma dips | direct solve: converged, max|dp| [m] | returned | status\n');
    for i = 1:N_runs
        c = certs(i);
        fprintf('%4d | %d  | %5d | %14.2e | %8d | %10d | %d, %.2e | %-12s | %s\n', loads(i,1), c.ok, c.n_steps, ...
            c.res_final, c.n_sign_changes, c.n_sigma_dips, c.direct_converged, c.direct_max_dp, c.returned, c.reason);
    end
    if ~all([certs.ok])
        error('crest_generate_gt: runs not certified: %s. Dataset NOT written.', mat2str(loads(~[certs.ok], 1)'));
    end
    fprintf('\nAll %d runs certified (max residual %.2e; %d direct solve, %d continuation; bistable runs: %s; replacements: %d).\n', ...
        N_runs, max([certs.res_final]), nnz(strcmp({certs.returned}, 'direct')), ...
        nnz(strcmp({certs.returned}, 'continuation')), mat2str(loads([certs.bistable], 1)'), numel(replaced));

    %% 6. Write (temporary sibling folder, then move into place)
    tmp_dir = [out_dir '.tmp_' datestr(now, 'yyyymmddTHHMMSS')];
    mkdir(tmp_dir);
    crest_write_gt_batch(fullfile(tmp_dir, 'gt.bin'), loads(:, 1), y_all);

    Tc = table(loads(:,1), [certs.ok]', [certs.n_steps]', [certs.res_final]', [certs.n_sign_changes]', ...
        [certs.n_sigma_dips]', [certs.min_dip_ratio]', [certs.direct_converged]', [certs.direct_max_dp]', ...
        [certs.bistable]', {certs.returned}', ...
        'VariableNames', {'run_id','certified','n_steps','max_abs_res','n_sign_changes', ...
                          'n_sigma_dips','min_dip_ratio','direct_converged','direct_max_dp_m', ...
                          'bistable','returned'});
    writetable(Tc, fullfile(tmp_dir, 'certificate.csv'));

    write_loads(fullfile(tmp_dir, 'loads.csv'), loads, Mtex_all, source, T, opts.tip_moment);
    copyfile(robot_json, fullfile(tmp_dir, 'robot.json'));

    gen = struct();
    gen.schema = 'crest/gt-generation/v1';
    gen.robot = info.name;
    gen.matlab_version = version;
    gen.computer = computer;
    gen.finished = datestr(now, 'yyyy-mm-ddTHH:MM:SS');
    gen.elapsed_s = toc(t_start);
    gen.n_runs = N_runs;
    gen.num_tendons = T;
    gen.n_disks = n;
    gen.length_m = L;
    if isempty(opts.loads_label)
        gen.loads_file = opts.loads_file;
    else
        gen.loads_file = opts.loads_label;
    end
    gen.case_label = opts.case_label;
    gen.seed = opts.seed;
    gen.replacement_seed = opts.replacement_seed;
    gen.max_attempts = opts.max_attempts;
    gen.ranges = struct('tension_N', opts.tension, 'tip_force_N', opts.tip_force, 'tip_moment_Nm', opts.tip_moment);
    gen.prefer = opts.prefer;
    gen.replacements = replaced;
    gen.n_direct = nnz(strcmp({certs.returned}, 'direct'));
    gen.n_continuation = nnz(strcmp({certs.returned}, 'continuation'));
    gen.bistable_runs = loads([certs.bistable], 1)';
    gen.max_abs_res = max([certs.res_final]);
    fid = fopen(fullfile(tmp_dir, 'generation.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(gen, 'PrettyPrint', true));
    fclose(fid);

    movefile(tmp_dir, out_dir);
    fprintf('crest_generate_gt: written %s (%.1f s); end %s\n', out_dir, toc(t_start), datestr(now, 'yyyy-mm-dd HH:MM:SS'));
    summary = gen;
end

function [F_d, Ftex_d, Mtex_d] = draw_loads(opts, T)
% Restates the sampling of main_CosseratRod_Helical.m; the tip moment is drawn only for a
% non-degenerate range (the C1 load cases have no tip moment).
    Fb = opts.tension; Ftb = opts.tip_force; Mb = opts.tip_moment;
    F_d = Fb(1) + (Fb(2) - Fb(1)) * rand(1, T);
    Ftex_d = Ftb(1) + (Ftb(2) - Ftb(1)) * rand(3, 1);
    if Mb(1) == Mb(2)
        Mtex_d = Mb(1) * ones(3, 1);
    else
        Mtex_d = Mb(1) + (Mb(2) - Mb(1)) * rand(3, 1);
    end
end

function item = progress_item(i, c, elapsed_s)
% What a solve reports to progress_report (small struct, sent from the workers).
    item = struct('i', i, 'ok', c.ok, 'returned', c.returned, 'n_steps', c.n_steps, ...
                  'reason', c.reason, 'elapsed_s', elapsed_s);
end

function progress_report(item, n_total_in, run_ids_in)
% Prints one progress line per finished solve: count, run id, certification, time of the solve,
% elapsed time, and a rough estimate of the remaining time (elapsed / done * left).
% progress_report('reset', N, run_ids) starts a new count.
    persistent n_total n_done run_ids t0
    if ischar(item)
        n_total = n_total_in; n_done = 0; run_ids = run_ids_in; t0 = tic;
        return
    end
    n_done = n_done + 1;
    el = toc(t0);
    if item.ok
        status = sprintf('%s; returned %s, %d steps', item.reason, item.returned, item.n_steps);
    else
        status = sprintf('NOT certified (%s)', item.reason);
    end
    w = numel(sprintf('%d', n_total));
    fprintf('crest_generate_gt: [%*d/%d] run %d %s in %.1f s; elapsed %s, remaining about %s\n', ...
            w, n_done, n_total, run_ids(item.i), status, item.elapsed_s, fmt_hms(el), ...
            fmt_hms(el / n_done * (n_total - n_done)));
end

function s = fmt_hms(t)
    t = round(t);
    if t >= 3600
        s = sprintf('%d:%02d:%02d', floor(t / 3600), floor(mod(t, 3600) / 60), mod(t, 60));
    else
        s = sprintf('%02d:%02d', floor(t / 60), mod(t, 60));
    end
end

function write_loads(file, loads, Mtex_all, source, T, tip_moment)
% Format (h) with T tendon columns, the tip-moment columns only for a non-degenerate range, and the
% `source` of each case; doubles with 17 significant digits (round trip).
    fid = fopen(file, 'w');
    if fid == -1, error('crest_generate_gt: cannot open %s', file); end
    hdr = ['run_id', sprintf(',F%d_N', 1:T), ',Ftex_x_N,Ftex_y_N,Ftex_z_N'];
    with_m = tip_moment(1) ~= tip_moment(2);
    if with_m, hdr = [hdr, ',Mtex_x_Nm,Mtex_y_Nm,Mtex_z_Nm']; end
    fprintf(fid, '%s,source\n', hdr);
    for i = 1:size(loads, 1)
        fprintf(fid, '%d', loads(i, 1));
        fprintf(fid, ',%.17g', loads(i, 2:end));
        if with_m, fprintf(fid, ',%.17g', Mtex_all(i, :)); end
        fprintf(fid, ',%s\n', source{i});
    end
    fclose(fid);
end
