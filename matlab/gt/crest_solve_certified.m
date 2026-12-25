function [y, cert] = crest_solve_certified(F, Ftex, Mtex, L, param, n, opts)
% CREST_SOLVE_CERTIFIED Solves crest_tdcr_solve_1seg with a convergence certificate.
%
%   The equilibrium is tracked by load continuation from the unloaded straight
%   rod (lambda = 0) to the full load (lambda = 1), scaling F, Ftex and Mtex
%   together and warm-starting each step from the previous one. The returned
%   shape is certified (cert.ok = true) only if:
%     1. Convergence: every continuation step, including the final one,
%        satisfies the disk equilibrium equations to max|res| <= opts.res_tol
%        [N, Nm] (fsolve is restarted from its own output to polish).
%     2. Continuity: no node moves more than opts.dp_max [m] between two
%        consecutive steps (steps are halved down to opts.dlam_min), so the
%        path does not jump to another branch (snap-through).
%     3. No singular point crossed: sign(det(J)) of the residual Jacobian never
%        changes (odd eigenvalue crossings), and no interior minimum of the
%        smallest singular value of J drops to ~0 when refined (even
%        crossings, e.g. symmetric buckling).
%     4. Uniqueness check: a direct solve from the straight-rod guess at full
%        load, if it converges, lands on the same shape (max position
%        difference <= opts.agree_tol [m]).
%   Conditions 2-3 ensure the shape lies on the branch reached by quasi-static
%   loading from the straight rod.
%
%   opts.prefer selects the returned equilibrium:
%     'continuation' (default): the shape reached by quasi-static loading; a
%         different direct-solve equilibrium (bistability) fails condition 4.
%     'direct': the direct-solve shape whenever it converges, otherwise the
%         continuation shape. Conditions 1-3 must still hold along the path;
%         a bistable direct-solve equilibrium is accepted only if it satisfies
%         condition 1 and has the same sign(det(J)) as the continuation
%         equilibrium (cert.bistable = true).
%
%   Returns y = [] if continuation fails.
%
% Certified solve of L. Ticozzi, used for the simulated datasets of [Ticozzi2026].

    if nargin < 7, opts = struct(); end
    defaults = struct('res_tol', 1e-6, 'dlam0', 0.1, 'dlam_min', 1/1280, ...
                      'max_polish', 3, 'dp_max', 0.01, 'dip_ratio', 1e-2, ...
                      'agree_tol', 1e-6, 'cross_check', true, 'prefer', 'continuation');
    fn = fieldnames(defaults);
    for i = 1:numel(fn)
        if ~isfield(opts, fn{i}), opts.(fn{i}) = defaults.(fn{i}); end
    end

    g_straight = repmat([0;0;1;0;0;0], n, 1);

    % --- Unloaded straight rod; fixes the scaling used for sigma_min ---
    [y, sol, r, J, ok] = attempt(g_straight, 0);
    if ~ok
        error('crest_solve_certified: unloaded straight rod not recovered.');
    end
    D1 = 1 ./ max(abs(J), [], 2);
    D2 = 1 ./ max(abs(D1 .* J), [], 1);
    s_prev = det_sign(J);
    path = [0, max(abs(r)), s_prev, sigma_min(J)];   % [lambda, max|res|, sign(det J), sigma_min]
    sols = {sol};

    % --- Load continuation ---
    lam = 0; dlam = opts.dlam0;
    n_sign_changes = 0;
    while lam < 1
        lam_t = lam + dlam;
        if lam_t > 1 - 1e-9, lam_t = 1; end
        [y_t, sol_t, r_t, J_t, ok_t] = attempt(sol, lam_t);
        if ok_t && max(vecnorm(y_t(:,1:3) - y(:,1:3), 2, 2)) <= opts.dp_max
            lam = lam_t;
            y = y_t; sol = sol_t; r = r_t;
            s = det_sign(J_t);
            if s ~= s_prev, n_sign_changes = n_sign_changes + 1; end
            s_prev = s;
            path(end+1, :) = [lam, max(abs(r)), s, sigma_min(J_t)]; %#ok<AGROW>
            sols{end+1} = sol; %#ok<AGROW>
            dlam = min(2*dlam, opts.dlam0);
        else
            dlam = dlam / 2;
            if dlam < opts.dlam_min
                if ok_t, reason = 'discontinuous path'; else, reason = 'no convergence'; end
                y = [];
                cert = make_cert(false, reason, lam, path, n_sign_changes, 0, NaN, NaN, false, NaN, ...
                                 false, 'none');
                return
            end
        end
    end

    % --- Even crossings: refine interior minima of sigma_min ---
    n_dips = 0; min_dip_ratio = 1;
    sg = path(:, 4);
    for k = 2:size(path, 1) - 1
        if sg(k) < sg(k-1) && sg(k) < sg(k+1)
            f = @(l) sigma_min(jacobian_at(sols{k}, l));
            [~, s_ref] = fminbnd(f, path(k-1, 1), path(k+1, 1), optimset('TolX', 1e-4));
            ratio = min(s_ref, sg(k)) / min(sg(k-1), sg(k+1));
            min_dip_ratio = min(min_dip_ratio, ratio);
            if ratio < opts.dip_ratio, n_dips = n_dips + 1; end
        end
    end

    % --- Independent cross-check: direct solve from the straight rod ---
    prefer_direct = strcmp(opts.prefer, 'direct');
    direct_ok = false; dp = NaN;
    if opts.cross_check || prefer_direct
        [y_d, ~, r_d, J_d, direct_ok] = attempt(g_straight, 1);
        if direct_ok
            dp = max(vecnorm(y_d(:,1:3) - y(:,1:3), 2, 2));
        end
    end
    bistable = direct_ok && dp > opts.agree_tol;

    returned = 'continuation';
    if n_sign_changes > 0 || n_dips > 0
        ok = false; reason = 'singular point crossed';
    elseif ~bistable
        ok = true; reason = 'certified';
    elseif prefer_direct && det_sign(J_d) == path(end, 3)
        ok = true; reason = 'certified (bistable, direct-solve equilibrium)';
    else
        ok = false; reason = 'direct solve finds a different equilibrium';
    end
    if prefer_direct && direct_ok
        y = y_d; r = r_d; returned = 'direct';
    end
    cert = make_cert(ok, reason, 1, path, n_sign_changes, n_dips, min_dip_ratio, ...
                     max(abs(r)), direct_ok, dp, bistable, returned);

    %% Single solve at load factor lam, with residual polishing
    function [y_a, sol_a, r_a, J_a, ok_a] = attempt(guess, lam_a)
        y_a = []; sol_a = guess; r_a = inf; J_a = [];
        for p = 0:opts.max_polish
            [~, y_a, r_a, ef, J_a, sol_a] = evalc(['crest_tdcr_solve_1seg(' ...
                'sol_a, lam_a*F, lam_a*Ftex, lam_a*Mtex, L, param, n)']);
            if isempty(y_a) || ef <= 0
                break
            end
            if max(abs(r_a)) <= opts.res_tol
                break
            end
        end
        ok_a = ~isempty(y_a) && max(abs(r_a)) <= opts.res_tol;
    end

    function J_l = jacobian_at(guess, lam_l)
        [~, ~, ~, J_l] = attempt(guess, lam_l);
    end

    function s_min = sigma_min(J_s)
        % Smallest singular value of J with the fixed scaling of the unloaded rod
        s_min = min(svd((D1 .* J_s) .* D2));
    end
end

function s = det_sign(J)
    [~, U, P] = lu(J);
    s = sign(det(P)) * prod(sign(diag(U)));
end

function cert = make_cert(ok, reason, lam_reached, path, n_sign_changes, n_dips, ...
                          min_dip_ratio, res_final, direct_ok, dp_direct, bistable, returned)
    cert = struct('ok', ok, ...
                  'reason', reason, ...
                  'lambda_reached', lam_reached, ...
                  'n_steps', size(path, 1) - 1, ...
                  'path', path, ...                 % [lambda, max|res|, sign(det J), sigma_min]
                  'n_sign_changes', n_sign_changes, ...
                  'n_sigma_dips', n_dips, ...
                  'min_dip_ratio', min_dip_ratio, ...
                  'res_final', res_final, ...
                  'direct_converged', direct_ok, ...
                  'direct_max_dp', dp_direct, ...
                  'bistable', bistable, ...
                  'returned', returned);
end
