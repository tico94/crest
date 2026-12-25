% CREST_TDCR_SOLVE_1SEG  Static equilibrium of a single-segment tendon-driven continuum robot with
% arbitrary tendon routing (subsegment Cosserat-rod model).
%
%   [y_total, res, exitflag, J, sol] = crest_tdcr_solve_1seg(init_guess, F, Ftex, Mtex, L, param, n)
%
%   Model: each subsegment between consecutive disks is a Cosserat rod without distributed loads;
%   the unknowns are the strains [v; u] at the base and after each disk (6n values); fsolve drives
%   the disk equilibrium residuals to zero; tendon forces act along straight segments between
%   consecutive hole positions, with the axial component removed at intermediate disks; the tip
%   load (Ftex, Mtex) acts at the last disk. This is the VCref model of [1] (repository
%   tdcr-modeling, Models/VC/VCref_solver.m) for one segment, extended by L. Ticozzi to per-disk
%   tendon hole positions (helical routing) and to any number of tendons.
%
%   Inputs: init_guess (6n x 1), F (tendon tensions, 1 x T, N), Ftex, Mtex (3 x 1, base frame),
%   L (m), param (crest_robot_from_json: param.tube1.Kbt, .Kse; param.tendon.r_paths (3 x T x n),
%   .r_base (3 x T)), n (number of disks). Outputs: y_total (dense state,
%   rows [p, R(:)', v, u, s]), res (6n x 1), exitflag, J (fsolve Jacobian), sol (6n x 1).
%
%   The number of tendons T is taken from param.tendon.r_paths. For the simulated datasets of
%   crest, the fsolve and ode45 options, the grid, the residuals, the tendon force model, and the
%   order of all floating-point operations are those that produced the results of [2].
%
%   [2] L. Ticozzi, S. Dash, Y. Liu, P. A. Vela, and P. Tsiotras, arXiv:2604.15619, 2026.
%
%   [1] P. Rao, Q. Peyron, S. Lilge, and J. Burgner-Kahrs, "How to model tendon-driven continuum
%       robots and benchmark modelling performance," Front. Robot. AI, vol. 7, 2021,
%       doi: 10.3389/frobt.2020.630245.
%
%   Derived from tdcr-modeling (https://github.com/SvenLilge/tdcr-modeling, commit 379d34a),
%   Copyright (C) 2021 Continuum Robotics Laboratory, University of Toronto Mississauga;
%   Copyright (c) 2023 Continuum Robotics Lab; MIT License (matlab/third_party/tdcr_modeling/LICENSE).

function [y_total, res, exitflag, J, sol] = crest_tdcr_solve_1seg(init_guess, F, Ftex, Mtex, L, param, n)
% Optional outputs (for convergence certification, see crest_solve_certified):
%   res      : equilibrium residuals at the disks [N; Nm], 6n x 1
%   exitflag : fsolve exit flag
%   J        : fsolve Jacobian of the residuals at the returned point
%   sol      : converged unknowns [v; u] at the base and after each disk, 6n x 1

    % Time steps for integration (Disk locations)
    Break_Points = linspace(0, L, n+1);
    
    % Stiffness
    Kbt = param.tube1.Kbt;
    Kse = param.tube1.Kse;
    
    % Solver Options
    % options1 = optimset('Display','iter','TolFun',1e-4);
    options1 = optimoptions('fsolve', 'Display','iter',...
        'FunctionTolerance',1e-4, 'MaxFunctionEvaluations',3.5e3);
    
    % Extract variable paths
    r_paths = param.tendon.r_paths; 
    num_t = size(r_paths, 2);  % number of tendons
    
    % 1. Find Equilibrium State (Disk States Only)
    tic;
    [sol, res, exitflag, output, J] = fsolve(@optim_f, init_guess, options1);
    toc;

    if exitflag <= 0
        warning('crest_tdcr_solve_1seg: fsolve did not converge.');
        y_total = [];
        return
    end

    % 2. Compute Final Dense Trajectory (Fixed Grid)
    [y_total] = compute_trajectory(sol);

    %% Nested Solver Function
    function [res] = optim_f(input)
        % For the optimizer, we technically only need the residuals at the disks.
        % However, we use the same trajectory function. 
        [~, res_mat] = compute_trajectory(input);
        res = res_mat;
    end

    %% Trajectory Computer
    function [y_tot, res_mat] = compute_trajectory(input)
        y_tot = [];
        m_states = zeros(n+1, 19);
        res_mat = zeros(6*n, 1);
        
        % Init State (Base)
        s_init = 0;
        R_init = eye(3);  
        p_init = [0,0,0];
        init_state_segment = [p_init, reshape(R_init,1,9), input(1:6)', s_init];
        m_states(1,:) = init_state_segment;
        
        % Forward Integration Loop
        for k = 1:n
            % Integrate segment k
            [y_seg] = run_IVP(init_state_segment, k); 
            
            % Accumulate Trajectory (avoiding duplicates at boundaries)
            if k == 1
                y_tot = [y_tot; y_seg];
            else
                y_tot = [y_tot; y_seg(2:end, :)]; % Skip first point (dup)
            end
            
            % Update state for next step
            m_states(k+1,:) = y_seg(end,:);
            
            % Extract Current State at Disk k
            % Note: y_seg(end,:) is the state at Break_Points(k+1)
            p_c = y_seg(end,1:3)';
            R_c = reshape(y_seg(end,4:12),3,3);
            v_c = y_seg(end,13:15)';
            u_c = y_seg(end,16:18)';
            
            % Extract Next Guess
            u_n=[0;0;0]; v_n=[0;0;1];
            if k < n
                v_n = input(6*k+1 : 6*k+3);
                u_n = input(6*k+4 : 6*k+6);
            end
            
            % Elastic Equilibrium Errors
            n_c = R_c * Kse * (v_c - [0;0;1]);
            m_c = R_c * Kbt * u_c;
            n_n = R_c * Kse * (v_n - [0;0;1]);
            m_n = R_c * Kbt * u_n;
            
            res_mat((k-1)*6+1 : (k-1)*6+3) = n_c - n_n;
            res_mat((k-1)*6+4 : (k-1)*6+6) = m_c - m_n;
            
            % Update Init for next segment
            if k < n
                init_state_segment = [y_seg(end,1:12), input(6*k+1:6*k+6)', y_seg(end,19)];
            end
        end
        
        % --- TENDON FORCE CALCULATION (Same as fixed version) ---
        for k = 1:n
            y_curr = m_states(k+1,:);
            p_c = y_curr(1:3)';
            R_c = reshape(y_curr(4:12),3,3);
            
            y_prev = m_states(k,:);
            p_p = y_prev(1:3)';
            R_p = reshape(y_prev(4:12),3,3);
            
            tendon_pos_cur = zeros(3,num_t);
            tendon_pos_prev = zeros(3,num_t);
            
            for m = 1:num_t
                r_c = r_paths(:, m, k); 
                tendon_pos_cur(:,m) = R_c * r_c + p_c;
                if k == 1
                    r_p_vec = param.tendon.r_base(:, m); % Base holes (s = 0)
                else
                    r_p_vec = r_paths(:, m, k-1);
                end
                tendon_pos_prev(:,m) = R_p * r_p_vec + p_p;
            end
            
            if k < n
                y_next = m_states(k+2,:);
                p_n = y_next(1:3)';
                R_n = reshape(y_next(4:12),3,3);
                tendon_pos_next = zeros(3,num_t);
                for m = 1:num_t
                    r_n_vec = r_paths(:, m, k+1);
                    tendon_pos_next(:,m) = R_n * r_n_vec + p_n;
                end
            end
            
            zi = R_c(:,3);
            F_tendon = [0;0;0];
            M_tendon = [0;0;0];
            
            for m = 1:num_t
                dir1 = tendon_pos_prev(:,m) - tendon_pos_cur(:,m);
                force1 = F(m) * dir1 ./ norm(dir1);
                
                if k < n
                    dir2 = tendon_pos_next(:,m) - tendon_pos_cur(:,m);
                    force2 = F(m) * dir2 ./ norm(dir2);
                    f_disk = force1 + force2;
                    f_applied = f_disk - (zi' * f_disk) * zi;
                else
                    f_applied = force1; 
                end
                
                F_tendon = F_tendon + f_applied;
                pos = tendon_pos_cur(:,m) - p_c;
                M_tendon = M_tendon + cross(pos, f_applied);
            end
            
            idx_F = (k-1)*6+1 : (k-1)*6+3;
            idx_M = (k-1)*6+4 : (k-1)*6+6;
            
            res_mat(idx_F) = res_mat(idx_F) - F_tendon;
            res_mat(idx_M) = res_mat(idx_M) - M_tendon;
            
            if k == n
                res_mat(idx_F) = res_mat(idx_F) - Ftex;
                res_mat(idx_M) = res_mat(idx_M) - Mtex;
            end
        end
    end

    %% IVP Integration (FIXED GRID)
    function [y] = run_IVP(y_init, k)
        % Integration Options
        options = odeset('AbsTol',1e-6, 'RelTol',1e-3);
        
        % --- FIXED OUTPUT GRID ---
        % Define number of points per segment
        steps_per_segment = 25; 
        s_span = linspace(Break_Points(k), Break_Points(k+1), steps_per_segment);
        
        % Run ODE45 with vector tspan -> Forces output at these s values only
        [~, y] = ode45(@(s,y) deriv(y), s_span, y_init, options);
    end

    function [dy] = deriv(y)
        u = y(16:18);  
        v = y(13:15);  
        R = reshape(y(4:12), 3, 3);
        
        v_dot = -Kse \ (cross(u, Kse*(v-[0;0;1]))); 
        u_dot = -Kbt \ (cross(u, Kbt*u) + cross(v, Kse*(v-[0;0;1])));
        
        p_dot = R * v;
        R_dot = R * [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
        s_dot = 1;
        
        dy = [p_dot; reshape(R_dot,9,1); v_dot; u_dot; s_dot];
    end
end