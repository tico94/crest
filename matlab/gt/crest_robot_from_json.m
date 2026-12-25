function [param, L, n, info] = crest_robot_from_json(json_file)
% CREST_ROBOT_FROM_JSON  Solver parameters of a single-segment TDCR from a robot JSON file.
%
%   [param, L, n, info] = crest_robot_from_json(json_file)
%
%   json_file: schema crest/robot-matlab/v1, written by crest.robot.to_matlab_json from a robot
%   YAML (crest/robot/v1). Floating-point values are decimal
%   strings (Python repr) parsed with str2double, so they reach MATLAB with correct rounding
%   independently of the JSON parser; tendon angles theta0 are expressions evaluated by
%   crest_eval_angle.
%
%   Returns the param struct of crest_tdcr_solve_1seg (tube1, tendon, q_disks), the length L (m), the number of disks n, and info (name, number of
%   tendons, theta0 values, radii, turns).
%
%   The expressions restate the original C1 parameter script in the same operation order,
%   generalized to T tendons with per-tendon radius and the routing law theta = theta0 + turns * (prog * (2*pi)),
%   prog = k/n. For C1 (theta0 = 0, 2*pi/3, 4*pi/3; turns = 1, 0, 0; radius 10 mm)
%   every value equals the original C1 parameters bit for bit: 0 + 1*x = x and theta0 + 0*x = theta0 are
%   exact.

    r = jsondecode(fileread(json_file));
    if ~isfield(r, 'schema') || ~strcmp(r.schema, 'crest/robot-matlab/v1')
        error('crest_robot_from_json: %s is not a crest/robot-matlab/v1 file', json_file);
    end
    num = @(x) parse_num(x);

    % 1. Segment definitions
    n = r.n_disks;
    if ~(isnumeric(n) && isscalar(n) && n >= 1 && n == round(n))
        error('crest_robot_from_json: n_disks must be a positive integer');
    end
    L = num(r.length);
    l = (L/n) * ones(1, n);

    % 2. Tendon routing
    td = r.tendons;
    if iscell(td), td = [td{:}]; end
    T = numel(td);
    if T < 1
        error('crest_robot_from_json: at least one tendon is required');
    end
    radii = zeros(1, T); th0 = zeros(1, T); turns = zeros(1, T);
    for m = 1:T
        radii(m) = num(td(m).radius);
        th0(m) = crest_eval_angle(td(m).theta0);
        turns(m) = num(td(m).turns);
    end
    r_paths = zeros(3, T, n);
    for k = 1:n
        prog = k / n;
        for m = 1:T
            theta = th0(m) + turns(m) * (prog * (2 * pi));
            r_paths(:, m, k) = [radii(m) * cos(theta); radii(m) * sin(theta); 0];
        end
    end
    % Base holes (s = 0) at theta0; cos and sin of the row of angles.
    r_base = [radii .* cos(th0); radii .* sin(th0); zeros(1, T)];

    % 3. Backbone stiffness
    cs = r.cross_section;
    switch cs.type
        case 'circular'
            E = num(r.material.youngs_modulus);
            nu = num(r.material.poisson_ratio);
            G = E / (2*(1+nu));
            ro = num(cs.outer_radius);
            ri = num(cs.inner_radius);
            I = 1/4 * pi * (ro^4 - ri^4);
            A = pi * (ro^2 - ri^2);
            Kbt = diag([E*I, E*I, G*2*I]);
            Kse = diag([G*A, G*A, E*A]);
        case 'custom'
            ro = NaN; ri = NaN; A = NaN;
            Kbt = diag([num(cs.EI_x), num(cs.EI_y), num(cs.GJ)]);
            Kse = diag([num(cs.GA_x), num(cs.GA_y), num(cs.EA)]);
        otherwise
            error('crest_robot_from_json: unknown cross-section type %s', cs.type);
    end

    % 4. Masses (not used by the static solver)
    g = 9.81;
    rho_bb = num(r.material.density);
    m_bb_val = A * rho_bb * L;
    m_bb = (m_bb_val / n) * ones(size(l)) * g;
    m_disk = num(r.disk_mass) * ones(1, n) * g;

    tube1 = struct('L', L, 'ro', ro, 'ri', ri, 'A', A, 'Kbt', Kbt, 'Kse', Kse);
    tendon = struct('r_paths', r_paths, 'r_base', r_base, 'num', T);
    param = struct('tube1', tube1, 'tendon', tendon, 'q_disks', (m_disk + m_bb)./l);

    info = struct('name', r.name, 'num_tendons', T, 'theta0', th0, 'radius', radii, 'turns', turns);
end

function v = parse_num(x)
    if ischar(x) || isstring(x)
        v = str2double(x);
    elseif isnumeric(x) && isscalar(x)
        v = double(x);
    else
        error('crest_robot_from_json: expected a number or a decimal string');
    end
    if ~isfinite(v)
        error('crest_robot_from_json: value "%s" is not a finite number', char(string(x)));
    end
end
