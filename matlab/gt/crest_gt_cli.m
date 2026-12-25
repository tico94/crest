function summary = crest_gt_cli(robot_json, out_dir, overrides)
% CREST_GT_CLI  Generate a simulated GT dataset from a robot JSON file (crest/robot-matlab/v1).
%
%   summary = crest_gt_cli(robot_json, out_dir)
%   summary = crest_gt_cli(robot_json, out_dir, overrides)
%
%   Reads the generation options from the gt_generation block of robot_json (written by
%   crest.robot.write_matlab_json from the robot YAML) and calls crest_generate_gt. Decimal
%   strings are parsed with str2double. overrides: optional struct whose fields replace the
%   options (for example parallel = false, or the test hooks of crest_generate_gt).
%   Prints start and end markers with the time, so that a stalled run is visible in the logs.

    if nargin < 3, overrides = struct(); end
    r = jsondecode(fileread(robot_json));
    if ~isfield(r, 'gt_generation')
        error('crest_gt_cli: %s has no gt_generation block', robot_json);
    end
    g = r.gt_generation;
    num2 = @(c) [parse_num(c{1}), parse_num(c{2})];
    opts = struct();
    opts.loads_file = g.loads_file;
    if isfield(g, 'loads_label'), opts.loads_label = g.loads_label; end
    opts.case_label = g.case_label;
    opts.n_runs = g.n_runs;
    opts.seed = g.seed;
    opts.replacement_seed = g.replacement_seed;
    opts.tension = num2(as_cell(g.tension));
    opts.tip_force = num2(as_cell(g.tip_force));
    opts.tip_moment = num2(as_cell(g.tip_moment));
    opts.prefer = g.prefer;
    opts.max_attempts = g.max_attempts;
    fn = fieldnames(overrides);
    for i = 1:numel(fn)
        opts.(fn{i}) = overrides.(fn{i});
    end
    fprintf('crest_gt_cli: begin %s (%s)\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), r.name);
    summary = crest_generate_gt(robot_json, out_dir, opts);
    fprintf('crest_gt_cli: end %s (%s)\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), r.name);
end

function c = as_cell(x)
    if iscell(x), c = x; else, c = num2cell(x); end
end

function v = parse_num(x)
    if ischar(x) || isstring(x), v = str2double(x); else, v = double(x); end
    if isnan(v), error('crest_gt_cli: invalid number "%s"', char(string(x))); end
end
