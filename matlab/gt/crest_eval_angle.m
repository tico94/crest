function v = crest_eval_angle(expr)
% CREST_EVAL_ANGLE  Value of a restricted arithmetic expression in pi.
%
%   v = crest_eval_angle(expr)
%
%   Grammar (whitespace ignored):
%     expr    := term   { ('+' | '-') term }
%     term    := factor { ('*' | '/') factor }
%     factor  := '-' factor | primary
%     primary := number | 'pi' | '(' expr ')'
%     number  := digits [ '.' digits ]  |  '.' digits
%   Binary operators are evaluated left to right with the usual precedence, so '2*pi/3' is
%   (2*pi)/3, exactly the expression `2 * pi / 3` of the C1 parameters. The Python
%   evaluator crest.robot.eval_angle implements the same grammar and operation order, so both give
%   the same double. No eval is used; anything else raises an error.

    if ~(ischar(expr) || isstring(expr))
        error('crest_eval_angle: expression must be a string');
    end
    s = regexprep(char(expr), '\s', '');
    if isempty(s)
        error('crest_eval_angle: empty expression');
    end
    pos = 1;
    v = parse_expr();
    if pos <= numel(s)
        error('crest_eval_angle: unexpected "%s" at position %d in "%s"', s(pos), pos, s);
    end

    function v = parse_expr()
        v = parse_term();
        while pos <= numel(s) && (s(pos) == '+' || s(pos) == '-')
            op = s(pos); pos = pos + 1;
            w = parse_term();
            if op == '+', v = v + w; else, v = v - w; end
        end
    end

    function v = parse_term()
        v = parse_factor();
        while pos <= numel(s) && (s(pos) == '*' || s(pos) == '/')
            op = s(pos); pos = pos + 1;
            w = parse_factor();
            if op == '*', v = v * w; else, v = v / w; end
        end
    end

    function v = parse_factor()
        if pos <= numel(s) && s(pos) == '-'
            pos = pos + 1;
            v = -parse_factor();
        else
            v = parse_primary();
        end
    end

    function v = parse_primary()
        if pos > numel(s)
            error('crest_eval_angle: unexpected end of "%s"', s);
        end
        c = s(pos);
        if c == '('
            pos = pos + 1;
            v = parse_expr();
            if pos > numel(s) || s(pos) ~= ')'
                error('crest_eval_angle: missing ")" in "%s"', s);
            end
            pos = pos + 1;
        elseif pos + 1 <= numel(s) && strcmp(s(pos:pos+1), 'pi')
            v = pi;
            pos = pos + 2;
        elseif (c >= '0' && c <= '9') || c == '.'
            tok = regexp(s(pos:end), '^(\d+(\.\d+)?|\.\d+)', 'match', 'once');
            if isempty(tok)
                error('crest_eval_angle: malformed number at position %d in "%s"', pos, s);
            end
            v = str2double(tok);
            pos = pos + numel(tok);
        else
            error('crest_eval_angle: unexpected "%s" at position %d in "%s"', c, pos, s);
        end
    end
end
