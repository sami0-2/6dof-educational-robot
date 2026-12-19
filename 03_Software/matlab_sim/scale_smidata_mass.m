function k = scale_smidata_mass(target)
%SCALE_SMIDATA_MASS  Scale the CAD mass properties in Assem1_DataFile.m to a total arm mass.
%
%   k = scale_smidata_mass()          % target = cfg.massRef from robot_dh
%   k = scale_smidata_mass(target)    % target total mass (all parts, base included), kg
%
%   SolidWorks has no materials assigned, so smimport computes every part at
%   1000 kg/m^3 (7.95 kg in total). This multiplies the mass, MoI and PoI of
%   every part by one factor k and leaves the CoM alone. That is exactly what
%   giving the whole arm one density, k*1000 kg/m^3, would do. The target is
%   the weight of the reference robot, NEURA MAiRA (48-53 kg with its base).
%
%   Only numbers change in the file, never its structure. Idempotent: at the
%   target, k = 1 and the file is left untouched. Re-run it after every
%   re-export from SolidWorks (until real materials are assigned there), then
%   run verify_dh and verify_dynamics.
%
%   See also ROBOT_DH, ROBOT_DYN, VERIFY_DYNAMICS.

if nargin < 1
    [~, cfg] = robot_dh();
    target = cfg.massRef;
end
file = 'Assem1_DataFile.m';
txt = fileread(file);

massPat = '(smiData\.Solid\(\d+\)\.mass = )([-+\d.eE]+)';
inerPat = '(smiData\.Solid\(\d+\)\.(?:MoI|PoI) = \[)([^\]]*)';

tok = regexp(txt, massPat, 'tokens');
total = sum(cellfun(@(t) str2double(t{2}), tok));
k = target / total;
if abs(k - 1) < 1e-9
    fprintf('%s already at %.3f kg, nothing to do.\n', file, total);
    k = 1;
    return
end

txt = scale_matches(txt, massPat, k);
txt = scale_matches(txt, inerPat, k);
fid = fopen(file, 'w');
fwrite(fid, txt);
fclose(fid);
fprintf('%s: total mass %.3f -> %.3f kg (factor %.4f, equivalent density %.0f kg/m^3).\n', ...
        file, total, target, k, 1000 * k);
end

function txt = scale_matches(txt, pat, k)
% Multiply the numbers in token 2 of every match by k; everything else is kept.
[tok, rest] = regexp(txt, pat, 'tokens', 'split');
out = rest(1);
for i = 1:numel(tok)
    v = sscanf(tok{i}{2}, '%f')';
    if all(v == 0)
        s = tok{i}{2};                                   % keep "0.0" placeholders as written
    else
        s = strjoin(arrayfun(@(x) num2str(x * k, 17), v, 'UniformOutput', false), ' ');
    end
    out = [out, tok{i}(1), {s}, rest(i+1)];              %#ok<AGROW>
end
txt = [out{:}];
end
