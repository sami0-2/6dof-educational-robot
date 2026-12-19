function T = tr_rot(axis, a)
%TR_ROT  4x4 homogeneous rotation about x, y or z by angle a (RADIANS).
%
%   T = tr_rot('x', pi)      % same as RTB trotx(pi)
%
%   Use this instead of trotx/troty/trotz. On this MATLAB install the
%   Phased Array Toolbox's rotx/roty/rotz (which take DEGREES) shadow the
%   Robotics Toolbox ones, so RTB's trotx(pi) silently rotates by pi degrees.

c = cos(a); s = sin(a);
switch lower(axis)
    case 'x', R = [1 0 0; 0 c -s; 0 s c];
    case 'y', R = [c 0 s; 0 1 0; -s 0 c];
    case 'z', R = [c -s 0; s c 0; 0 0 1];
    otherwise, error('tr_rot: axis must be ''x'', ''y'' or ''z''.');
end
T = [R zeros(3,1); 0 0 0 1];
end
