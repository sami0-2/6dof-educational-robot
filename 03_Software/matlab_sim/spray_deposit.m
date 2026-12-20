function S = spray_deposit(t, q, spray)
%SPRAY_DEPOSIT  Paint thickness on the canvas from the airbrush's actual motion.
%
%   S = spray_deposit(t, q, spray)
%
%   t (Nx1 s), q (Nx6 DH joint angles, planned or simulated), spray (Nx1,
%   airbrush on/off). Uses workcell() for the tool, canvas and spray data.
%
%   SPRAY MODEL (the usual first model of an airbrush / spray gun):
%   the nozzle sends paint along the tool axis at a constant flow Q. Where
%   that axis meets the canvas, the paint lands in a round Gaussian spot of
%   width sigma, which grows in proportion to the nozzle distance d:
%       thickness rate (um/s) = Q / (2*pi*sigma^2) * exp(-r^2 / (2*sigma^2))
%   Q is chosen so that the PLANNED path (strokes W.spray.spacing apart at
%   W.spray.speed) gives the target thickness: Q = thickness * speed * spacing.
%   A slower nozzle, a missed stroke or a wobble therefore shows up directly
%   as thick, thin or bare patches.
%
%   S fields: x, y (grid vectors, m), H (thickness, um, rows = y), inCanvas
%   (mask), and the canvas statistics:
%     meanUm, covPct (std/mean, %: unevenness), minPct / maxPct (thinnest and
%     thickest point, % of the target), coveragePct (% of the canvas with at
%     least 90 % of the target thickness), oversprayPct (% of the paint that
%     missed the canvas).
%
%   See also TASK_PAINT, WORKCELL, RUN_TASKS.

W = workcell();  [robot, ~] = robot_dh();
sp = W.spray;  c = W.canvas.center;  sz = W.canvas.size;
h = 0.002;                                       % m, grid resolution
x = (c(1) - sz(1)/2 - 0.12 : h : c(1) + sz(1)/2 + 0.12)';
y = (c(2) - sz(2)/2 - 0.12 : h : c(2) + sz(2)/2 + 0.12)';
H = zeros(numel(y), numel(x));
Q = sp.thickness * sp.speed * sp.spacing;        % um*m^2/s

% Evaluate the nozzle every 5 ms while spraying (1.25 mm of travel, << sigma)
dts = 0.005;
ts = (t(1):dts:t(end))';
on = interp1(t, double(spray(:)), ts, 'previous') > 0.5;
ts = ts(on);
qs = interp1(t, q, ts);
Tn = robot.fkine(qs);
for k = 1:numel(ts)
    T = Tn(k).T * transl(0, 0, W.tool.nozzle);
    p = T(1:3,4);  a = T(1:3,3);                 % nozzle position, spray direction
    if a(3) > -0.1, continue; end                % not pointing at the canvas
    d = (W.canvas.z - p(3)) / a(3);              % distance along the spray axis
    ctr = p + d*a;                               % centre of the spray spot
    sig = sp.sigma * d / sp.standoff;
    ix = abs(x - ctr(1)) < 4*sig;  iy = abs(y - ctr(2)) < 4*sig;
    [X, Y] = meshgrid(x(ix), y(iy));
    H(iy, ix) = H(iy, ix) + Q*dts / (2*pi*sig^2) * exp(-((X - ctr(1)).^2 + (Y - ctr(2)).^2) / (2*sig^2));
end

[X, Y] = meshgrid(x, y);
in = abs(X - c(1)) <= sz(1)/2 & abs(Y - c(2)) <= sz(2)/2;
Hc = H(in);
S.x = x;  S.y = y;  S.H = H;  S.inCanvas = in;
S.meanUm = mean(Hc);
S.covPct = 100 * std(Hc) / mean(Hc);
S.minPct = 100 * min(Hc) / sp.thickness;
S.maxPct = 100 * max(Hc) / sp.thickness;
S.coveragePct = 100 * mean(Hc >= 0.9 * sp.thickness);
sprayed = Q * numel(ts) * dts;                   % um*m^2 of paint sent out
S.oversprayPct = 100 * (1 - sum(Hc) * h^2 / sprayed);
end
