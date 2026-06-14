function flight_modes()
% FLIGHT_MODES  Linearised aircraft dynamics and natural-mode analysis.
%
%   Personal project (Ali Murtaza). Builds the decoupled longitudinal and
%   lateral-directional linear state-space models of a representative
%   general-aviation aircraft (Navion-class derivatives from standard
%   flight-dynamics texts, cruise condition, U0 = 176 ft/s) and extracts
%   the natural modes: short-period and phugoid (longitudinal); Dutch
%   roll, roll subsidence and spiral (lateral-directional).
%
%   The eigenvalues, damping ratios, natural frequencies and periods are
%   computed live from the matrices, and each mode is excited by an
%   initial-condition response so its character is visible in the time
%   domain. An s-plane map summarises all modes.
%
%   Uses Control System Toolbox (ss, eig, initial).

clc; close all;
here = fileparts(mfilename('fullpath'));
outdir = fullfile(here, '..', 'assets');
if ~exist(outdir,'dir'); mkdir(outdir); end
U0 = 176; g = 32.2;

%% ----------------------------------- Longitudinal model  [u w q theta]
Alon = [ -0.045    0.036     0      -g;
         -0.369   -2.020   U0       0;
          0.0019  -0.0396  -2.948   0;
          0        0        1.0     0 ];
sysLon = ss(Alon, zeros(4,1), eye(4), 0);

%% --------------------------------- Lateral-directional  [beta p r phi]
Alat = [ -0.254    0       -1.0     g/U0;
        -16.02    -8.40     2.19    0;
          4.49    -0.350   -0.760   0;
          0         1.0     0       0 ];
sysLat = ss(Alat, zeros(4,1), eye(4), 0);

%% ------------------------------------------------- Mode classification
fprintf('\n=== Aircraft Natural Modes (Navion-class, U0 = %d ft/s) ===\n', U0);
Llon = classify_long(eig(Alon));
Llat = classify_lat(eig(Alat));
print_modes('LONGITUDINAL', Llon);
print_modes('LATERAL-DIRECTIONAL', Llat);

%% --------------------------------------------------- s-plane mode map
f1 = figure('Color','w','Position',[80 80 820 620]); hold on; grid on; box on;
plot_modes(eig(Alon), [0.85 0.10 0.10], 'o');
plot_modes(eig(Alat), [0.10 0.45 0.85], 's');
xline(0,'k-'); yline(0,'k:');
xlabel('Real axis  \sigma  [1/s]'); ylabel('Imag axis  \omega  [rad/s]');
title('Natural Modes - s-plane','FontWeight','bold');
text(Llon.sp.re, Llon.sp.im+0.15,'short-period','Color',[.85 .1 .1]);
text(Llon.ph.re, Llon.ph.im+0.15,'phugoid','Color',[.85 .1 .1]);
text(Llat.dr.re, Llat.dr.im+0.15,'Dutch roll','Color',[.1 .45 .85]);
text(Llat.roll.re,0.15,'roll','Color',[.1 .45 .85]);
text(Llat.spiral.re,-0.25,'spiral','Color',[.1 .45 .85]);
legend('longitudinal','lateral-directional','Location','southwest');
exportgraphics(f1, fullfile(outdir,'01_splane_modes.png'),'Resolution',200);

%% ---------------------------------------------- Longitudinal responses
t1 = 0:0.01:10;    y_sp = initial(sysLon,[0;10;0;0],t1);   % short period (w pert.)
t2 = 0:0.05:120;   y_ph = initial(sysLon,[20;0;0;0],t2);   % phugoid (speed pert.)
f2 = figure('Color','w','Position',[80 80 920 640]);
subplot(2,1,1); hold on; grid on; box on;
plot(t1, rad2deg(y_sp(:,2)/U0),'Color',[.85 .1 .1],'LineWidth',1.8);
plot(t1, rad2deg(y_sp(:,3)),'Color',[.1 .45 .85],'LineWidth',1.6);
ylabel('amplitude'); xlim([0 8]);
title(sprintf('Short-period mode  (\\omega_n = %.2f rad/s, \\zeta = %.2f, T = %.2f s)', ...
      Llon.sp.wn, Llon.sp.zeta, Llon.sp.T),'FontWeight','bold');
legend('\alpha [deg]','q [deg/s]','Location','northeast');
subplot(2,1,2); hold on; grid on; box on;
plot(t2, y_ph(:,1),'Color',[.85 .1 .1],'LineWidth',1.8);
plot(t2, rad2deg(y_ph(:,4)),'Color',[.1 .45 .85],'LineWidth',1.6);
xlabel('time [s]'); ylabel('amplitude');
title(sprintf('Phugoid mode  (\\omega_n = %.3f rad/s, \\zeta = %.3f, T = %.1f s)', ...
      Llon.ph.wn, Llon.ph.zeta, Llon.ph.T),'FontWeight','bold');
legend('u [ft/s]','\theta [deg]','Location','northeast');
exportgraphics(f2, fullfile(outdir,'02_longitudinal_modes.png'),'Resolution',200);

%% ---------------------------------------------- Lateral responses
td = 0:0.02:14;  y_dr  = initial(sysLat,[deg2rad(5);0;0;0],td);
tr = 0:0.01:4;   y_rl  = initial(sysLat,[0;deg2rad(20);0;0],tr);
ts = 0:0.1:120;  y_sp2 = initial(sysLat,[0;0;0;deg2rad(10)],ts);
f3 = figure('Color','w','Position',[80 80 920 760]);
subplot(3,1,1); hold on; grid on; box on;
plot(td, rad2deg(y_dr(:,1)),'Color',[.85 .1 .1],'LineWidth',1.8);
plot(td, rad2deg(y_dr(:,3)),'Color',[.1 .45 .85],'LineWidth',1.6);
ylabel('amplitude');
title(sprintf('Dutch-roll mode  (\\omega_n = %.2f rad/s, \\zeta = %.2f, T = %.2f s)', ...
      Llat.dr.wn, Llat.dr.zeta, Llat.dr.T),'FontWeight','bold');
legend('\beta [deg]','r [deg/s]','Location','northeast');
subplot(3,1,2); hold on; grid on; box on;
plot(tr, rad2deg(y_rl(:,2)),'Color',[.1 .65 .30],'LineWidth',1.8);
ylabel('p [deg/s]');
title(sprintf('Roll-subsidence mode  (\\tau = %.2f s, time-to-half = %.2f s)', ...
      -1/Llat.roll.re, Llat.roll.thalf),'FontWeight','bold');
subplot(3,1,3); hold on; grid on; box on;
plot(ts, rad2deg(y_sp2(:,4)),'Color',[.55 .25 .65],'LineWidth',1.8);
xlabel('time [s]'); ylabel('\phi [deg]');
title(sprintf('Spiral mode  (root = %.4f /s, %s)', Llat.spiral.re, Llat.spiral.note),'FontWeight','bold');
exportgraphics(f3, fullfile(outdir,'03_lateral_modes.png'),'Resolution',200);

save(fullfile(outdir,'flight_modes_results.mat'),'Alon','Alat','Llon','Llat');
fprintf('\nFigures and results written to %s\n', outdir);
end

% --------------------------------------------------------------- locals
function L = classify_long(E)
c = E(imag(E)>1e-6);                         % one rep. per complex pair
[~,o] = sort(abs(c),'descend');  c = c(o);
L.sp = modestruct(c(1));                     % higher wn  = short period
L.ph = modestruct(c(2));                     % lower  wn  = phugoid
end

function L = classify_lat(E)
c = E(imag(E)>1e-6); L.dr = modestruct(c(1));    % Dutch roll (complex)
r = sort(E(abs(imag(E))<=1e-6),'ascend');        % real poles
L.roll   = modestruct(r(1));                      % most negative = roll
L.spiral = modestruct(r(end));                    % near zero     = spiral
if real(r(end))>0; L.spiral.note='unstable (divergent)';
else;              L.spiral.note='stable (convergent)'; end
end

function m = modestruct(lambda)
m.re = real(lambda); m.im = abs(imag(lambda));
m.wn = abs(lambda);
if m.wn>0; m.zeta = -real(lambda)/m.wn; else; m.zeta = NaN; end
if m.im>1e-6; m.T = 2*pi/m.im; else; m.T = NaN; end
m.thalf = log(2)/abs(real(lambda));
end

function print_modes(name, L)
fprintf('\n  %s\n', name);
f = fieldnames(L);
names = struct('sp','short-period','ph','phugoid','dr','Dutch roll', ...
               'roll','roll subsid.','spiral','spiral');
for i=1:numel(f)
    if ~isstruct(L.(f{i})); continue; end
    m = L.(f{i});
    if ~isnan(m.T)
        fprintf('    %-13s wn=%6.3f rad/s  zeta=%6.3f  T=%7.2f s\n', ...
                names.(f{i}), m.wn, m.zeta, m.T);
    else
        fprintf('    %-13s root=%7.4f /s   time-to-half=%6.2f s\n', ...
                names.(f{i}), m.re, m.thalf);
    end
end
end

function plot_modes(E, col, mk)
plot(real(E), imag(E), mk, 'MarkerFaceColor',col, 'MarkerEdgeColor','k', ...
     'MarkerSize',9, 'LineWidth',0.8);
end
