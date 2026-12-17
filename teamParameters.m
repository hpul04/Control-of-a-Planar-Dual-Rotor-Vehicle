function P = teamParameters(teamNumber)
%TEAMPARAMETERS  Plant and mission constants for the dual-rotor term project.
%   P = teamParameters(X) returns the parameter structure for team X, as
%   defined in Section 2.1 of the project statement. All values are in SI
%   units and angles are in radians. Team 99 is not assigned to any team;
%   use it to check your setup against the values printed in the statement
%   (for example v0 = 8.0972 V).
%
%   KON 314E Control System Design, term project - Fall 2026-2027.
%   Author: Res. Asst. Murat Furkan Mansur

validateattributes(teamNumber, {'numeric'}, {'scalar', 'integer', '>=', 1, '<=', 99});
X  = double(teamNumber);
ab = [37 11; 53 7; 29 19; 43 3];
xi = (mod(ab(:,1) * X + ab(:,2), 101) - 50) / 50;   % 4x1, each in [-1, 1]

P.teamNumber = X;
P.m     = 0.80  * (1 + 0.08 * xi(1));   % kg
P.J     = 0.012 * (1 + 0.08 * xi(2));   % kg m^2
P.l     = 0.20  * (1 + 0.05 * xi(3));   % m
P.tau_m = 0.080 * (1 + 0.12 * xi(4));   % s
P.kv    = 80    * (1 + 0.05 * xi(2));   % rad/(s V)
P.kf    = 1e-5  * (1 + 0.05 * xi(3));   % N s^2/rad^2
P.g     = 9.81;                          % m/s^2
P.Vmax  = 12;                            % V
P.Rv    = 30;                            % V/s (Part E onward)
P.a     = 1.0   * (1 + 0.10 * xi(3));   % m
P.h     = 0.80  * (1 + 0.10 * xi(4));   % m
P.cr    = 8 + 2 * xi(1);                % Part F error-constant factor
P.mL    = 0.25  * P.m;                   % kg (total payload)
P.D     = 1.20;                          % m
P.hc    = 0.60;                          % m

% derived hover quantities
P.omega0 = sqrt(P.m * P.g / (2 * P.kf));
P.v0     = P.omega0 / P.kv;
P.kT     = 2 * P.kf * P.omega0;
P.Ky     = P.kv * P.kT / P.m;
P.Kphi   = P.kv * P.l * P.kT / P.J;

% common constraint indicators
P.phiMax        = 25 * pi / 180;
P.phiRefMax     = 20 * pi / 180;
P.thetaCoordMax = 5 * pi / 180;
P.sepTol        = 0.25;
P.gapMin        = 2 * P.l + 0.2;

% feasibility checks (statement Section 2.1)
v0Loaded = P.v0 * sqrt((P.m + P.mL / 2) / P.m);
assert(P.v0 < P.Vmax && v0Loaded < P.Vmax, 'Hover voltage exceeds Vmax for team %d', X);
end
