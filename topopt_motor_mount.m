%% =======================================================================
%  Topology Optimization of a Lightweight EV Motor Mount Bracket (MATLAB)
%  =======================================================================
%  Method   : SIMP (Solid Isotropic Material w/ Penalization)
%  Element  : Plane-stress bilinear quad (Q4)
%  Update   : Optimality Criteria (OC) with density filtering
%  Material : Aluminum 6061-T6
%
%  This script mirrors the Python implementation (topopt_motor_mount.py)
%  so results can be cross-checked between the two environments.
%
%  Requires: base MATLAB only (no toolboxes required).
% =========================================================================
clear; clc; close all;

%% ---------------------------------------------------------------------
%  1. GEOMETRY / MATERIAL / LOADS
%  ---------------------------------------------------------------------
Lx = 0.150;         % domain length, m  (150 mm)
Ly = 0.090;         % domain height, m  (90 mm)
t  = 0.007;         % thickness, m      (7 mm)

E0    = 68.9e9;      % Young's modulus, Pa (Al 6061-T6)
Emin  = 1e-9*E0;      % void stiffness
nu    = 0.33;
rho_mat     = 2700;    % kg/m^3
sigma_yield = 276e6;   % Pa

% --- Representative design loads ---
motor_mass      = 35.0;      % kg
g               = 9.81;
dynamic_factor  = 4.0;       % g's, vibration/shock design factor
F_total_vert    = motor_mass * g * dynamic_factor;
F_vert_each     = F_total_vert / 2;         % N, per bolt

T_motor         = 150.0;                    % Nm, peak motor reaction torque
F_torque_couple = T_motor / Ly;             % N, couple force

fprintf('Vertical load per bolt : %.1f N\n', F_vert_each);
fprintf('Torque reaction couple : %.1f N\n', F_torque_couple);

%% ---------------------------------------------------------------------
%  2. MESH / SIMP PARAMETERS
%  ---------------------------------------------------------------------
nelx = 150; nely = 90;
ex = Lx/nelx; ey = Ly/nely;

volfrac = 0.72;      % target volume fraction -> ~28% weight reduction
penal   = 3.0;
rmin    = 4.5;        % filter radius, elements
move    = 0.2;
maxit   = 100;
tolx    = 0.01;

%% ---------------------------------------------------------------------
%  3. ELEMENT STIFFNESS MATRIX (plane stress Q4, unit E)
%  ---------------------------------------------------------------------
k = [1/2-nu/6, 1/8+nu/8, -1/4-nu/12, -1/8+3*nu/8, ...
     -1/4+nu/12, -1/8-nu/8, nu/6, 1/8-3*nu/8];
KE = 1*t/(1-nu^2) * ...
    [k(1) k(2) k(3) k(4) k(5) k(6) k(7) k(8);
     k(2) k(1) k(8) k(7) k(6) k(5) k(4) k(3);
     k(3) k(8) k(1) k(6) k(7) k(4) k(5) k(2);
     k(4) k(7) k(6) k(1) k(8) k(3) k(2) k(5);
     k(5) k(6) k(7) k(8) k(1) k(2) k(3) k(4);
     k(6) k(5) k(4) k(3) k(2) k(1) k(8) k(7);
     k(7) k(4) k(5) k(2) k(3) k(8) k(1) k(6);
     k(8) k(3) k(2) k(5) k(4) k(7) k(6) k(1)];

nodenrs = reshape(0:(nelx+1)*(nely+1)-1, nely+1, nelx+1)';   % (nelx+1)x(nely+1), i-major
edofVec = reshape(2*nodenrs(1:end-1,1:end-1)+2, nelx*nely, 1);
edofMat = repmat(edofVec,1,8) + repmat([0 1 2*nely+2 2*nely+3 2*nely 2*nely+1 -2 -1], nelx*nely, 1);
iK = reshape(kron(edofMat,ones(8,1))',64*nelx*nely,1);
jK = reshape(kron(edofMat,ones(1,8))',64*nelx*nely,1);
ndof = 2*(nelx+1)*(nely+1);

%% ---------------------------------------------------------------------
%  4. BOUNDARY CONDITIONS (motor mount specific)
%  ---------------------------------------------------------------------
% Fixed left edge = bracket bolted flange onto the chassis
leftNodes = nodenrs(1,:);
fixeddofs = unique([2*leftNodes, 2*leftNodes+1]);
alldofs   = 0:ndof-1;
freedofs  = setdiff(alldofs, fixeddofs);

% Loads: motor bolted at right edge, near top (15%) & bottom (85%)
F = zeros(ndof,1);
j_top = round(0.15*nely)+1;
j_bot = round(0.85*nely)+1;
patchN = 3;   % +/- nodes around bolt centerline sharing the load

j_top_idx = max(1,j_top-patchN):min(nely+1,j_top+patchN);
j_bot_idx = max(1,j_bot-patchN):min(nely+1,j_bot+patchN);
topNodes  = unique(nodenrs(end, j_top_idx));
botNodes  = unique(nodenrs(end, j_bot_idx));

for n = topNodes
    F(2*n+2) = F(2*n+2) - F_vert_each/numel(topNodes);        % -y
    F(2*n+1) = F(2*n+1) - F_torque_couple/numel(topNodes);    % -x
end
for n = botNodes
    F(2*n+2) = F(2*n+2) - F_vert_each/numel(botNodes);        % -y
    F(2*n+1) = F(2*n+1) + F_torque_couple/numel(botNodes);    % +x
end

% Passive solid bosses around the 4 bolt holes (non-designable)
[I,J] = meshgrid(1:nelx, 1:nely);
xc = (I-0.5)*ex; yc = (J-0.5)*ey;
passive = false(nely,nelx);
bossR = 0.012;
bossCenters = [0 0.15*Ly; 0 0.85*Ly; Lx 0.15*Ly; Lx 0.85*Ly];
for b = 1:size(bossCenters,1)
    passive = passive | ((xc-bossCenters(b,1)).^2 + (yc-bossCenters(b,2)).^2 <= bossR^2);
end
passive_flat = reshape(passive', nelx*nely, 1);   % matches column-major elem order below

%% ---------------------------------------------------------------------
%  5. DENSITY FILTER
%  ---------------------------------------------------------------------
iH = ones(nelx*nely*(2*(ceil(rmin)-1)+1)^2,1);
jH = ones(size(iH));
sH = zeros(size(iH));
k_ = 0;
for i1 = 1:nelx
    for j1 = 1:nely
        e1 = (i1-1)*nely+j1;
        for i2 = max(i1-(ceil(rmin)-1),1):min(i1+(ceil(rmin)-1),nelx)
            for j2 = max(j1-(ceil(rmin)-1),1):min(j1+(ceil(rmin)-1),nely)
                e2 = (i2-1)*nely+j2;
                k_ = k_+1;
                iH(k_) = e1; jH(k_) = e2;
                sH(k_) = max(0, rmin - sqrt((i1-i2)^2+(j1-j2)^2));
            end
        end
    end
end
H = sparse(iH,jH,sH);
Hs = sum(H,2);

%% ---------------------------------------------------------------------
%  6. OPTIMIZATION LOOP (OC)
%  ---------------------------------------------------------------------
x = repmat(volfrac, nely, nelx);
x = reshape(x', nelx*nely, 1);
x(passive_flat) = 1;
xPhys = x;
loop = 0; change = 1;
histC = []; histV = []; histCh = [];

while change > tolx && loop < maxit
    loop = loop + 1;
    sK = reshape(KE(:)*(Emin+xPhys'.^penal*(E0-Emin)), 64*nelx*nely, 1);
    K = sparse(iK+1, jK+1, sK); K = (K+K')/2;
    U = zeros(ndof,1);
    U(freedofs+1) = K(freedofs+1,freedofs+1) \ F(freedofs+1);

    ce = sum((U(edofMat+1)*KE).*U(edofMat+1), 2);
    c  = sum((Emin+xPhys.^penal*(E0-Emin)).*ce);
    dc = -penal*(E0-Emin)*xPhys.^(penal-1).*ce;
    dv = ones(nelx*nely,1);

    dc = H*(x.*dc)./Hs./max(1e-3,x);
    dv = H*dv./Hs;

    l1 = 0; l2 = 1e9; move_ = move;
    while (l2-l1)/(l1+l2) > 1e-3
        lmid = 0.5*(l1+l2);
        xnew = max(0, max(x-move_, min(1, min(x+move_, x.*sqrt(-dc./dv/lmid)))));
        xnew(passive_flat) = 1;
        xPhys_try = H*xnew./Hs;
        if sum(xPhys_try) > volfrac*nelx*nely
            l1 = lmid;
        else
            l2 = lmid;
        end
    end
    xPhys = H*xnew./Hs;
    change = max(abs(xnew-x));
    x = xnew;

    histC(end+1) = c; histV(end+1) = mean(xPhys); histCh(end+1) = change; %#ok<SAGROW>
    fprintf('it:%3d  obj:%10.4e  vol:%6.3f  ch:%6.4f\n', loop, c, mean(xPhys), change);
end

%% ---------------------------------------------------------------------
%  7. RESULTS: mass reduction, plots
%  ---------------------------------------------------------------------
elem_area = ex*ey;
baseline_mass  = nelx*nely*elem_area*t*rho_mat;
optimized_mass = sum(xPhys)*elem_area*t*rho_mat;
weight_reduction_pct = (1 - optimized_mass/baseline_mass)*100;

fprintf('\nBaseline mass   : %.1f g\n', baseline_mass*1000);
fprintf('Optimized mass  : %.1f g\n', optimized_mass*1000);
fprintf('Weight reduction: %.1f %%\n', weight_reduction_pct);

densGrid = reshape(xPhys, nely, nelx);   % careful: matches (i-1)*nely+j ordering
figure('Position',[100 100 800 500]);
colormap(flipud(gray));
imagesc(1-densGrid); axis equal tight;
title(sprintf('Topology-Optimized Motor Mount (%.1f%% weight reduction)', weight_reduction_pct));
xlabel('elements (x)'); ylabel('elements (y)');
colorbar;
saveas(gcf, 'matlab_topology_result.png');

figure('Position',[950 100 700 450]);
yyaxis left; plot(histC, 'LineWidth', 2); ylabel('Compliance');
yyaxis right; plot(histV, '--', 'LineWidth', 2); ylabel('Volume fraction');
xlabel('Iteration'); title('Convergence History'); grid on;
saveas(gcf, 'matlab_convergence.png');

% Save results table
T = table((1:loop)', histC', histV', histCh', ...
    'VariableNames', {'Iteration','Compliance','VolumeFraction','MaxChange'});
writetable(T, 'matlab_optimization_history.csv');

fprintf('\nDone. Figures and CSV written to current folder.\n');
