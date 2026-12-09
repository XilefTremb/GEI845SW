% main.m -- Generation de marche Darwin (LIPM + cinematique inverse de Kajita)
clc
clear all
close all
addpath(genpath('Fct kajita'));

global uLINK

%========================================================= 1. Robot et posture initiale
ID = SetupDarwinRobot();
M = TotalMass(ID.BODY);

theta = deg2rad(20);   % flexion de hanche (evite la singularite initiale)
ankleH = 0.0335;

% Hauteur du BODY a partir des dimensions du robot
hipOffsetZ = -uLINK(ID.RLEG_J0).b(3);
hipLength = -uLINK(ID.RLEG_J1).b(3);
thighLength = -uLINK(ID.RLEG_J3).b(3);
tibiaLength = -uLINK(ID.RLEG_J4).b(3);
zBody = hipOffsetZ + hipLength + (thighLength + tibiaLength)*cos(theta) + ankleH;

uLINK(ID.BODY).p = [0; 0; zBody];
uLINK(ID.BODY).R = eye(3);

for side = 'RL'
    j = [ID.([side 'LEG_J2']), ID.([side 'LEG_J3']), ID.([side 'LEG_J4'])];
    SetJointAngles(j, [-theta, 2*theta, -theta]);
end

CoM0 = calcCoM();
pR0 = uLINK(ID.RLEG_J5).p;
pL0 = uLINK(ID.LLEG_J5).p;

%========================================================= 2. Parametres
% Marche
stride = 0.020;
nSteps = 10;
stepHeight = 0.020;

% Temps
dt = 0.01;
Tinit = 1.0;   % maintien initial
Tds = 0.4;   % double support
Tss = 0.8;   % simple support
Tend = 1.0;   % maintien final

% LIPM
g = 9.81;
zc = CoM0(3);
Tc = sqrt(zc/g);

% Correction iterative du CoM
lambdaCoM = 0.8;
tolCoM = 1e-5;
tolIK = 1e-5;
maxIterCoM = 30;

% Orientation constante des pieds et du BODY
bodyR = rpy2rot(0,0,0);
footRot = rpy2rot(0,0,0);

% =================================================== 3. Empreintes de pas
init.R = pR0;
init.L = pL0;
% Pieds alternes : R puis L, le dernier pas rejoint le pied d'appui.
cur = init;
steps = struct('side', {}, 'p', {});
for k = 1:nSteps
    if mod(k,2) == 1
      swing = 'R';
      support = 'L';
    else
      swing = 'L';
      support = 'R';
    end

    if k == 1
      stepLength = stride/2;
    elseif k == nSteps
      stepLength = 0;
    else
      stepLength = stride;
    end

    cur.(swing)(1) = cur.(support)(1) + stepLength;
    steps(k).side = swing;
    steps(k).p    = cur.(swing);
end

% ==========================================  4. Trajectoire du ZMP
% ZMP de reference : maintien -> (double appui + simple appui) x nSteps -> maintien.
% state : 0 = double appui, 1 = appui droit, 2 = appui gauche.
Ninit = round(Tinit/dt);
Nds = round(Tds/dt);
Nss = round(Tss/dt);
Nend = round(Tend/dt);

alphaDS = (0:Nds-1)/Nds;
cur = init;
zmpPrev = CoM0(1:2);
zmpRef = repmat(CoM0(1:2), 1, Ninit);
state = zeros(1, Ninit);

for k = 1:nSteps
    swing = steps(k).side;
    if swing == 'R'
      support = 'L';
      supportState = 2;
    else
      support = 'R';
      supportState = 1;
    end
    zmpSupport = cur.(support)(1:2);

    % Double appui : transfert du ZMP
    zmpRef = [zmpRef, zmpPrev + (zmpSupport - zmpPrev)*alphaDS];
    state = [state, zeros(1,Nds)];
    steps(k).tLift = size(zmpRef,2)*dt;

    % Simple appui : ZMP fixe
    zmpRef = [zmpRef, repmat(zmpSupport, 1, Nss)];
    state = [state, supportState*ones(1,Nss)];
    steps(k).tLand = size(zmpRef,2)*dt;

    cur.(swing) = steps(k).p;
    zmpPrev = zmpSupport;
end

% Dernier double appui puis maintien final (milieu des deux pieds)
zmpEnd = (cur.R(1:2) + cur.L(1:2))/2;
zmpRef = [zmpRef, zmpPrev + (zmpEnd - zmpPrev)*alphaDS, repmat(zmpEnd,1,Nend+1)];
state = [state, zeros(1,Nds), zeros(1,Nend+1)];

N = size(zmpRef,2);
tt = (0:N-1)*dt;
Ttot = tt(end);

%========================================================= 5. Trajectoire du CoM (LIPM)
beta = dt^2/Tc^2;
e = ones(N,1);
A = spdiags([-e, (2+beta)*e, -e], -1:1, N, N);
A(1,:) = 0;  A(1,1) = 1;
A(N,:) = 0;  A(N,N) = 1;
B = beta*zmpRef';           % N x 2 (colonnes : x, y)
B(1,:) = CoM0(1:2)';
B(N,:) = zmpEnd';
XY = A \ B;                 % resout x et y simultanement

comRef = [XY'; zc*ones(1,N)];
comVel = gradient(comRef, dt);
comAcc = zeros(3,N);
comAcc(1:2,:) = (comRef(1:2,:) - zmpRef)/Tc^2;

%========================================================= 6. Trajectoire initiale du BODY
body0 = uLINK(ID.BODY).p;
bodyOffset = body0 - CoM0;
bodyEstimate = comRef + bodyOffset;
%========================================================= 7. Trajectoires des pieds
% Interpolation cubique en XY, polynome de degre 4 en Z pour le pied oscillant.
foot.R = repmat(init.R, 1, N);
foot.L = repmat(init.L, 1, N);
cur = init;

for k = 1:nSteps
    swing = steps(k).side;
    pStart = cur.(swing);
    pEnd = steps(k).p;

    iLift = round(steps(k).tLift/dt) + 1;
    iLand = round(steps(k).tLand/dt) + 1;

    s = (0:iLand-iLift)/(iLand-iLift);
    f = 3*s.^2 - 2*s.^3;
    h = 16*s.^2.*(1-s).^2;

    pSwing = pStart + (pEnd - pStart)*f;
    pSwing(3,:) = pSwing(3,:) + stepHeight*h;

    foot.(swing)(:,iLift:iLand) = pSwing;
    foot.(swing)(:,iLand:end) = repmat(pEnd, 1, N-iLand+1);

    cur.(swing) = pEnd;
end

footRRef = foot.R;
footLRef = foot.L;

%===================================================== 8. Cinematique inverse + correction du CoM
uLINK_initial = uLINK;
idxR = FindRoute(ID.RLEG_J5);
idxL = FindRoute(ID.LLEG_J5);

bodyRef = zeros(3,N);
comActual = zeros(3,N);
qR = zeros(numel(idxR),N);
qL = zeros(numel(idxL),N);
ikErrR = zeros(1,N);
ikErrL = zeros(1,N);
iterCoM = zeros(1,N);
convergedCoM = false(1,N);
for k = 1:N
    % Estimation initiale : reutilise la correction du pas precedent
    bodyPos = bodyEstimate(:,k);
    if k > 1
        bodyPos = bodyPos + (bodyRef(:,k-1) - bodyEstimate(:,k-1));
    end

    TargetR = struct('p', footRRef(:,k), 'R', footRot);
    TargetL = struct('p', footLRef(:,k), 'R', footRot);

    for i = 1:maxIterCoM
        uLINK(ID.BODY).p = bodyPos;
        uLINK(ID.BODY).R = bodyR;

        errR = InverseKinematics(ID.RLEG_J5, TargetR);
        errL = InverseKinematics(ID.LLEG_J5, TargetL);

        CoM = calcCoM();
        eCoM = comRef(:,k) - CoM;

        if norm(eCoM) < tolCoM && errR < tolIK && errL < tolIK
            convergedCoM(k) = true;
            break;
        end

        bodyPos = bodyPos + lambdaCoM*eCoM;
    end

    if ~convergedCoM(k)
        error('Correction non convergente a t = %.3f s', tt(k));
    end

    bodyRef(:,k) = uLINK(ID.BODY).p;
    comActual(:,k) = CoM;
    qR(:,k) = [uLINK(idxR).q]';
    qL(:,k) = [uLINK(idxL).q]';
    ikErrR(k) = errR;
    ikErrL(k) = errL;
    iterCoM(k) = i;
end

comError = comRef - comActual;
%=================================================== 9. Derivees temporelles
dqR  = gradient(qR,  dt);
dqL  = gradient(qL,  dt);
ddqR = gradient(dqR, dt);
ddqL = gradient(dqL, dt);
bodyVel = gradient(bodyRef, dt);
bodyAcc = gradient(bodyVel, dt);

%======================================================= 10. Exportation
% Conversion des conventions Kajita -> URDF
sR = [-1 -1 +1 +1 -1 +1]';
sL = [-1 -1 -1 -1 +1 +1]';
qR_urdf = sR .* qR;
qL_urdf = sL .* qL;

exportData = [tt; qR_urdf; qL_urdf]';
fileName = 'dynamic_test.txt';

% Format : N, dt, puis [temps, 12 angles] par ligne (separes par tabulation)
fid = fopen(fileName, 'w');
fprintf(fid, '%d\n%.10e\n', N, dt);
fprintf(fid, [repmat('%.10e\t',1,12), '%.10e\n'], exportData');
fclose(fid);

fprintf('Fichier genere : %s\n', fileName);
fprintf('Nombre echantillons : %d\n', N);
fprintf('Duree de la marche : %.2f s\n', Ttot);

%========================================================= 12. Sauvegarde pour le post-traitement
save('walk_results.mat', ...
    'ID', 'M', 'uLINK_initial', ...
    'theta', 'ankleH', ...
    'CoM0', 'pR0', 'pL0', ...
    'stride', 'nSteps', 'init', 'steps', ...
    'dt', 'Tinit', 'Tds', 'Tss', 'Tend', ...
    'N', 'tt', 'Ttot', 'state', ...
    'g', 'zc', 'Tc', 'zmpRef', ...
    'comRef', 'comVel', 'comAcc', ...
    'body0', 'bodyOffset', 'bodyEstimate', ...
    'bodyRef', 'bodyR', 'bodyVel', 'bodyAcc', ...
    'stepHeight', 'footRRef', 'footLRef', ...
    'footRot', ...
    'idxR', 'idxL', ...
    'qR', 'qL', 'dqR', 'dqL', ...
    'ddqR', 'ddqL', ...
    'comActual', 'comError', ...
    'ikErrR', 'ikErrL', ...
    'lambdaCoM', 'tolCoM', 'tolIK', ...
    'maxIterCoM', 'iterCoM', 'convergedCoM', ...
    'sR', 'sL', 'qR_urdf', 'qL_urdf', ...
    'exportData', 'fileName');

disp('Resultats sauvegardes dans walk_results.mat');
