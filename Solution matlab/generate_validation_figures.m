%% GEI845 - Validation et visualisation de la marche Darwin-OP
% Executer apres avoir genere walk_results.mat avec main.m.
clearvars; close all; clc;
root = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(root,'Fct kajita')));
load(fullfile(root,'walk_results.mat'));
global uLINK
uLINK = uLINK_initial;

%% Options
saveFigures = false;
showAnimation = true;
frameSkip = 5;
outDir = fullfile(root,'figures_validation');
if saveFigures && ~exist(outDir,'dir'), mkdir(outDir); end
R = [0.78 0.20 0.18]; L = [0.12 0.36 0.72];
G = [0.10 0.55 0.32]; K = [0.18 0.18 0.18];
% Dimensions APPROXIMATIVES utilisees dans les validations initiales.
footL = 0.104; footW = 0.066;
velLimit = 5.6548668; % limite declaree dans l'URDF etudie
jointNames = {'J0 - Lacet hanche','J1 - Roulis hanche', ...
    'J2 - Tangage hanche','J3 - Genou','J4 - Tangage cheville','J5 - Roulis cheville'};
coord = {'X','Y','Z'};
assert(N == numel(tt) && isequal(size(qR),[6 N]) && isequal(size(qL),[6 N]));
assert(all(convergedCoM) && all(isfinite([qR(:);qL(:)])));

%% Reconstitution de la marche sans correction du CoM (validation seulement)
% Les anciennes trajectoires non corrigees ne sont plus dans main.m.
% Reprendre exactement la methode de l'etape 7B, sans modifier les resultats.
comBefore = zeros(3,N); ikBefore = zeros(2,N);
uLINK = uLINK_initial;
for k = 1:N
    uLINK(ID.BODY).p = bodyEstimate(:,k);
    uLINK(ID.BODY).R = bodyR;
    TR = struct('p',footRRef(:,k),'R',footRRot);
    TL = struct('p',footLRef(:,k),'R',footLRot);
    ikBefore(1,k) = InverseKinematics(ID.RLEG_J5,TR);
    ikBefore(2,k) = InverseKinematics(ID.LLEG_J5,TL);
    ForwardKinematics(ID.BODY);
    comBefore(:,k) = calcCoM();
end
uLINK = uLINK_initial;
errBefore = comRef-comBefore;
if any(~isfinite(ikBefore(:))) || any(ikBefore(:)>tolIK)
    warning('Certaines poses sans correction ne convergent pas; comparaison a interpreter avec prudence.');
end

%% 01 - Posture initiale : jambes tendues et half-sitting
f = newFig('01 - Postures initiales');
for i=1:2
    subplot(1,2,i); uLINK=uLINK_initial;
    if i==1
        for j=[idxR(:);idxL(:)]', uLINK(j).q=0; end
        uLINK(ID.BODY).p(3)=ankleH-uLINK(ID.RLEG_J0).b(3)-uLINK(ID.RLEG_J1).b(3)-uLINK(ID.RLEG_J3).b(3)-uLINK(ID.RLEG_J4).b(3);
    end
    ForwardKinematics(ID.BODY); c=calcCoM();
    DrawAllJoints(ID.BODY); hold on; alpha(0.3);
    plot3(c(1),c(2),c(3),'o','Color',R,'MarkerFaceColor',R,'MarkerSize',7);
    poseAxes();
    if i==1, title('Jambes tendues'); else, title('Posture half-sitting'); end
end
uLINK=uLINK_initial;
finishFig(f,outDir,'01_postures_initiales',saveFigures);

%% 02 - Empreintes
f=newFig('02 - Empreintes'); hold on;
drawFoot(init.R,footL,footW,[.5 .5 .5]); drawFoot(init.L,footL,footW,[.5 .5 .5]);
for k=1:nSteps
    p=steps(k).p; col=R; if steps(k).side=='L', col=L; end
    drawFoot(p,footL,footW,col); plot(p(1),p(2),'.','Color',col,'MarkerSize',14);
    text(p(1),p(2),sprintf('%d',k),'VerticalAlignment','bottom','HorizontalAlignment','center');
end
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); title('Empreintes successives (semelles approximatives)');
finishFig(f,outDir,'02_empreintes',saveFigures);

%% 03 - ZMP spatial et CoM de reference
f=newFig('03 - ZMP spatial'); hold on;
drawFoot(init.R,footL,footW,[.5 .5 .5]); drawFoot(init.L,footL,footW,[.5 .5 .5]);
for k=1:nSteps
    col=R; if steps(k).side=='L', col=L; end
    drawFoot(steps(k).p,footL,footW,col);
end
h1=plot(zmpRef(1,:),zmpRef(2,:),'Color',K,'LineWidth',1.6);
h2=plot(comRef(1,:),comRef(2,:),'Color',G,'LineWidth',1.6);
h3=plot(CoM0(1),CoM0(2),'x','Color',G,'MarkerSize',10,'LineWidth',2);
legend([h1 h2 h3],{'ZMP de reference','CoM de reference','CoM initial'},'Location','best');
axis equal; grid on; xlabel('X [m]'); ylabel('Y [m]'); title('Planification dans le plan horizontal');
finishFig(f,outDir,'03_zmp_spatial',saveFigures);

%% 04 - ZMP temporel et phases d'appui
f=newFig('04 - ZMP et appuis');
for j=1:2
    subplot(3,1,j); plot(tt,zmpRef(j,:),'Color',K); grid on; ylabel([coord{j} ' [m]']); xlim([0 Ttot]);
end
subplot(3,1,3); stairs(tt,state,'Color',K); yticks([0 1 2]); yticklabels({'Double','Droit','Gauche'}); ylim([-.3 2.3]); grid on; xlabel('Temps [s]'); xlim([0 Ttot]);
sgtitle('ZMP de reference et phases d''appui'); finishFig(f,outDir,'04_zmp_appuis',saveFigures);

%% 05 - LIPM : position du CoM
f=newFig('05 - LIPM');
for j=1:3
    subplot(3,1,j); hold on;
    if j<3, plot(tt,zmpRef(j,:),'--','Color',K); end
    plot(tt,comRef(j,:),'Color',L); grid on; ylabel([coord{j} ' [m]']); xlim([0 Ttot]);
    if j<3, legend('ZMP','CoM','Location','best'); end
end
xlabel('Temps [s]'); sgtitle('Trajectoire du CoM obtenue par le LIPM'); finishFig(f,outDir,'05_lipm_com',saveFigures);

%% 06 - Vitesses et accelerations du CoM
f=newFig('06 - Derivees du CoM');
subplot(2,1,1); plot(tt,comVel(1:2,:)'); grid on; ylabel('Vitesse [m/s]'); legend('X','Y'); xlim([0 Ttot]);
subplot(2,1,2); plot(tt,comAcc(1:2,:)'); grid on; ylabel('Acceleration [m/s^2]'); xlabel('Temps [s]'); legend('X','Y'); xlim([0 Ttot]);
sgtitle('Derivees du CoM de reference'); finishFig(f,outDir,'06_com_derivees',saveFigures);

%% 07 - Premiere estimation du BODY
f=newFig('07 - Estimation BODY');
plotCompare(tt,comRef,bodyEstimate,coord,{'CoM','BODY estime'},L,R);
sgtitle('Estimation du BODY par decalage constant'); finishFig(f,outDir,'07_body_estime',saveFigures);

%% 08 - Polynomes de deplacement des pieds
f=newFig('08 - Interpolations'); s=linspace(0,1,201);
subplot(2,1,1); plot(s,3*s.^2-2*s.^3,'Color',L); hold on; plot(s,s,'--','Color',K); grid on; ylabel('Progression normalisee'); legend('Cubique','Lineaire','Location','best');
subplot(2,1,2); plot(s,1000*stepHeight*16*s.^2.*(1-s).^2,'Color',G); grid on; xlabel('Temps normalise'); ylabel('Levee [mm]'); yline(30,'k--','Limite');
sgtitle('Interpolation cubique XY et quartique Z'); finishFig(f,outDir,'08_interpolations',saveFigures);

%% 09 - Trajectoires des pieds
f=newFig('09 - Pieds');
for j=1:3
    subplot(3,1,j); hold on;
    offset=0; if j==3, offset=ankleH; end
    plot(tt,footRRef(j,:)-offset,'Color',R); plot(tt,footLRef(j,:)-offset,'Color',L);
    grid on; ylabel([coord{j} ' [m]']); xlim([0 Ttot]);
    if j==1, legend('Droit','Gauche','Location','best'); end
    if j==3, ylabel('Levee [m]'); yline(.03,'k--','Limite'); end
end
xlabel('Temps [s]'); sgtitle('Trajectoires temporelles des pieds'); finishFig(f,outDir,'09_pieds_temps',saveFigures);

%% 10 - Vue laterale des pieds
f=newFig('10 - Pieds vue laterale'); hold on;
plot(footRRef(1,:),footRRef(3,:)-ankleH,'Color',R); plot(footLRef(1,:),footLRef(3,:)-ankleH,'Color',L); yline(.03,'k--','Limite'); grid on;
xlabel('X [m]'); ylabel('Levee [m]'); legend('Droit','Gauche'); title('Trajectoires des pieds - vue de cote'); ylim([-.005 .035]);
finishFig(f,outDir,'10_pieds_vue_cote',saveFigures);

%% 11 - Trajectoires cartesiennes 3D
f=newFig('11 - Trajectoires 3D'); hold on;
plot3(bodyRef(1,:),bodyRef(2,:),bodyRef(3,:),'Color',K);
plot3(comRef(1,:),comRef(2,:),comRef(3,:),'Color',G);
plot3(footRRef(1,:),footRRef(2,:),footRRef(3,:),'Color',R);
plot3(footLRef(1,:),footLRef(2,:),footLRef(3,:),'Color',L);
axis equal; grid on; view(45,25); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]'); legend('BODY corrige','CoM','Cheville droite','Cheville gauche'); title('Trajectoires cartesiennes');
finishFig(f,outDir,'11_trajectoires_3d',saveFigures);

%% 12 - Quatre poses representatives (trajectoire finale)
f=newFig('12 - Poses representatives');
testTimes=[0,steps(1).tLift+(steps(1).tLand-steps(1).tLift)/2,steps(min(4,nSteps)).tLift+(steps(min(4,nSteps)).tLand-steps(min(4,nSteps)).tLift)/2,Ttot];
for i=1:4
    k=min(N,max(1,round(testTimes(i)/dt)+1)); subplot(2,2,i);
    applyPose(ID,idxR,idxL,bodyRef(:,k),bodyR,qR(:,k),qL(:,k));
    drawPose(ID,comActual(:,k),comRef(:,k),zmpRef(:,k),R,G); poseAxes(); title(sprintf('t = %.2f s',tt(k)));
end
uLINK=uLINK_initial; sgtitle('Poses issues de la cinematique inverse corrigee'); finishFig(f,outDir,'12_poses',saveFigures);

%% 13 - Erreurs de cinematique inverse
f=newFig('13 - Erreurs IK'); hold on;
semilogy(tt,max(ikErrR,eps),'Color',R); semilogy(tt,max(ikErrL,eps),'Color',L); set(gca,'YScale','log'); yline(tolIK,'k--','Tolerance'); grid on; xlabel('Temps [s]'); ylabel('Norme erreur de pose'); legend('Droit','Gauche'); title('Convergence de la cinematique inverse');
finishFig(f,outDir,'13_erreurs_ik',saveFigures);

%% 14 - Comparaison du CoM avant/apres correction
f=newFig('14 - CoM avant apres');
for j=1:3
    subplot(3,1,j); hold on; plot(tt,comBefore(j,:),'Color',R); plot(tt,comActual(j,:),'Color',L); plot(tt,comRef(j,:),'--','Color',K); grid on; ylabel([coord{j} ' [m]']); xlim([0 Ttot]); legend('Avant','Apres','Reference','Location','best');
end
xlabel('Temps [s]'); sgtitle('Effet de la correction iterative sur le CoM'); finishFig(f,outDir,'14_com_avant_apres',saveFigures);

%% 15 - Erreur du CoM avant/apres
f=newFig('15 - Erreur CoM');
subplot(2,1,1); hold on; plot(tt,1000*vecnorm(errBefore),'Color',R); plot(tt,1000*vecnorm(comError),'Color',L); grid on; ylabel('Erreur [mm]'); legend('Avant','Apres'); title('Norme de l''erreur du CoM');
subplot(2,1,2); plot(tt,1000*vecnorm(comError),'Color',L); hold on; yline(1000*tolCoM,'k--','Tolerance'); grid on; ylabel('Erreur [mm]'); xlabel('Temps [s]'); title('Erreur residuelle');
finishFig(f,outDir,'15_erreur_com',saveFigures);

%% 16 - BODY avant/apres
f=newFig('16 - BODY corrige'); plotCompare(tt,bodyEstimate,bodyRef,coord,{'Avant','Apres'},R,L); sgtitle('Correction de la position du BODY'); finishFig(f,outDir,'16_body_avant_apres',saveFigures);

%% 17 - Convergence de la correction du CoM
f=newFig('17 - Iterations'); stairs(tt,iterCoM,'Color',L); hold on; yline(maxIterCoM,'k--','Limite'); grid on; xlabel('Temps [s]'); ylabel('Iterations'); title('Convergence de la correction du CoM'); finishFig(f,outDir,'17_convergence',saveFigures);

%% 18 - Angles articulaires (convention Kajita)
f=newFig('18 - Angles Kajita'); jointPlots(tt,rad2deg(qR),rad2deg(qL),jointNames,'Angle [deg]',R,L,[]); sgtitle('Angles articulaires corriges - Kajita'); finishFig(f,outDir,'18_angles_kajita',saveFigures);

%% 19 - Vitesses articulaires
f=newFig('19 - Vitesses'); jointPlots(tt,dqR,dqL,jointNames,'Vitesse [rad/s]',R,L,velLimit); sgtitle('Vitesses articulaires corrigees'); finishFig(f,outDir,'19_vitesses',saveFigures);

%% 20 - Angles exportes en convention URDF
f=newFig('20 - Angles URDF'); jointPlots(tt,rad2deg(qR_urdf),rad2deg(qL_urdf),jointNames,'Angle [deg]',R,L,[]); sgtitle('Angles destines a Gazebo - URDF'); finishFig(f,outDir,'20_angles_urdf',saveFigures);

%% 21 - Validation du ZMP de reference dans le support approximatif
% Marge signee aux aretes du polygone convexe des semelles actives.
% Il s'agit du ZMP PLANIFIE, pas du ZMP dynamique multibody.
margin=zeros(1,N);
for k=1:N
    pts=[];
    if state(k)~=2, pts=[pts; footCorners(footRRef(:,k),footL,footW)]; end
    if state(k)~=1, pts=[pts; footCorners(footLRef(:,k),footL,footW)]; end
    hull=convhull(pts(:,1),pts(:,2)); poly=pts(hull,:);
    e=diff(poly,1,1); v=zmpRef(:,k)'-poly(1:end-1,:);
    margin(k)=min((e(:,1).*v(:,2)-e(:,2).*v(:,1))./sqrt(sum(e.^2,2)));
end
f=newFig('21 - Marge ZMP'); plot(tt,1000*margin,'Color',G); hold on; yline(0,'k--','Frontiere'); grid on; xlabel('Temps [s]'); ylabel('Marge [mm]'); title('ZMP de reference - support approximatif'); finishFig(f,outDir,'21_marge_zmp_reference',saveFigures);

%% Validation numerique et fichier de synthese
accCheck=diff(comRef(1:2,:),2,2)/dt^2;
zmpCheck=comRef(1:2,2:end-1)-Tc^2*accCheck;
zmpErr=max(abs(zmpCheck-zmpRef(:,2:end-1)),[],2);
deltaR=vecnorm(diff(footRRef,1,2)); deltaL=vecnorm(diff(footLRef,1,2));
s=state(1:end-1);
supportErr=max([0 deltaR(s==1) deltaL(s==2) deltaR(s==0) deltaL(s==0)]);
% Relecture du fichier effectivement produit par main.m.
fid=fopen(fullfile(root,fileName),'r'); exportErr=NaN; exportOK=false;
if fid~=-1
    nr=str2double(fgetl(fid)); dr=str2double(fgetl(fid)); raw=fscanf(fid,'%f'); fclose(fid);
    if numel(raw)==13*N && nr==N && abs(dr-dt)<1e-12
        readData=reshape(raw,13,[])'; exportErr=max(abs(readData(:)-exportData(:))); exportOK=all(isfinite(readData(:))) && exportErr<1e-8;
    end
end
summary=sprintf(['VALIDATION DARWIN-OP\nMasse : %.4f kg\nPas : %d | Duree : %.2f s | Echantillons : %d\n' ...
    'Distance planifiee : %.2f mm\nTc : %.5f s\nErreur LIPM X/Y : %.3e / %.3e m\n' ...
    'Levee R/L : %.3f / %.3f mm\nDeplacement max pied en appui : %.3e m\n' ...
    'Marge minimale ZMP de reference (semelles approx.) : %.3f mm\n' ...
    'Erreur CoM max avant/apres : %.4f / %.4f mm\nErreur CoM moyenne avant/apres : %.4f / %.4f mm\n' ...
    'Erreur CoM finale : %.4f mm\nConvergence : %d/%d | Iterations moy/max : %.2f/%d\n' ...
    'Erreur IK max R/L : %.3e / %.3e\nGenou R min/max : %.2f / %.2f deg\nGenou L min/max : %.2f / %.2f deg\n' ...
    'Vitesse max R/L : %.3f / %.3f rad/s\nDepassements vitesse R/L : %d/%d\n' ...
    'Export relu valide (1=oui) : %d | Erreur : %.3e\n'], ...
    M,nSteps,Ttot,N,1000*(mean([footRRef(1,end),footLRef(1,end)])-mean([pR0(1),pL0(1)])),Tc,zmpErr(1),zmpErr(2), ...
    1000*(max(footRRef(3,:))-ankleH),1000*(max(footLRef(3,:))-ankleH),supportErr,1000*min(margin), ...
    1000*max(vecnorm(errBefore)),1000*max(vecnorm(comError)),1000*mean(vecnorm(errBefore)),1000*mean(vecnorm(comError)), ...
    1000*norm(comError(:,end)),sum(convergedCoM),N,mean(iterCoM),max(iterCoM),max(ikErrR),max(ikErrL), ...
    min(rad2deg(qR(4,:))),max(rad2deg(qR(4,:))),min(rad2deg(qL(4,:))),max(rad2deg(qL(4,:))), ...
    max(abs(dqR(:))),max(abs(dqL(:))),sum(abs(dqR(:))>velLimit),sum(abs(dqL(:))>velLimit),exportOK,exportErr);
fprintf('%s',summary);
if saveFigures
    fid=fopen(fullfile(outDir,'resume_validation.txt'),'w'); assert(fid~=-1); fprintf(fid,'%s',summary); fclose(fid);
end

%% Animation facultative (validation cinematique, pas dynamique)
if showAnimation
    f=newFig('Animation Darwin-OP');
    for k=unique([1:frameSkip:N,N])
        if ~isgraphics(f), break; end
        tic; clf(f); axes('Parent',f);
        applyPose(ID,idxR,idxL,bodyRef(:,k),bodyR,qR(:,k),qL(:,k));
        drawPose(ID,comActual(:,k),comRef(:,k),zmpRef(:,k),R,G); poseAxes();
        title(sprintf('t = %.2f s',tt(k))); drawnow; pause(max(0,frameSkip*dt-toc));
    end
end
uLINK=uLINK_initial;

%% Fonctions locales de visualisation
function f=newFig(name)
f=figure('Name',name,'Color','w','Position',[100 100 1050 720]);
set(f,'DefaultAxesFontSize',11,'DefaultLineLineWidth',1.6);
end
function finishFig(f,folder,name,enabled)
if enabled
    if exist('exportgraphics','file')
        exportgraphics(f,fullfile(folder,[name '.png']),'Resolution',300);
    else
        print(f,fullfile(folder,[name '.png']),'-dpng','-r300');
    end
    savefig(f,fullfile(folder,[name '.fig']));
end
end
function pts=footCorners(p,len,w)
pts=[p(1)+[-1;1;1;-1]*len/2,p(2)+[-1;-1;1;1]*w/2];
end
function drawFoot(p,len,w,col)
pts=footCorners(p,len,w); patch(pts(:,1),pts(:,2),col,'FaceAlpha',.12,'EdgeColor',col,'HandleVisibility','off');
end
function plotCompare(t,a,b,coord,names,c1,c2)
for j=1:3
    subplot(3,1,j); hold on; plot(t,a(j,:),'Color',c1); plot(t,b(j,:),'Color',c2); grid on; ylabel([coord{j} ' [m]']); legend(names,'Location','best'); xlim([t(1) t(end)]);
end
xlabel('Temps [s]');
end
function jointPlots(t,a,b,names,unit,c1,c2,limit)
for j=1:6
    subplot(3,2,j); hold on; plot(t,a(j,:),'Color',c1); plot(t,b(j,:),'Color',c2);
    if ~isempty(limit), yline(limit,'k--','HandleVisibility','off'); yline(-limit,'k--','HandleVisibility','off'); end
    grid on; title(names{j}); ylabel(unit); xlabel('Temps [s]'); xlim([t(1) t(end)]); legend('Droit','Gauche','Location','best');
end
end
function applyPose(ID,idxR,idxL,p,R,qR,qL)
global uLINK
uLINK(ID.BODY).p=p; uLINK(ID.BODY).R=R;
for j=1:6, uLINK(idxR(j)).q=qR(j); uLINK(idxL(j)).q=qL(j); end
ForwardKinematics(ID.BODY);
end
function drawPose(ID,c,ref,zmp,R,G)
DrawAllJoints(ID.BODY); hold on; alpha(.3);
plot3(c(1),c(2),c(3),'o','Color',R,'MarkerFaceColor',R,'MarkerSize',7);
plot3(ref(1),ref(2),ref(3),'x','Color',G,'MarkerSize',9,'LineWidth',2);
plot3(zmp(1),zmp(2),0,'ko','MarkerFaceColor','k','MarkerSize',6);
end
function poseAxes()
axis equal; grid on; xlim([-.12 .23]); ylim([-.16 .16]); zlim([-.02 .45]); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]'); view(135,20);
end
