function report=validate_msp_celestial_scale()
%VALIDATE_MSP_CELESTIAL_SCALE Export a native near-planet/distant-star fixture.
% These images require visual inspection in addition to the geometry tests.
% This deliberately arranged fixture is not a real astronomical world pack.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
system=msp.WorldDefinition.load(fullfile(root,'worlds','test-system','world.json')); system.Bodies=system.Bodies(1);
star=system.Bodies(1); star.Id="sol"; star.Name="DISTANT STAR";
star.Kind="star"; star.ParentId=""; star.Mu=1.3271244e20; star.Radius=6.96e8;
star.Surface.AlbedoTexture=""; star.Surface.SurfaceMask="";
star.Surface.Fallback="solid"; star.Surface.Color=[1 .85 .48];
star.Atmosphere.Height=0; star.Atmosphere.SeaLevelDensity=0;
star.Rotation.AngularVelocity=zeros(3,1);
direction=[cosd(35)*cosd(-55);cosd(35)*sind(-55);sind(35)];
right=cross(-direction,[0;0;1]); right=right/norm(right);
skyDirection=-direction+.18*right; skyDirection=skyDirection/norm(skyDirection);
basis=[0 0 1;1 0 0;0 1 0];
star.InitialPosition=1.5e11*basis*skyDirection; star.InitialVelocity=zeros(3,1);
radial=-star.InitialPosition/norm(star.InitialPosition);
tangent=cross([0;0;1],radial); tangent=tangent/norm(tangent);
system.Bodies(1).ParentId="sol";
system.Bodies(1).InitialVelocity=sqrt(star.Mu/1.5e11)*tangent;
system.Bodies(2)=star; system=msp.WorldDefinition.validate(system);
sim=msp.Simulation(msp.WorldDefinition.flightWorld(system)); sim.loadScenario('orbit');
fig=uifigure('Visible','off','Position',[80 80 1280 850]);
cleanup=onCleanup(@()delete(fig));
grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid); renderer=msp.SceneRenderer(ax);
rendererCleanup=onCleanup(@()delete(renderer));
renderer.update(sim.snapshot(),'flight','chase'); drawnow;
flightFile=fullfile(root,'docs','msp','celestial-scale-v05.png');
exportapp(fig,flightFile);
% Put the star behind the visible home limb, keeping it inside the viewport.
occluded=sim.snapshot(); up=cross(right,-direction);
hiddenDirection=-direction-.18*up; hiddenDirection=hiddenDirection/norm(hiddenDirection);
index=find(string({occluded.Celestial.Id})=="sol",1);
occluded.Celestial(index).Position=1.5e11*basis*hiddenDirection;
renderer.update(occluded,'flight','chase'); drawnow;
occultationFile=fullfile(root,'docs','msp','celestial-scale-occultation-v05.png');
exportapp(fig,occultationFile);
renderer.update(sim.snapshot(),'orbit','chase'); renderer.setMapFocus('planet'); drawnow;
mapFile=fullfile(root,'docs','msp','celestial-scale-map-v05.png'); exportapp(fig,mapFile);
renderer.setMapFocus('body:sol'); drawnow;
starFile=fullfile(root,'docs','msp','celestial-scale-star-v05.png'); exportapp(fig,starFile);
report=struct('DistanceInHomeRadii',1.5e11/sim.World.Radius, ...
    'FlightImage',flightFile,'OccultationImage',occultationFile, ...
    'HomeMapImage',mapFile,'StarMapImage',starFile, ...
    'Scope',"Arranged rendering fixture; images need visual inspection, not a propagated mission.");
clear rendererCleanup cleanup;
disp(report);
end
