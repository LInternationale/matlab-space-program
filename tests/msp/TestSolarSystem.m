classdef TestSolarSystem < matlab.unittest.TestCase
    properties
        System
    end

    methods (TestClassSetup)
        function loadPackage(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.System=msp.WorldDefinition.load(fullfile(root,'worlds','solar-system','world.json'));
        end
    end

    methods (Test)
        function launchOnEarth(testCase)
            system=testCase.System;
            world=msp.WorldDefinition.flightWorld(system);
            testCase.verifyEqual(system.Epoch.JulianDate,2460690.5);
            testCase.verifyEqual(system.Frame.Id,"ECLIPJ2000");
            testCase.verifyEqual(sort(string({system.Bodies.Id})),sort( ...
                ["sun","mercury","venus","earth","moon","mars","jupiter","saturn","uranus","neptune"]));
            model=msp.Simulation(world);
            testCase.verifyEqual(model.State.referenceBodyId,"earth");
            testCase.verifyEqual(norm(model.State.r),6371008.4,'AbsTol',1e-7);
            testCase.verifyEqual(world.Mu,3.98600435507e14);
            testCase.verifyEqual(msp.WorldSurface.sample(model.State.r,world,0),"land");
        end

        function propagatedMoonMatchesIndependentHorizonsDate(testCase)
            % Geometric Moon centre minus Earth centre, Horizons DE441,
            % Ecliptic of J2000, JD 2460691.5 TDB, converted to SI.
            states=msp.CelestialEphemeris.stateAt(testCase.System,86400);
            ids=string({states.Id});
            moon=states(ids=="moon"); earth=states(ids=="earth");
            expectedPosition=[-301741196.78694;246332690.39241;21325151.88558];
            expectedVelocity=[-679.1502314;-746.5468857;-67.2237650];
            testCase.verifyLessThan(norm(moon.Position-earth.Position-expectedPosition),10);
            testCase.verifyLessThan(norm(moon.Velocity-earth.Velocity-expectedVelocity),.001);
        end

        function mapDrawsAPlanetYearAndOneTenthInHistory(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); sky=msp.CelestialRenderer(ax,ax);
            testCase.addTeardown(@()delete(sky));
            model=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            snap=model.snapshot();
            ids=["mercury","venus","earth","moon","mars","jupiter","saturn","uranus","neptune"];
            years=[.2408467 .61519726 1.0000174 1.0000174 1.8808476 11.862615 29.447498 84.016846 164.79132];
            for now=[0 12345.67]
                snap.State.t=now; snap.Celestial=msp.CelestialEphemeris.stateAt(testCase.System,now);
                sky.sync(snap); sky.updateMap();
                earth=snap.Celestial(string({snap.Celestial.Id})=="earth");
                for k=1:numel(ids)
                    future=findall(fig,'Tag',char("msp-body-orbit-"+ids(k)));
                    past=findall(fig,'Tag',char("msp-body-history-"+ids(k)));
                    span=years(k)*365.25*86400;
                    testCase.assertEqual(future.UserData.Model,"DE440");
                    testCase.verifyEqual(future.UserData.Times([1 end]),[now now+span],'AbsTol',2e-6);
                    testCase.verifyEqual(past.UserData.Times([1 end]),[now-span/10 now],'AbsTol',2e-6);
                    testCase.verifyGreaterThan(min(diff(future.UserData.Times)),0);
                    body=snap.Celestial(string({snap.Celestial.Id})==ids(k));
                    start=[future.XData(1);future.YData(1);future.ZData(1)];
                    testCase.verifyEqual(start,(body.Position-earth.Position)/earth.Radius,'AbsTol',1e-9);
                    testCase.verifyEqual(past.Vertices(end,:)',start,'AbsTol',1e-9);
                end
                earthLine=findall(fig,'Tag','msp-body-orbit-earth');
                moonLine=findall(fig,'Tag','msp-body-orbit-moon');
                testCase.assertEqual(earthLine.UserData.Times,moonLine.UserData.Times);
                earthPath=earth.Radius*[earthLine.XData;earthLine.YData;earthLine.ZData];
                moonPath=earth.Radius*[moonLine.XData;moonLine.YData;moonLine.ZData];
                testCase.verifyGreaterThan(max(vecnorm(earthPath-earthPath(:,1))),2.9e11);
                relative=moonPath-earthPath;
                testCase.verifyGreaterThan(min(vecnorm(relative)),3.5e8);
                testCase.verifyLessThan(max(vecnorm(relative)),4.1e8);
                angle=unwrap(atan2(relative(2,:),relative(1,:)));
                turns=(angle(end)-angle(1))/(2*pi);
                testCase.verifyGreaterThan(turns,13);
                testCase.verifyLessThan(turns,14);
            end
        end

        function mapZoomFitsAllBodiesFromLocalFoci(testCase)
            fig=uifigure('Visible','on','Position',[100 100 420 720]);
            testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig,'Position',[10 10 380 660]);
            renderer=msp.SceneRenderer(ax); testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            sim.loadScenario('orbit'); snap=sim.snapshot();
            states=snap.Celestial;
            earth=states(string({states.Id})=="earth");
            centers=([states.Position]-earth.Position)/earth.Radius;
            radii=[states.Radius]/earth.Radius;
            renderer.update(snap,'orbit','chase'); drawnow;
            for focus=["planet","craft","body:moon","body:neptune","system"]
                renderer.setMapFocus(focus);
                if focus~="system", renderer.zoom(1e12); end
                for turn=[0 97 125]
                    renderer.orbitCamera(turn,10);
                    view=getpixelposition(ax,true);
                    camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
                        'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
                    [xy,z]=msp.OrbitPicking.project(centers,camera,view);
                    testCase.verifyGreaterThan(min(z-radii),0);
                    testCase.verifyTrue(all(xy>view(1:2)' & xy<(view(1:2)+view(3:4))','all'));
                end
                renderer.zoom(1e-15);
                testCase.verifyTrue(all(vecnorm(ax.CameraPosition'-centers)>radii));
            end
            % A node on the Moon's near surface uses the Moon's horizon.
            moon=find(string({states.Id})=="moon");
            surface=centers(:,moon)+[radii(moon);0;0];
            point=surface*earth.Radius;
            plan=struct('Position',point,'CoastPath',point,'PlannedPath',point, ...
                'DeltaVelocity',[0;0;0],'Components',[0;0;0],'Basis',eye(3));
            renderer.setManeuver(plan); renderer.setMapFocus('maneuver');
            for turn=1:8
                renderer.orbitCamera(45,-10);
                renderer.zoom(.25);
                testCase.verifyGreaterThanOrEqual(ax.CameraPosition(1),surface(1)-1e-12);
                testCase.verifyTrue(all(vecnorm(ax.CameraPosition'-centers)>radii));
            end
            renderer.zoom(1e12);
            testCase.verifyGreaterThan(norm(ax.CameraPosition-ax.CameraTarget), ...
                max(vecnorm(centers-surface)));
        end

        function wheelStepsBecomeFinerNearEachBody(testCase)
            fig=uifigure('Visible','on','Position',[100 100 720 550]);
            testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig,'Position',[10 10 690 510]);
            renderer=msp.SceneRenderer(ax); testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            snapshot=sim.snapshot(); renderer.update(snapshot,'orbit','chase'); drawnow;
            for body=snapshot.Celestial
                renderer.setMapFocus("body:"+body.Id);
                renderer.zoom(1e-15);
                near=norm(ax.CameraPosition-ax.CameraTarget);
                radius=body.Radius/snapshot.World.Radius;
                vp=getpixelposition(ax);
                discFraction=tand(asind(radius/near))/(tand(ax.CameraViewAngle/2)*min(1,vp(3)/vp(4)));
                testCase.verifyLessThanOrEqual(discFraction,.881);
                testCase.verifyGreaterThan(discFraction,.80);
                renderer.zoom(1.26);
                nearStep=norm(ax.CameraPosition-ax.CameraTarget)/near-1;
                testCase.verifyLessThan(nearStep,.04);
                renderer.zoom(1/1.26);
                testCase.verifyEqual(norm(ax.CameraPosition-ax.CameraTarget),near,'RelTol',1e-8);
                renderer.zoom(1e4);
                far=norm(ax.CameraPosition-ax.CameraTarget);
                renderer.zoom(1/1.26);
                farStep=1-norm(ax.CameraPosition-ax.CameraTarget)/far;
                testCase.verifyGreaterThan(farStep,3*nearStep);
            end
        end

        function skySkipsUnresolvedDiscsAndShowsThemOnApproach(testCase)
            fig=uifigure('Visible','off','Position',[100 100 980 720]);
            testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig,'Position',[10 10 900 650],'CameraViewAngle',40);
            sky=msp.CelestialRenderer(ax,ax); testCase.addTeardown(@()delete(sky));
            model=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            snap=model.snapshot(); sky.sync(snap);
            sky.updateFlight(snap.State.r,eye(3),zeros(3,1),32,"earth");
            moon=findall(fig,'Tag','msp-flight-body-moon');
            sun=findall(fig,'Tag','msp-flight-body-sun');
            distant=findall(fig,'Tag','msp-flight-body-neptune');
            testCase.verifyEqual(string(moon.Visible),"on");
            testCase.verifyEqual(string(sun.Visible),"on");
            testCase.verifyEqual(string(distant.Visible),"off");
            testCase.verifyEqual(string(sun.FaceColor),"texturemap");
            testCase.verifyEqual(string(moon.FaceColor),"texturemap");
            ids=string({snap.Celestial.Id}); planet=snap.Celestial(ids=="neptune");
            near=planet.Position-snap.Celestial(ids=="earth").Position-[0;4*planet.Radius;0];
            sky.updateFlight(near,eye(3),zeros(3,1),32,"");
            testCase.verifyEqual(string(distant.Visible),"on");
        end

        function twilightIsWiderWithAtmosphereAndFollowsTheSun(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); [x,y,z]=sphere(12);
            white=repmat(uint8(255),181,361,3);
            for atmosphere=[false true]
                mesh=surface(ax,x,y,z,'CData',white,'FaceColor','texturemap');
                daylight=msp.MapDaylight(mesh,atmosphere); daylight.update([1e6;0;0],1);
                brightness=double(mesh.CData(91,:,1));
                testCase.verifyGreaterThan(brightness(181),250); % subsolar point
                testCase.verifyLessThan(brightness(1),20);      % midnight
                % Four degrees on either side of sunset: airless rock has
                % reached night, whereas atmospheric twilight is still lit.
                if atmosphere
                    testCase.verifyGreaterThan(brightness(275),25);
                    testCase.verifyLessThan(brightness(267)-brightness(275),120);
                else
                    testCase.verifyEqual(brightness(275),brightness(1));
                    testCase.verifyGreaterThan(brightness(267)-brightness(275),130);
                end
                daylight.update([-1e6;0;0],1);
                testCase.verifyEqual(double(mesh.CData(91,1,1)),brightness(181));
                daylight.update([1e6;0;0],1);
                testCase.verifyEqual(double(mesh.CData(91,:,1)),brightness);
            end
        end

        function everyMapBodyUsesItsWorldTexture(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); renderer=msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            renderer.update(sim.snapshot(),'orbit','chase');
            testCase.verifyEmpty(findall(ax,'-regexp','Tag','^msp-map-terminator-'));
            for body=testCase.System.Bodies
                testCase.verifyTrue(isfile(body.Surface.AlbedoTexture));
                tag="msp-map-body-"+body.Id;
                if body.Id=="earth", tag="msp-map-planet"; end
                mesh=findall(ax,'Tag',char(tag));
                testCase.assertEqual(string(mesh.FaceColor),"texturemap");
                rgb=mesh.CData;
                testCase.verifyGreaterThan(double(max(rgb(:,:,1),[],'all')-min(rgb(:,:,1),[],'all')),0);
            end
            earth=findall(ax,'Tag','msp-map-planet');
            before=earth.CData(1:96:end,1:96:end,:);
            renderer.orbitCamera(73,18);
            testCase.verifyEqual(earth.CData(1:96:end,1:96:end,:),before);
            later=sim.snapshot(); later.State.t=21600;
            later.Celestial=msp.CelestialEphemeris.stateAt(testCase.System,later.State.t);
            renderer.update(later,'orbit','chase');
            testCase.verifyNotEqual(earth.CData(1:96:end,1:96:end,:),before);
        end

        function nearbyViewsSwitchBetweenDiscsAndDirectionalArrows(testCase)
            fig=uifigure('Visible','on','Position',[100 100 960 550]); testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid);
            renderer=msp.SceneRenderer(ax); testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            snap=sim.snapshot(); renderer.update(snap,'orbit','chase'); drawnow;
            states=snap.Celestial; ids=string({states.Id});
            for pair=["earth","moon","jupiter";"moon","earth","sun"]
                focus=pair(1); other=pair(2); renderer.setMapFocus("body:"+focus); renderer.zoom(1e-10);
                delta=states(ids==focus).Position-states(ids==other).Position;
                bearing=atan2d(delta(2),delta(1)); latitude=asind(delta(3)/norm(delta));
                for turn=[24 95 -95 0]
                    eye=ax.CameraPosition-ax.CameraTarget;
                    renderer.orbitCamera(bearing+turn-atan2d(eye(2),eye(1)),latitude-asind(eye(3)/norm(eye)));
                    frame=findall(fig,'Tag',char("msp-map-companion-"+other));
                    arrow=findall(fig,'Tag',char("msp-map-direction-"+other));
                    if turn==24
                        testCase.verifyEqual(string(frame.Visible),"on");
                        testCase.verifyEqual(string(arrow.Visible),"off");
                        testCase.verifyEqual(string(frame.Children.FaceColor),"texturemap");
                    else
                        testCase.verifyEqual(string(frame.Visible),"off");
                        testCase.verifyEqual(string(arrow.Visible),"on");
                        testCase.verifyEmpty(findall(arrow,'Type','text'));
                        triangle=findobj(arrow,'Type','patch');
                        body=testCase.System.Bodies(string({testCase.System.Bodies.Id})==other);
                        testCase.verifyEqual(triangle.FaceColor,body.Color(:)');
                        testCase.verifyEqual(string(triangle.FaceLighting),"none");
                        if turn~=0
                            % The actual arrowhead points towards the projected bearing,
                            % including when the other body is behind the camera.
                            mat=arrow.Matrix;
                            dir=mat(1:3,1:3)*triangle.Vertices(1,:)';
                            right=cross(ax.CameraTarget-ax.CameraPosition,ax.CameraUpVector);
                            testCase.verifyEqual(sign(right*dir),sign(right*(-delta)));
                        end
                    end
                end
            end
            renderer.setMapFocus('system');
            testCase.verifyEqual(string(findall(fig,'Tag','msp-map-directions').Visible),"off");
            renderer.update(snap,'flight','chase');
            testCase.verifyEqual(string(findall(fig,'Tag','msp-map-companions').Visible),"off");
        end

        function retainedEarthSphereKeepsItsSilhouetteAndDepth(testCase)
            fig=uifigure('Visible','off','Position',[100 100 1000 700]);
            testCase.addTeardown(@()delete(fig)); ax=uiaxes(fig,'Position',[5 5 960 680]);
            renderer=msp.SceneRenderer(ax); testCase.addTeardown(@()delete(renderer));
            model=msp.Simulation(msp.WorldDefinition.flightWorld(testCase.System));
            model.loadScenario('orbit'); snap=model.snapshot();
            snap.State.r=[snap.World.Radius+400000;0;0]; snap.Telemetry.altitude=400000;
            renderer.update(snap,'flight','chase');
            globe=findall(fig,'Tag','msp-flight-planet'); transform=globe.Parent;
            testCase.assertEqual(string(transform.Type),"hgtransform");
            unit=[globe.XData(:)';globe.YData(:)';globe.ZData(:)'];
            testCase.verifyEqual(vecnorm(unit),ones(1,size(unit,2)),'AbsTol',1e-12);
            basis=msp.WorldSurface.localBasis(snap.State.r,snap.World,snap.State.t);
            physical=basis'*(msp.WorldSurface.rotation(snap.World,snap.State.t)*unit-snap.State.r/snap.World.Radius);
            cam=transform.Parent.CameraPosition(:);
            display=transform.Matrix*[unit;ones(1,size(unit,2))];
            rays=physical-cam; visible=display(1:3,:)-cam;
            testCase.verifyEqual(visible./vecnorm(visible),rays./vecnorm(rays),'AbsTol',1e-12);
            for id=["moon","sun"]
                companion=findall(fig,'Tag',char("msp-flight-body-"+id));
                points=[companion.XData(:)';companion.YData(:)';companion.ZData(:)'];
                testCase.verifyLessThan(max(vecnorm(visible)),min(vecnorm(points-cam)));
            end
        end
    end
end
