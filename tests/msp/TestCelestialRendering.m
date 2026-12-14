classdef TestCelestialRendering < matlab.unittest.TestCase
    %TESTCELESTIALRENDERING Moving bodies share one scale and camera projection.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function mapMeshesUsePhysicalPositionsRadiiAndDistinctTextures(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            renderer.update(snapshot,'orbit','chase');
            home=snapshot.Celestial(1).Position;
            for k=2:3
                state=snapshot.Celestial(k);
                mesh=findall(fig,'Tag',char("msp-map-body-"+state.Id));
                testCase.assertNumElements(mesh,1);
                points=[mesh.XData(:)';mesh.YData(:)';mesh.ZData(:)'];
                center=(state.Position-home)/snapshot.World.Radius;
                testCase.verifyEqual(vecnorm(points-center,2,1), ...
                    repmat(state.Radius/snapshot.World.Radius,1,size(points,2)),'AbsTol',1e-12);
                expected=snapshot.World.System.Bodies(k).Color;
                testCase.verifyEqual(reshape(mesh.CData(200,400,:),1,3),expected,'AbsTol',1e-12);
            end
            first=findall(fig,'Tag','msp-map-body-lith');
            vertices=[first.XData(:)';first.YData(:)';first.ZData(:)'];
            shift=[1e9;-3e9;2e9];
            for k=1:3, snapshot.Celestial(k).Position=snapshot.Celestial(k).Position+shift; end
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual([first.XData(:)';first.YData(:)';first.ZData(:)'],vertices,'AbsTol',1e-10);
        end

        function systemViewIncludesDistantBodiesAndBodyFocusTracksMotion(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            renderer.update(snapshot,'orbit','chase');
            renderer.setMapFocus('system');
            testCase.verifyGreaterThan(ax.XLim(2),12);
            home=snapshot.Celestial(1).Position;
            for state=snapshot.Celestial
                point=(state.Position-home)/snapshot.World.Radius;
                xy=testCase.project(ax,point);
                testCase.verifyLessThan(norm(xy),tand(ax.CameraViewAngle/2));
            end
            renderer.setMapFocus('body:lith');
            testCase.verifyEqual(renderer.MapFocus,"body:lith");
            testCase.verifyEqual(ax.CameraTarget, ...
                (snapshot.Celestial(2).Position-home)'/snapshot.World.Radius,'AbsTol',1e-12);
            marker=findall(fig,'Tag','msp-map-body-lith');
            snapshot.Celestial(2).Position=snapshot.Celestial(2).Position+snapshot.World.Radius*[1;2;3];
            snapshot.State.t=snapshot.State.t+10;
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget, ...
                (snapshot.Celestial(2).Position-home)'/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyEqual(findall(fig,'Tag','msp-map-body-lith'),marker);
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(renderer.MapFocus,"body:lith");
            renderer.update(snapshot,'orbit','chase');
            renderer.setMapFocus('body:missing');
            testCase.verifyEqual(renderer.MapFocus,"planet");
        end

        function flightBodiesKeepAngularSizeAndCommonDepthOrdering(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            renderer.update(snapshot,'flight','chase');
            home=snapshot.Celestial(1).Position;
            basis=msp.WorldSurface.localBasis(snapshot.State.r,snapshot.World,snapshot.State.t);
            homeMesh=findall(fig,'Tag','msp-flight-planet');
            physicalDepths=[]; displayedDepths=[];
            [x,y,z]=sphere(40); unitVertices=[x(:)';y(:)';z(:)'];
            for k=2:3
                state=snapshot.Celestial(k);
                mesh=findall(fig,'Tag',char("msp-flight-body-"+state.Id));
                expectedCenter=basis'*(state.Position-home-snapshot.State.r)/snapshot.World.Radius;
                normals=basis'*state.BodyToInertial*unitVertices;
                physical=expectedCenter+state.Radius/snapshot.World.Radius*normals;
                displayed=[mesh.XData(:)';mesh.YData(:)';mesh.ZData(:)'];
                testCase.verifyEqual(mesh.Parent,homeMesh.Parent);
                testCase.verifyEqual(string(mesh.Parent.SortMethod),"depth");
                camera=mesh.Parent.CameraPosition(:);
                physicalRays=physical-camera; displayedRays=displayed-camera;
                physicalDistances=vecnorm(physicalRays,2,1);
                displayedDistances=vecnorm(displayedRays,2,1);
                % Every projected mesh vertex has the physical line of
                % sight, so its silhouette and angular size are unchanged.
                testCase.verifyEqual(displayedRays./displayedDistances, ...
                    physicalRays./physicalDistances,'AbsTol',1e-12);
                testCase.verifyLessThan(max(displayedDistances),32);
                testCase.verifyEqual(mesh.VertexNormals,reshape(normals',[size(mesh.XData) 3]),'AbsTol',1e-12);
                physicalDepths=[physicalDepths physicalDistances]; %#ok<AGROW>
                displayedDepths=[displayedDepths displayedDistances]; %#ok<AGROW>
            end
            [~,order]=sort(physicalDepths);
            testCase.verifyGreaterThanOrEqual(min(diff(displayedDepths(order))),-1e-12);
            testCase.verifyLessThan(max(abs(ax.XLim)),200);
            % Companions remain in the sky while the foreground uses the
            % curved local ground patch rather than a whole home globe.
            snapshot.State.r=(snapshot.World.Radius+400)*snapshot.State.r/norm(snapshot.State.r);
            snapshot.Telemetry.altitude=400;
            renderer.update(snapshot,'flight','chase');
            ground=findall(fig,'Tag','msp-local-surface');
            moon=findall(fig,'Tag','msp-flight-body-lith');
            testCase.verifyEqual(string(ground.Visible),"on");
            testCase.verifyEqual(string(moon.Visible),"on");
        end

        function stellarDistancesUseOneBoundedProjectionForTheWholeSky(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            home=snapshot.Celestial(1).Position; r=snapshot.World.Radius;
            snapshot.Celestial(3).Position=home+r*[600000;-90000;20000];
            snapshot.Celestial(3).Radius=2800*r;
            snapshot.World.System.Bodies(3).Kind="star";
            snapshot.World.System.Bodies(3).Radius=2800*r;
            renderer.update(snapshot,'flight','chase');
            basis=msp.WorldSurface.localBasis(snapshot.State.r,snapshot.World,snapshot.State.t);
            camera=ax.CameraPosition(:)/r;
            homeRotation=msp.WorldSurface.rotation(snapshot.World,snapshot.State.t);
            physicalDepths=[]; displayedDepths=[];
            for k=1:3
                state=snapshot.Celestial(k);
                if k==1
                    mesh=findall(fig,'Tag','msp-flight-planet');
                    [x,y,z]=sphere(56); rotation=homeRotation;
                else
                    mesh=findall(fig,'Tag',char("msp-flight-body-"+state.Id));
                    [x,y,z]=sphere(40); rotation=state.BodyToInertial;
                end
                physical=basis'*(state.Position-home-snapshot.State.r)/r+ ...
                    state.Radius/r*basis'*rotation*[x(:)';y(:)';z(:)'];
                displayed=[mesh.XData(:)';mesh.YData(:)';mesh.ZData(:)'];
                physicalRays=physical-camera; displayedRays=displayed-camera;
                dPhysical=vecnorm(physicalRays,2,1); dDisplayed=vecnorm(displayedRays,2,1);
                testCase.verifyEqual(string(mesh.Visible),"on");
                testCase.verifyEqual(displayedRays./dDisplayed,physicalRays./dPhysical,'AbsTol',1e-12);
                testCase.verifyLessThan(max(dDisplayed),32);
                physicalDepths=[physicalDepths dPhysical]; %#ok<AGROW>
                displayedDepths=[displayedDepths dDisplayed]; %#ok<AGROW>
                testCase.verifyLessThan(max(abs(mesh.Parent.XLim)),34);
            end
            [~,order]=sort(physicalDepths);
            testCase.verifyGreaterThanOrEqual(min(diff(displayedDepths(order))),-1e-12);
            % The same ray at strictly increasing physical ranges remains
            % strictly ordered, including nearby surfaces and distant stars.
            ranges=[.001 .1 1 32 1000 600000]; ray=[1;2;3]/sqrt(14);
            projected=msp.CelestialRenderer.projectSky(camera+ray*ranges,camera);
            distances=vecnorm(projected-camera,2,1);
            testCase.verifyGreaterThan(min(diff(distances)),0);
            testCase.verifyLessThan(max(distances),32);
            testCase.verifyEqual((projected-camera)./distances,repmat(ray,1,numel(ranges)),'AbsTol',1e-12);
        end

        function bodyOrientationUsesSnapshotRatherThanHiddenSpinRules(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            angle=.7; rotation=[1 0 0;0 cos(angle) -sin(angle);0 sin(angle) cos(angle)];
            snapshot.Celestial(2).BodyToInertial=rotation;
            renderer.update(snapshot,'orbit','chase');
            mesh=findall(fig,'Tag','msp-map-body-lith');
            [x,y,z]=sphere(40); state=snapshot.Celestial(2);
            expected=(state.Position-snapshot.Celestial(1).Position)/snapshot.World.Radius+ ...
                state.Radius/snapshot.World.Radius*rotation*[x(:)';y(:)';z(:)'];
            testCase.verifyEqual([mesh.XData(:)';mesh.YData(:)';mesh.ZData(:)'],expected,'AbsTol',1e-12);
        end

        function worldReplacementDeletesOldMeshesAndRestoresValidFocus(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            renderer.update(snapshot,'orbit','chase'); renderer.setMapFocus('body:vela');
            old=findall(fig,'Tag','msp-map-body-vela');
            oldMoon=findall(fig,'Tag','msp-map-body-lith');
            snapshot.World.System.Bodies=snapshot.World.System.Bodies(1:2);
            snapshot.World.System.Bodies(2).Surface.Color=[.1 .4 .8];
            snapshot.Celestial=snapshot.Celestial(1:2);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyFalse(isgraphics(old)); testCase.verifyFalse(isgraphics(oldMoon));
            testCase.verifyEmpty(findall(fig,'Tag','msp-flight-body-vela'));
            testCase.verifyEqual(renderer.MapFocus,"planet");
            mesh=findall(fig,'Tag','msp-map-body-lith');
            testCase.verifyEqual(reshape(mesh.CData(200,400,:),1,3),[.1 .4 .8],'AbsTol',1e-12);
        end

        function homeLatitudeLinesFollowTiltAndThreeAxisSpin(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            snapshot.World.Rotation=struct('Quaternion',[cos(.4);sin(.4);0;0], ...
                'AngularVelocity',[.0001;.0002;-.0003]);
            for time=[0 937]
                snapshot.State.t=time;
                renderer.update(snapshot,'orbit','chase');
                group=findall(fig,'Tag','msp-map-graticule');
                testCase.assertNumElements(group,1);
                lines=findall(group,'Type','line');
                rotation=msp.WorldSurface.rotation(snapshot.World,time);
                pole=rotation*[0;0;1];
                testCase.verifyGreaterThan(norm(pole-[0;0;1]),.1);
                globe=findall(fig,'Tag','msp-map-planet');
                points=[globe.XData(:)';globe.YData(:)';globe.ZData(:)'];
                [x,y,z]=sphere(56);
                actual=globe.Parent.Matrix*[points;ones(1,size(points,2))];
                testCase.verifyEqual(actual(1:3,:),rotation*[x(:)';y(:)';z(:)'],'AbsTol',1e-12);
                for line=lines'
                    fixed=[line.XData;line.YData;line.ZData;ones(size(line.XData))];
                    inertial=group.Matrix*fixed;
                    testCase.verifyEqual(pole'*inertial(1:3,:), ...
                        1.002*sind(line.UserData)*ones(size(line.XData)),'AbsTol',1e-12);
                    testCase.verifyEqual(vecnorm(inertial(1:3,:),2,1), ...
                        1.002*ones(size(line.XData)),'AbsTol',1e-12);
                end
            end
        end

        function elevatedLaunchPadFollowsBodyAndUsesHeightAbovePad(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            snapshot.World.Rotation=struct('Quaternion',[cos(.4);sin(.4);0;0], ...
                'AngularVelocity',[.0001;.0002;-.0003]);
            snapshot.World.Launch=struct('LatitudeDeg',27,'LongitudeDeg',61,'Altitude',1500);
            snapshot.State.phase="pad"; snapshot.State.t=0;
            snapshot.State.r=msp.WorldSurface.launchPosition(snapshot.World,0);
            snapshot.Telemetry.altitude=1500;
            renderer.reset(); renderer.update(snapshot,'flight','chase');
            pad=findall(fig,'Tag','msp-launch-pad');
            testCase.verifyEqual(string(pad.Visible),"on");
            testCase.verifyEqual(mean(pad.Vertices,1),[0 0 -.02],'AbsTol',1e-8);
            snapshot.State.phase="flight";
            snapshot.State.t=731;
            location=msp.WorldSurface.launchPosition(snapshot.World,snapshot.State.t);
            snapshot.State.r=location+150*location/norm(location);
            snapshot.Telemetry.altitude=1650;
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(string(pad.Visible),"on");
            testCase.verifyEqual(mean(pad.Vertices,1),[0 0 -150.02],'AbsTol',1e-8);
            snapshot.State.r=location+350*location/norm(location);
            snapshot.Telemetry.altitude=1850;
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(string(pad.Visible),"off");
        end
    end

    methods (Access=private)
        function [renderer,fig,ax,snapshot]=scene(testCase)
            fig=uifigure('Visible','off','Position',[100 100 1280 850]);
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid);
            renderer=msp.SceneRenderer(ax); testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            r=snapshot.World.Radius; origin=[1e8;-2e8;1e8];
            ids=["home","lith","vela"]; colors=[.2 .5 .3;.7 .3 .2;.2 .6 .8];
            centers=origin+r*[0 60 -18;0 25 8;0 10 22]; radii=r*[1 .2 .11];
            for k=1:3
                surface=struct('AlbedoTexture',"",'SurfaceMask',"", ...
                    'Projection',"equirectangular",'Fallback',"solid", ...
                    'Color',colors(k,:),'SurfaceType',"land",'LongitudeOffsetDeg',0);
                bodies(k)=struct('Id',ids(k),'Name',upper(ids(k)), ...
                    'ParentId',"",'Kind',"planet",'Color',colors(k,:), ...
                    'Radius',radii(k),'Surface',surface); %#ok<AGROW>
                states(k)=struct('Id',ids(k),'Position',centers(:,k), ...
                    'Velocity',zeros(3,1),'BodyToInertial',eye(3), ...
                    'AngularVelocityInertial',zeros(3,1),'Radius',radii(k)); %#ok<AGROW>
            end
            snapshot.World.System=struct('Bodies',bodies);
            snapshot.World.BodyId="home"; snapshot.World.Surface=bodies(1).Surface;
            snapshot.Celestial=states;
        end
    end

    methods (Static,Access=private)
        function xy=project(ax,point)
            forward=ax.CameraTarget(:)-ax.CameraPosition(:); forward=forward/norm(forward);
            right=cross(forward,ax.CameraUpVector(:)); right=right/norm(right);
            up=cross(right,forward); offset=point-ax.CameraPosition(:);
            xy=[dot(offset,right);dot(offset,up)]/dot(offset,forward);
        end

    end
end
