classdef TestSurfaceRendering < matlab.unittest.TestCase
    %TESTSURFACERENDERING Shared surface coordinates and attached parachutes.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function classificationFollowsRotatingPlanetAndHasNoLongitudeSeam(testCase)
            world = msp.defaultWorld();
            time = 1731;
            angle = world.RotationRate*time;
            rotation = [cos(angle) -sin(angle) 0;sin(angle) cos(angle) 0;0 0 1];
            fixed = [1 0 0;0 1 0;0 0 1]*world.Radius;
            [kind,rgb] = msp.WorldSurface.sample(rotation*fixed,world,time);
            testCase.verifyEqual(kind,["land","ocean","ice"]);
            testCase.verifyEqual(rgb(:,2),[.055;.20;.30],'AbsTol',1e-12);
            % Classifying a point is independent of the craft's altitude.
            testCase.verifyEqual(msp.WorldSurface.sample(3*rotation*fixed,world,time),kind);
            seam = [-1 -1;1e-10 -1e-10;.15 .15];
            [types,colors] = msp.WorldSurface.sampleFixed(seam);
            testCase.verifyEqual(types(1),types(2));
            testCase.verifyEqual(colors(:,1),colors(:,2),'AbsTol',1e-12);
        end

        function mapFlightAndLocalSurfaceAgreeOnMovingOceanPoint(testCase)
            [renderer,fig] = testCase.scene();
            sim = msp.Simulation();
            sim.loadScenario('return');
            snapshot = sim.snapshot();
            world = snapshot.World;
            snapshot.State.t = 1731;
            angle = world.RotationRate*snapshot.State.t;
            rotation = [cos(angle) -sin(angle) 0;sin(angle) cos(angle) 0;0 0 1];
            ocean = rotation*[0;1;0];
            altitude = 400;
            snapshot.State.r = (world.Radius+altitude)*ocean;
            snapshot.Telemetry.altitude = altitude;
            renderer.update(snapshot,'orbit','chase');
            globe = findall(fig,'Tag','msp-map-planet');
            points = [globe.XData(:)';globe.YData(:)';globe.ZData(:)'];
            [distance,idx] = min(vecnorm(points-ocean));
            testCase.verifyLessThan(distance,1e-12);
            % Geometry stays low-poly while its separately sampled texture
            % resolves coasts. Locate the texture texel by the vertex's UV.
            testCase.verifySize(globe.XData,[57 57]);
            testCase.verifySize(globe.CData,[513 1025 3]);
            [vertexRow,vertexColumn] = ind2sub(size(globe.XData),idx);
            textureRow = round(1+(vertexRow-1)*512/56);
            textureColumn = round(1+(vertexColumn-1)*1024/56);
            oceanRGB = [.055 .20 .30];
            mapColor = reshape(globe.CData(textureRow,textureColumn,:),1,3);
            testCase.verifyEqual(mapColor,oceanRGB,'AbsTol',1e-12);
            testCase.verifyEqual(msp.WorldSurface.sample(snapshot.State.r, ...
                world,snapshot.State.t),"ocean");
            renderer.update(snapshot,'flight','chase');
            ground = findall(fig,'Tag','msp-local-surface');
            testCase.verifyEqual(string(ground.Visible),"on");
            mid = (size(ground.CData,1)+1)/2;
            testCase.verifyEqual(reshape(ground.CData(mid,mid,:),1,3), ...
                oceanRGB,'AbsTol',1e-12);
            % The local patch must contain the entire physical tangent
            % horizon, including when the player zooms the camera far out.
            for zoom = [1 8]
                renderer.zoom(zoom);
                planetCenter = [0;0;-world.Radius-altitude];
                groundAxes = ancestor(ground,'axes');
                cameraPoint = groundAxes.CameraPosition'*world.Radius;
                cameraRadius = norm(cameraPoint-planetCenter);
                normal = (cameraPoint-planetCenter)/cameraRadius;
                tangentU = cross(normal,[0;0;1]);
                tangentU = tangentU/norm(tangentU);
                tangentV = cross(normal,tangentU);
                circleCenter = planetCenter+world.Radius^2/cameraRadius*normal;
                circleRadius = world.Radius*sqrt(1-(world.Radius/cameraRadius)^2);
                angle = linspace(0,2*pi,101);
                horizon = circleCenter+circleRadius*(tangentU*cos(angle)+tangentV*sin(angle));
                % The background depth buffer compresses radial distances.
                % The known sub-ship vertex determines its scale; reconstruct
                % the physical boundary before comparing to the tangent circle.
                rendered=world.Radius*[ground.XData(:)';ground.YData(:)';ground.ZData(:)'];
                rays=rendered-cameraPoint;
                foot=sub2ind(size(ground.XData),mid,mid);
                renderedFoot=norm(rays(:,foot));
                physicalFoot=norm([0;0;-altitude]-cameraPoint);
                limit=renderedFoot/(1-renderedFoot/physicalFoot);
                physical=cameraPoint+rays./(1-vecnorm(rays)/limit);
                testCase.verifyGreaterThan(max(physical(1,:)),max(abs(horizon(1,:))));
                testCase.verifyGreaterThan(max(physical(2,:)),max(abs(horizon(2,:))));
            end
            % Check the independent large-scale planet layer at the same
            % longitude after moving away from the local ground renderer.
            altitude = 30000;
            snapshot.State.r = (world.Radius+altitude)*ocean;
            snapshot.Telemetry.altitude = altitude;
            renderer.update(snapshot,'flight','chase');
            flight = findall(fig,'Tag','msp-flight-planet');
            testCase.verifyEqual(string(flight.Visible),"on");
            flightPoint = [flight.XData(idx);flight.YData(idx);flight.ZData(idx)];
            testCase.verifyEqual(flightPoint,[0;0;-altitude/world.Radius], ...
                'AbsTol',1e-12);
            testCase.verifySize(flight.CData,[513 1025 3]);
            testCase.verifyEqual(reshape(flight.CData(textureRow,textureColumn,:),1,3), ...
                oceanRGB,'AbsTol',1e-12);
        end

        function rotatingSolarFlightCameraPreservesSurfaceSamples(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            world=msp.WorldDefinition.flightWorld(msp.WorldDefinition.load( ...
                fullfile(root,'worlds','solar-system','world.json')));
            sim=msp.Simulation(world); sim.loadScenario('orbit');
            [renderer,fig]=testCase.scene(); snapshot=sim.snapshot();
            launch=msp.WorldSurface.launchPosition(world,snapshot.State.t);
            ground=findall(fig,'Tag','msp-local-surface');
            globe=findall(fig,'Tag','msp-flight-planet');
            for altitude=[2000 12000 200000 500000]
                snapshot.State.r=(world.Radius+altitude)*launch/norm(launch);
                snapshot.Telemetry.altitude=altitude;
                renderer.update(snapshot,'flight','chase');
                if altitude<300000, terrain=ground; else, terrain=globe; end
                testCase.verifyEqual(string(terrain.Visible),"on");
                testCase.verifyEqual(ancestor(terrain,'axes'),ancestor(globe,'axes'));
                material=terrain.CData;
                for turn=[25 40 50]
                    renderer.orbitCamera(turn,5);
                    renderer.update(snapshot,'flight','chase');
                    testCase.verifyEqual(terrain.CData,material);
                    testCase.verifyEqual(string(terrain.Visible),"on");
                end
            end
        end

        function cordsMeetRotatingCapsuleAndCanopyAtEveryInflation(testCase)
            [renderer,fig] = testCase.scene();
            sim = msp.Simulation();
            sim.loadScenario('return');
            snapshot = sim.snapshot();
            snapshot.State.chute = true;
            quaternions = [1 .5 0;0 .4 0;0 -.2 1;0 .7 0];
            for q = quaternions
                snapshot.State.q = q/norm(q);
                for fraction = [.05 .4 1]
                    snapshot.State.chuteFraction = fraction;
                    renderer.update(snapshot,'flight','chase');
                    rocket = findall(fig,'Tag','msp-rocket-body');
                    frame = findall(fig,'Tag','msp-chute-frame');
                    lines = findall(fig,'Tag','msp-chute-lines');
                    canopy = findall(fig,'Tag','msp-chute-canopy');
                    nose = rocket.Matrix*[0;0;20;1];
                    vertices = [lines.XData;lines.YData;lines.ZData];
                    for k = 1:8
                        anchor = frame.Matrix*[vertices(:,3*k-2);1];
                        testCase.verifyEqual(anchor,nose,'AbsTol',1e-12);
                        rimColumn = 1+3*(k-1);
                        rim = [canopy.XData(end,rimColumn); ...
                            canopy.YData(end,rimColumn);canopy.ZData(end,rimColumn)];
                        testCase.verifyEqual(vertices(:,3*k-1),rim,'AbsTol',1e-12);
                        testCase.verifyEqual(norm(vertices(:,3*k-1)),sqrt(164), ...
                            'AbsTol',1e-12);
                    end
                    testCase.verifyEqual(max(canopy.XData(:)),8*sqrt(fraction), ...
                        'AbsTol',1e-12);
                end
            end
        end

        function canopyFollowsDragAtItsAttachment(testCase)
            [renderer,fig] = testCase.scene();
            sim = msp.Simulation();
            sim.loadScenario('return');
            snapshot = sim.snapshot();
            snapshot.State.q = [1;0;0;0];
            snapshot.State.r = [snapshot.World.Radius+1000;0;0];
            snapshot.State.v = cross([0;0;snapshot.World.RotationRate], ...
                snapshot.State.r)+[-20;12;3];
            snapshot.State.omega = [.2;-.4;.1];
            snapshot.State.chute = true;
            snapshot.State.chuteFraction = 1;
            snapshot.Telemetry.altitude = 1000;
            renderer.update(snapshot,'flight','chase');
            frame = findall(fig,'Tag','msp-chute-frame');
            % r=+X -> local east=+Y, north=+Z, up=+X. At identity
            % attitude, a nose rotating with omega has omega x [0;0;2].
            localBasis = [0 0 1;1 0 0;0 1 0];
            attachmentAir = [-20;12;3]+cross(snapshot.State.omega,[0;0;2]);
            expected = -localBasis'*attachmentAir/norm(attachmentAir);
            testCase.verifyEqual(frame.Matrix(1:3,3),expected,'AbsTol',1e-12);
        end
    end

    methods (Access=private)
        function [renderer,fig] = scene(testCase)
            fig = uifigure('Visible','off');
            testCase.addTeardown(@()delete(fig));
            grid = uigridlayout(fig,[1 1]);
            renderer = msp.SceneRenderer(uiaxes(grid));
            testCase.addTeardown(@()delete(renderer));
        end
    end
end
