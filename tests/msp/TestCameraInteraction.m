classdef TestCameraInteraction < matlab.unittest.TestCase
    %TESTCAMERAINTERACTION Check visible camera behavior, without a game timer.
    properties
        Figure
        Axes
        Renderer
        Snapshot
    end

    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (TestMethodSetup)
        function createScene(testCase)
            testCase.Figure = uifigure('Visible','off');
            testCase.addTeardown(@()delete(testCase.Figure));
            grid = uigridlayout(testCase.Figure,[1 1]);
            testCase.Axes = uiaxes(grid);
            % Exercise mixed graphics/UI stacking as in the real scene grid.
            % This hidden panel stands in for the post-flight overlay.
            overlay = uipanel(grid,'Visible','off');
            overlay.Layout.Row = 1; overlay.Layout.Column = 1;
            testCase.Renderer = msp.SceneRenderer(testCase.Axes);
            simulation = msp.Simulation();
            simulation.loadScenario('orbit');
            testCase.Snapshot = simulation.snapshot();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
        end
    end

    methods (Test)
        function mapReachesBothPolesWithValidFrame(testCase)
            for pole = [1 -1]
                testCase.Renderer.orbitCamera(0,pole*360);
                direction = testCase.cameraDirection();
                testCase.verifyEqual(direction,[0 0 pole],'AbsTol',1e-12);
                up = testCase.Axes.CameraUpVector;
                testCase.verifyEqual(norm(up),1,'AbsTol',1e-12);
                testCase.verifyEqual(dot(direction,up),0,'AbsTol',1e-12);
                labels = findall(testCase.Axes,'Type','text');
                for k = 1:numel(labels)
                    testCase.verifyTrue(all(isfinite(labels(k).Position)));
                end
                testCase.Renderer.orbitCamera(15,0);
                testCase.verifyEqual(testCase.cameraDirection(),[0 0 pole], ...
                    'AbsTol',1e-12);
                testCase.Renderer.orbitCamera(0,-pole*10);
                testCase.verifyLessThan(abs(testCase.cameraDirection()*[0;0;1]),1);
            end
        end

        function visibleSurfaceFollowsMouseDrag(testCase)
            % Track an actual fixed point on the front surface, projected
            % through the camera before/after the same drag path used by UI.
            for elevation = [-70 0 70]
                for delta = [12 0 -12 0;0 12 0 -12]
                    testCase.Renderer.reset();
                    testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
                    testCase.Renderer.orbitCamera(0,elevation-8);
                    point = testCase.cameraDirection();
                    before = testCase.project(point);
                    testCase.Renderer.dragCamera(delta(1),delta(2));
                    displacement = testCase.project(point)-before;
                    testCase.verifyGreaterThan(dot(displacement,delta'),0, ...
                        'A visible surface point must follow the drag direction.');
                end
            end
        end

        function poleViewCanSwitchToSurfaceFlightAndBack(testCase)
            surfaceSimulation = msp.Simulation();
            surfaceSnapshot = surfaceSimulation.snapshot();
            for pole = [1 -1]
                testCase.Renderer.orbitCamera(0,pole*360);
                testCase.Renderer.update(surfaceSnapshot,'flight','chase');
                direction = testCase.cameraDirection();
                elevation = asind(direction(3));
                testCase.verifyGreaterThanOrEqual(elevation,-5-1e-10);
                testCase.verifyLessThanOrEqual(elevation,85+1e-10);
                testCase.verifyLessThan(abs(dot(direction,testCase.Axes.CameraUpVector)),1e-12);
                testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
                testCase.verifyEqual(testCase.cameraDirection(),[0 0 pole], ...
                    'AbsTol',1e-12);
            end
        end

        function spaceFlightHasFullCameraFreedomBeforeOrbitCredit(testCase)
            testCase.verifyFalse(testCase.Snapshot.State.orbitAchieved);
            testCase.Renderer.update(testCase.Snapshot,'flight','chase');
            for pole = [1 -1]
                testCase.Renderer.orbitCamera(0,pole*360);
                testCase.verifyEqual(testCase.cameraDirection(),[0 0 pole], ...
                    'AbsTol',1e-12);
                testCase.verifyLessThan(abs(dot(testCase.cameraDirection(), ...
                    testCase.Axes.CameraUpVector)),1e-12);
            end
        end

        function flightPlanetPreservesPhysicalAngularSize(testCase)
            testCase.Renderer.update(testCase.Snapshot,'flight','chase');
            globe = findall(testCase.Figure,'Tag','msp-flight-planet');
            testCase.assertNumElements(globe,1);
            testCase.verifyEqual(string(globe.Visible),"on");
            % Recover the displayed sphere from four noncoplanar mesh points.
            % Compare its angular radius to the actual world, independently
            % of the renderer's separate background coordinate scale.
            sz = size(globe.XData); mid = (sz(1)+1)/2;
            idx = sub2ind(sz,[1 mid mid mid], ...
                [1 1 floor((sz(2)+3)/4) mid]);
            points = [globe.XData(idx)',globe.YData(idx)',globe.ZData(idx)'];
            matrix = 2*(points(2:4,:)-points(1,:));
            rhs = sum(points(2:4,:).^2,2)-sum(points(1,:).^2);
            center = (matrix\rhs)';
            radius = norm(points(1,:)-center);
            camera = testCase.Axes.CameraPosition;
            planetCamera = globe.Parent.CameraPosition;
            realCenter = [0 0 -norm(testCase.Snapshot.State.r)];
            realRadius = testCase.Snapshot.World.Radius;
            testCase.verifyEqual(asin(radius/norm(center-planetCamera)), ...
                asin(realRadius/norm(realCenter-camera)),'AbsTol',1e-10);
            % The ship layer must retain a local depth range, and the planet
            % axes must be behind it rather than obscuring ship/overlay UI.
            testCase.verifyLessThan(max(abs(testCase.Axes.XLim)),200);
            % Both layers share one viewport; the original foreground handle
            % survives stacking setup, with no temporary containers retained.
            testCase.verifyEqual(globe.Parent.Parent,testCase.Axes.Parent);
            testCase.verifyEqual(globe.Parent.Layout.Row,testCase.Axes.Layout.Row);
            testCase.verifyEqual(globe.Parent.Layout.Column,testCase.Axes.Layout.Column);
            testCase.verifyEmpty(findall(testCase.Figure,'Tag','msp-temporary-axis-parent'));
            testCase.verifyTrue(all(isfinite([globe.XData(:);globe.YData(:);globe.ZData(:)])));
        end

        function firstSpaceFramingDoesNotOverridePlayerCamera(testCase)
            testCase.Renderer.update(testCase.Snapshot,'flight','chase');
            testCase.verifyEqual(asind(testCase.cameraDirection()*[0;0;1]),35, ...
                'AbsTol',1e-12);
            testCase.Renderer.reset();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.Renderer.orbitCamera(0,12);
            testCase.Renderer.update(testCase.Snapshot,'flight','chase');
            testCase.verifyEqual(asind(testCase.cameraDirection()*[0;0;1]),20, ...
                'AbsTol',1e-12);
        end
    end

    methods (Access=private)
        function direction = cameraDirection(testCase)
            direction = testCase.Axes.CameraPosition-testCase.Axes.CameraTarget;
            direction = direction/norm(direction);
        end

        function xy = project(testCase,point)
            ax = testCase.Axes;
            forward = ax.CameraTarget-ax.CameraPosition;
            forward = forward/norm(forward);
            right = cross(forward,ax.CameraUpVector);
            right = right/norm(right);
            up = cross(right,forward);
            relative = point-ax.CameraPosition;
            xy = [dot(relative,right),dot(relative,up)]/dot(relative,forward);
        end
    end
end
