classdef TestManeuverRendering < matlab.unittest.TestCase
    %TESTMANEUVERRENDERING Native preview geometry never replaces real flight.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function inertialPreviewKeepsItsThreeDimensionalPosition(testCase)
            [renderer,fig,ax,snapshot] = testCase.scene();
            plan = testCase.preview(snapshot.World.Radius);
            renderer.setManeuver(plan);
            renderer.update(snapshot,'orbit','chase');
            path = findall(fig,'Tag','msp-maneuver-path');
            node = findall(fig,'Tag','msp-maneuver-node');
            coast = findall(fig,'Tag','msp-maneuver-coast');
            burn = findall(fig,'Tag','msp-maneuver-burn-direction');
            testCase.verifyEqual([path.XData;path.YData;path.ZData], ...
                plan.PlannedPath/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyEqual([node.XData;node.YData;node.ZData], ...
                plan.Position/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyEqual([coast.XData;coast.YData;coast.ZData], ...
                plan.CoastPath/snapshot.World.Radius,'AbsTol',1e-12);
            arrow = [burn.XData;burn.YData;burn.ZData];
            testCase.verifyEqual(arrow(:,1),plan.Position/snapshot.World.Radius,'AbsTol',1e-12);
            direction = arrow(:,2)-arrow(:,1);
            testCase.verifyEqual(direction/norm(direction), ...
                plan.DeltaVelocity/norm(plan.DeltaVelocity),'AbsTol',1e-12);
            testCase.verifyGreaterThanOrEqual(ax.XLim(2),max(vecnorm(plan.PlannedPath,2,1))/snapshot.World.Radius);
            testCase.verifyEqual(string(path.LineStyle),"-");
            testCase.verifyEqual(string(node.Marker),"diamond");
        end

        function previewIsPersistentHiddenInFlightAndClearedOnReset(testCase)
            [renderer,fig,~,snapshot] = testCase.scene();
            plan = testCase.preview(snapshot.World.Radius);
            renderer.setManeuver(plan);
            renderer.update(snapshot,'orbit','chase');
            path = findall(fig,'Tag','msp-maneuver-path');
            group = findall(fig,'Tag','msp-maneuver-preview');
            testCase.verifyEqual(string(group.Visible),"on");
            plan.PlannedPath = 1.1*plan.PlannedPath;
            renderer.setManeuver(plan);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(findall(fig,'Tag','msp-maneuver-path'),path);
            testCase.assertNumElements(findall(fig,'Tag','msp-maneuver-node'),1);
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(string(group.Visible),"off");
            renderer.setManeuver([]);
            testCase.verifyTrue(all(isnan([path.XData path.YData path.ZData])));
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(string(group.Visible),"off");
            renderer.setManeuver(plan);
            renderer.update(snapshot,'orbit','chase');
            renderer.reset();
            testCase.verifyEqual(string(group.Visible),"off");
            testCase.verifyTrue(all(isnan([path.XData path.YData path.ZData])));
        end

        function distantOrSegmentedPreviewDoesNotBreakCameraFrame(testCase)
            [renderer,fig,ax,snapshot] = testCase.scene();
            renderer.update(snapshot,'orbit','chase');
            renderer.orbitCamera(23,-35);
            oldDirection = ax.CameraPosition-ax.CameraTarget;
            oldDirection = oldDirection/norm(oldDirection);
            plan = testCase.preview(snapshot.World.Radius);
            plan.CoastPath = zeros(3,0);
            plan.PlannedPath = [plan.Position nan(3,1) 30*plan.Position];
            plan.DeltaVelocity = zeros(3,1);
            renderer.setManeuver(plan);
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyLessThanOrEqual(ax.XLim(2),12);
            testCase.verifyTrue(all(isfinite(ax.CameraPosition)));
            direction = ax.CameraPosition-ax.CameraTarget;
            testCase.verifyEqual(direction/norm(direction),oldDirection,'AbsTol',1e-12);
            testCase.verifyEqual(dot(direction/norm(direction),ax.CameraUpVector),0,'AbsTol',1e-12);
            burn = findall(fig,'Tag','msp-maneuver-burn-direction');
            testCase.verifyTrue(all(isnan([burn.XData burn.YData burn.ZData])));
        end

        function sixPickableHandlesKeepCaptureAcrossPreviewRebuild(testCase)
            [renderer,fig,ax,snapshot] = testCase.scene();
            plan = testCase.preview(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            for k = 1:6
                handle = findall(fig,'Tag',sprintf('msp-maneuver-handle-%d',k));
                testCase.assertNumElements(handle,1);
                data = handle.UserData;
                component = ceil(k/2); directionSign = 1-2*mod(k+1,2);
                testCase.verifyEqual(data.Component,component);
                testCase.verifyEqual(data.Sign,directionSign);
                tip = [handle.XData(2);handle.YData(2);handle.ZData(2)];
                offset = tip-plan.Position/snapshot.World.Radius;
                testCase.verifyEqual(offset/norm(offset), ...
                    directionSign*plan.Basis(:,component),'AbsTol',1e-12);
                testCase.verifyGreaterThanOrEqual(norm(offset),.01-1e-12);
                testCase.verifyLessThanOrEqual(norm(offset),1+1e-12);
                marker = "o"; if directionSign<0, marker="diamond"; end
                testCase.verifyEqual(string(handle.Marker),marker);
                testCase.verifyEqual(string(handle.HitTest),"on");
                testCase.verifyEqual(string(handle.PickableParts),"all");
            end
            first = findall(fig,'Tag','msp-maneuver-handle-1');
            testCase.verifyFalse(renderer.beginManeuverDrag(ax,[100 100]));
            testCase.verifyTrue(renderer.beginManeuverDrag(first,[100 100]));
            baseline = renderer.dragManeuver([100 100]);
            replacement = plan; replacement.Components = plan.Components+[50;0;0];
            renderer.setManeuver(replacement);
            testCase.verifyEqual(renderer.dragManeuver([100 100]),baseline,'AbsTol',1e-12);
            renderer.endManeuverDrag();
            testCase.verifyEmpty(renderer.dragManeuver([100 100]));
            renderer.update(snapshot,'flight','chase');
            testCase.verifyFalse(renderer.beginManeuverDrag(first,[100 100]));
            renderer.setManeuver([]);
            testCase.verifyTrue(all(isnan(first.XData)));
            testCase.verifyLessThanOrEqual(max(first.MarkerIndices),numel(first.XData));
            testCase.verifyWarningFree(@()drawnow);
        end

        function pixelGestureChangesDeltaVWithoutAnAxesCurrentPointEvent(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            plan=testCase.preview(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            selected=findall(fig,'Tag','msp-maneuver-handle-1');
            tip=[selected.XData(2);selected.YData(2);selected.ZData(2)];
            camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
                'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
            viewport=getpixelposition(ax,true);
            start=msp.OrbitPicking.project(tip,camera,viewport);
            finish=msp.OrbitPicking.project(tip+.05*plan.Basis(:,1),camera,viewport);
            testCase.verifyTrue(renderer.beginManeuverDrag(selected,start));
            components=renderer.dragManeuver(finish);
            scale=max(50,.3*sqrt(snapshot.World.Mu/norm(plan.Position)));
            testCase.verifyEqual(components,plan.Components+[.05*scale;0;0],'AbsTol',1e-8);
            renderer.endManeuverDrag();
        end

        function activeHandleHighlightsAndStretchesThenRestoresOnRelease(testCase)
            [renderer,fig,ax,snapshot] = testCase.scene();
            plan = testCase.preview(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            % Choose an end-on handle so a real renderer gesture uses the
            % deterministic vertical-drag fallback without OS mouse input.
            camera=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
                'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
            [~,axis]=msp.OrbitPicking.ray([100 100],camera,getpixelposition(ax,true));
            reference = [0;0;1];
            if abs(dot(axis,reference))>.9, reference=[0;1;0]; end
            side = cross(axis,reference); side=side/norm(side);
            plan.Basis = [axis side cross(axis,side)];
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            selected = findall(fig,'Tag','msp-maneuver-handle-1');
            other = findall(fig,'Tag','msp-maneuver-handle-3');
            node = plan.Position/snapshot.World.Radius;
            tipLength = @(handle) norm([handle.XData(2);handle.YData(2);handle.ZData(2)]-node);
            baseLength = tipLength(selected);
            baseColor = selected.Color; baseWidth=selected.LineWidth; baseSize=selected.MarkerSize;
            otherColor=other.Color; otherWidth=other.LineWidth;
            testCase.verifyTrue(renderer.beginManeuverDrag(selected,[100 100]));
            testCase.verifyGreaterThan(selected.LineWidth,baseWidth);
            testCase.verifyGreaterThan(selected.MarkerSize,baseSize);
            testCase.verifyGreaterThan(sum(selected.Color),sum(baseColor));
            components = renderer.dragManeuver([100 120]);
            testCase.verifyGreaterThan(components(1),plan.Components(1));
            testCase.verifyGreaterThan(tipLength(selected),baseLength);
            extended = tipLength(selected);
            plan.Components = components; plan.DeltaVelocity = plan.Basis*components;
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(tipLength(selected),extended,'AbsTol',1e-12);
            renderer.dragManeuver([100 80]);
            testCase.verifyLessThan(tipLength(selected),baseLength);
            testCase.verifyGreaterThanOrEqual(tipLength(selected),.25*baseLength-1e-12);
            renderer.dragManeuver([100 10000]);
            testCase.verifyLessThanOrEqual(tipLength(selected),3*baseLength+1e-12);
            testCase.verifyEqual(other.Color,otherColor);
            testCase.verifyEqual(other.LineWidth,otherWidth);
            renderer.endManeuverDrag();
            testCase.verifyEqual(tipLength(selected),baseLength,'AbsTol',1e-12);
            testCase.verifyEqual(selected.Color,baseColor);
            testCase.verifyEqual(selected.LineWidth,baseWidth);
            testCase.verifyEqual(selected.MarkerSize,baseSize);
            testCase.verifyTrue(renderer.beginManeuverDrag(selected,[100 100]));
            renderer.setManeuver([]);
            testCase.verifyEqual(selected.Color,baseColor);
            testCase.verifyEqual(selected.LineWidth,baseWidth);
            testCase.verifyTrue(all(isnan(selected.XData)));
            testCase.verifyEmpty(renderer.dragManeuver([100 120]));
        end
    end

    methods (Access=private)
        function [renderer,fig,ax,snapshot] = scene(testCase)
            fig = uifigure('Visible','off');
            testCase.addTeardown(@()delete(fig));
            grid = uigridlayout(fig,[1 1]);
            ax = uiaxes(grid);
            renderer = msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
            sim = msp.Simulation(); sim.loadScenario('orbit');
            snapshot = sim.snapshot();
        end
    end

    methods (Static,Access=private)
        function plan = preview(radius)
            position = radius*[1.4;.2;.3];
            plan = struct('Position',position, ...
                'CoastPath',radius*[1.25 1.4;0 .2;0 .3], ...
                'PlannedPath',[position radius*[1.8;1.2;.8] radius*[2.8;.3;1.1]], ...
                'DeltaVelocity',[30;-15;45],'Components',[30;-15;45],'Basis',eye(3));
        end
    end
end
