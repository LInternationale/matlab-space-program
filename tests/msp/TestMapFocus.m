classdef TestMapFocus < matlab.unittest.TestCase
    %TESTMAPFOCUS Target tracking, drag stability and screen-sized handles.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function planetAndMovingCraftHaveDistinctTargets(testCase)
            [renderer,~,ax,snapshot]=testCase.scene();
            testCase.verifyEqual(renderer.MapFocus,"planet");
            testCase.verifyEqual(ax.CameraTarget,[0 0 0]);
            renderer.orbitCamera(23,12);
            direction=testCase.direction(ax);
            renderer.setMapFocus('craft');
            testCase.verifyEqual(ax.CameraTarget,snapshot.State.r'/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyEqual(testCase.direction(ax),direction,'AbsTol',1e-12);
            snapshot.State.t=snapshot.State.t+10;
            snapshot.State.r=snapshot.World.Radius*[1.3;.4;.2];
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget,[1.3 .4 .2],'AbsTol',1e-12);
            testCase.verifyEqual(testCase.direction(ax),direction,'AbsTol',1e-12);
            renderer.setMapFocus('planet');
            testCase.verifyEqual(ax.CameraTarget,[0 0 0]);
        end

        function surfaceCraftRemainsVisibleWhenLookingTowardPlanet(testCase)
            [renderer,~,ax,snapshot]=testCase.scene();
            snapshot.State.r=[snapshot.World.Radius;0;0];
            renderer.update(snapshot,'orbit','chase');
            renderer.setMapFocus('craft');
            renderer.orbitCamera(235,-8); % Camera ray points directly into the planet.
            for factor=[1e-9 10 1e12]
                renderer.zoom(factor);
                testCase.verifyGreaterThan(norm(ax.CameraPosition),1);
                testCase.verifyGreaterThanOrEqual(ax.CameraPosition(1),1);
                testCase.verifyEqual(ax.CameraTarget,[1 0 0],'AbsTol',1e-12);
            end
        end

        function absentOrClearedNodeFallsBackImmediately(testCase)
            [renderer,~,ax,snapshot]=testCase.scene();
            renderer.setMapFocus('maneuver');
            testCase.verifyEqual(renderer.MapFocus,"planet");
            plan=testCase.plan(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.setMapFocus('maneuver');
            testCase.verifyEqual(renderer.MapFocus,"maneuver");
            testCase.verifyEqual(ax.CameraTarget,plan.Position'/snapshot.World.Radius,'AbsTol',1e-12);
            plan.Position=plan.Position+[0;.15;0]*snapshot.World.Radius;
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget,plan.Position'/snapshot.World.Radius,'AbsTol',1e-12);
            renderer.setManeuver([]);
            testCase.verifyEqual(renderer.MapFocus,"planet");
            testCase.verifyEqual(ax.CameraTarget,[0 0 0]);
        end

        function flightViewPreservesFocusButResetClearsIt(testCase)
            [renderer,~,ax,snapshot]=testCase.scene();
            renderer.setMapFocus('craft');
            renderer.update(snapshot,'flight','chase');
            testCase.verifyEqual(renderer.MapFocus,"craft");
            renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget,snapshot.State.r'/snapshot.World.Radius,'AbsTol',1e-12);
            renderer.reset();
            testCase.verifyEqual(renderer.MapFocus,"planet");
        end

        function nodeDragFreezesCameraUntilReleasedOrFocusChanges(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            plan=testCase.plan(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.setMapFocus('maneuver');
            handle=findall(fig,'Tag','msp-maneuver-handle-1');
            testCase.verifyTrue(renderer.beginManeuverDrag(handle,[100 100]));
            position=ax.CameraPosition; target=ax.CameraTarget;
            plan.Position=plan.Position+[.1;.1;0]*snapshot.World.Radius;
            plan.PlannedPath=10*plan.PlannedPath;
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraPosition,position,'AbsTol',1e-12);
            testCase.verifyEqual(ax.CameraTarget,target,'AbsTol',1e-12);
            renderer.endManeuverDrag(); renderer.update(snapshot,'orbit','chase');
            testCase.verifyEqual(ax.CameraTarget,plan.Position'/snapshot.World.Radius,'AbsTol',1e-12);
            testCase.verifyTrue(renderer.beginManeuverDrag(handle,[100 100]));
            renderer.setMapFocus('craft');
            testCase.verifyEmpty(renderer.dragManeuver([100 120]));
        end

        function handlesMaintainUsefulProjectedSizeAcrossZoom(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene();
            plan=testCase.plan(snapshot.World.Radius);
            renderer.setManeuver(plan); renderer.setMapFocus('maneuver');
            for factor=[1 .7 1.7]
                renderer.zoom(factor);
                node=plan.Position/snapshot.World.Radius;
                for k=1:6
                    handle=findall(fig,'Tag',sprintf('msp-maneuver-handle-%d',k));
                    tip=[handle.XData(2);handle.YData(2);handle.ZData(2)];
                    length=norm(tip-node);
                    if length>.01001 && length<.99999
                        displacement=testCase.project(ax,tip)-testCase.project(ax,node);
                        testCase.verifyEqual(norm(displacement),40,'AbsTol',1e-8);
                    end
                end
            end
        end
    end
    methods (Access=private)
        function [renderer,fig,ax,snapshot]=scene(testCase)
            fig=uifigure('Visible','off','Position',[100 100 1280 850]);
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid);
            renderer=msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            renderer.update(snapshot,'orbit','chase');
        end
    end
    methods (Static,Access=private)
        function plan=plan(radius)
            position=radius*[1.4;.2;.3];
            plan=struct('Position',position,'CoastPath',position, ...
                'PlannedPath',[position radius*[1.8;1.2;.8]], ...
                'DeltaVelocity',[30;-15;45],'Components',[30;-15;45],'Basis',eye(3));
        end
        function direction=direction(ax)
            direction=ax.CameraPosition-ax.CameraTarget;
            direction=direction/norm(direction);
        end
        function xy=project(ax,point)
            forward=ax.CameraTarget(:)-ax.CameraPosition(:); forward=forward/norm(forward);
            right=cross(forward,ax.CameraUpVector(:)); right=right/norm(right);
            up=cross(right,forward); offset=point-ax.CameraPosition(:);
            pixels=getpixelposition(ax);
            focal=max(80,pixels(4))/(2*tand(ax.CameraViewAngle/2));
            xy=focal*[dot(offset,right);dot(offset,up)]/dot(offset,forward);
        end
    end
end
