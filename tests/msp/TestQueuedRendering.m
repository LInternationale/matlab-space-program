classdef TestQueuedRendering < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function zeroCostQueueHasAClickableOutgoingBranch(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(); queue=msp.ManeuverQueue();
            queue.build(snapshot,120,[0;0;0]); queue.append(snapshot,300,[0;0;0]);
            forecasts=queue.snapshotPlans(snapshot);
            renderer.setManeuverQueue(queue.Plans,queue.SelectedIndex,forecasts);
            renderer.update(snapshot,'orbit','chase');
            orange=findall(fig,'Tag','msp-maneuver-path'); cyan=findall(fig,'Tag','msp-current-orbit');
            testCase.verifyEqual(string(orange.Visible),"on");
            testCase.verifyEqual(cyan.UserData.Times(end),120,'AbsTol',1e-8);
            route=msp.ManeuverRoute.build(snapshot,forecasts);
            trace=route.Segments(1).Trace;
            index=max(2,min(numel(trace.Times)-1,round(.7*numel(trace.Times))));
            camera=testCase.camera(ax);
            pixel=msp.OrbitPicking.project(trace.Positions(:,index)/snapshot.World.Radius, ...
                camera,getpixelposition(ax,true));
            [epoch,hit,routeIndex]=renderer.pickRoute(pixel,orange);
            testCase.verifyTrue(hit);
            testCase.verifyEqual(routeIndex,1);
            testCase.verifyGreaterThan(epoch,120);
            testCase.verifyLessThan(epoch,300);
            [~,wrongBranch]=renderer.pickRoute(pixel,cyan);
            testCase.verifyFalse(wrongBranch);
            queue.append(snapshot,epoch,[5;0;0]);
            testCase.verifyNumElements(queue.Plans,3);
            testCase.verifyEqual(queue.SelectedIndex,2);
        end

        function legacyZeroCostPreviewStillAvoidsAnOverlappingCurve(testCase)
            [renderer,fig,~,snapshot]=testCase.scene();
            plan=msp.ManeuverPlanner.create(snapshot,120,[0;0;0]);
            renderer.setManeuver(plan); renderer.update(snapshot,'orbit','chase');
            orange=findall(fig,'Tag','msp-maneuver-path');
            testCase.verifyEqual(string(orange.Visible),"off");
        end

        function markersAndCameraFollowRecomputedRouteNodes(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(); queue=msp.ManeuverQueue();
            queue.build(snapshot,60,[100;0;0]); queue.append(snapshot,200,[-20;5;0]);
            original=queue.Plans{2}.Position;
            changed=snapshot; changed.State.v=changed.State.v+[12;0;3];
            forecasts=queue.snapshotPlans(changed);
            route=msp.ManeuverRoute.build(changed,forecasts);
            renderer.setManeuverQueue(queue.Plans,2,forecasts); renderer.update(changed,'orbit','chase');
            selected=findall(fig,'Tag','msp-maneuver-node');
            first=findall(fig,'Tag','msp-queue-node-1');
            expected=route.Nodes(2).Position/changed.World.Radius;
            testCase.verifyGreaterThan(norm(route.Nodes(2).Position-original),100);
            testCase.verifyEqual([selected.XData;selected.YData;selected.ZData],expected,'AbsTol',1e-7);
            testCase.verifyEqual([first.XData;first.YData;first.ZData], ...
                route.Nodes(1).Position/changed.World.Radius,'AbsTol',1e-7);
            arrow=findall(fig,'Tag','msp-maneuver-burn-direction');
            testCase.verifyEqual([arrow.XData(1);arrow.YData(1);arrow.ZData(1)],expected,'AbsTol',1e-7);
            renderer.setMapFocus('maneuver');
            testCase.verifyEqual(ax.CameraTarget,expected','AbsTol',1e-7);
        end

        function spacecraftPriorityIncludesQueueAndEncounterGraphics(testCase)
            [renderer,fig,ax,snapshot]=testCase.scene(); queue=msp.ManeuverQueue();
            queue.build(snapshot,60,[20;0;0]); queue.append(snapshot,180,[10;0;0]);
            renderer.setManeuverQueue(queue.Plans,2,queue.snapshotPlans(snapshot));
            renderer.update(snapshot,'orbit','chase');
            point=snapshot.State.r/snapshot.World.Radius;
            pixel=msp.OrbitPicking.project(point,testCase.camera(ax),getpixelposition(ax,true));
            orange=findall(fig,'Tag','msp-maneuver-path'); first=findall(fig,'Tag','msp-queue-node-1');
            encounter=line(ax,point(1),point(2),point(3),'UserData',struct('Kind',"encounter-route"));
            testCase.verifyTrue(renderer.isSpacecraft(orange,pixel));
            testCase.verifyTrue(renderer.isSpacecraft(first,pixel));
            testCase.verifyTrue(renderer.isSpacecraft(encounter,pixel));
            testCase.verifyFalse(renderer.isSpacecraft(orange,pixel+[30;30]));
        end
    end
    methods (Access=private)
        function [renderer,fig,ax,snapshot]=scene(testCase)
            fig=uifigure('Visible','off','Position',[100 100 1280 850]);
            testCase.addTeardown(@()delete(fig));
            grid=uigridlayout(fig,[1 1]); ax=uiaxes(grid); renderer=msp.SceneRenderer(ax);
            testCase.addTeardown(@()delete(renderer));
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            drawnow;
        end
    end
    methods (Static,Access=private)
        function value=camera(ax)
            value=struct('Position',ax.CameraPosition,'Target',ax.CameraTarget, ...
                'UpVector',ax.CameraUpVector,'ViewAngle',ax.CameraViewAngle);
        end
    end
end
