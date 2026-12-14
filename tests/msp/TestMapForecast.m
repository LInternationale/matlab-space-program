classdef TestMapForecast < matlab.unittest.TestCase
    % Stateful UI checks use an injected scheduler so completion order is
    % deterministic; no background worker or frame-rate timing is required.
    properties
        Figure
        Axes
        Renderer
        Snapshot
        Requests = {}
    end
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (TestMethodSetup)
        function scene(testCase)
            testCase.Figure=uifigure('Visible','off');
            testCase.addTeardown(@()delete(testCase.Figure));
            testCase.Axes=uiaxes(testCase.Figure);
            testCase.Renderer=msp.SceneRenderer(testCase.Axes);
            simulation=msp.Simulation(); simulation.loadScenario('orbit');
            testCase.Snapshot=simulation.snapshot(); testCase.Requests={};
        end
    end
    methods (Test)
        function workerPublishesOneCoherentGeneration(testCase)
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.assertNumElements(testCase.Requests,1);
            line=findall(testCase.Figure,'Tag','msp-current-orbit');
            testCase.assertNotEmpty(line);
            testCase.verifyNumElements(line.XData,1);
            % More render calls cannot enqueue duplicate work.
            for k=1:3, testCase.Renderer.update(testCase.Snapshot,'orbit','chase'); end
            testCase.verifyNumElements(testCase.Requests,1);
            result=testCase.computeRequest(1);
            testCase.verifyTrue(testCase.Renderer.acceptForecast(result));
            status=testCase.Renderer.forecastStatus(); testCase.verifyFalse(status.Ready);
            testCase.verifyEqual(string(line.HitTest),"off");
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.verifyGreaterThan(numel(line.XData),10);
            testCase.verifyEqual(line.UserData.SourceEpoch,testCase.Snapshot.State.t);
            before=line.UserData; geometry=[line.XData;line.YData;line.ZData];
            testCase.Renderer.dragCamera(8,-5);
            testCase.Renderer.zoom(.9);
            testCase.verifyEqual(line.UserData,before);
            testCase.verifyEqual([line.XData;line.YData;line.ZData],geometry);
            testCase.verifyNumElements(testCase.Requests,1);
        end

        function resetRejectsAnOlderTaskEvenAtTheSameEpoch(testCase)
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            old=testCase.computeRequest(1);
            testCase.Renderer.reset();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.verifyFalse(testCase.Renderer.acceptForecast(old));
            testCase.assertNumElements(testCase.Requests,2);
            latest=testCase.computeRequest(2);
            testCase.verifyTrue(testCase.Renderer.acceptForecast(latest));
        end

        function changedQueueCannotPublishAnObsoleteTask(testCase)
            plan=msp.ManeuverPlanner.create(testCase.Snapshot,100,[10;0;0]);
            testCase.Renderer.setManeuverQueue({plan},1,{plan});
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            old=testCase.computeRequest(1);
            changed=plan; changed.DeltaVelocity=2*plan.DeltaVelocity;
            changed.Components=2*plan.Components;
            testCase.Renderer.setManeuverQueue({changed},1,{changed});
            testCase.verifyFalse(testCase.Renderer.acceptForecast(old));
            % Automatic execution is read-only and may display the last
            % completed residual prediction while the next one computes.
            testCase.Renderer.setManeuverEditable(false);
            testCase.verifyTrue(testCase.Renderer.acceptForecast(old));
            different=changed; different.Epoch=different.Epoch+30;
            testCase.Renderer.setManeuverQueue({different},1,{different});
            testCase.verifyFalse(testCase.Renderer.acceptForecast(old));
        end

        function gestureRejectsPrePressTaskBeforeAnyMouseMotion(testCase)
            plan=msp.ManeuverPlanner.create(testCase.Snapshot,100,[10;0;0]);
            testCase.Renderer.setManeuverQueue({plan},1,{plan});
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            old=testCase.computeRequest(1);
            handle=findall(testCase.Figure,'Tag','msp-maneuver-handle-1');
            testCase.verifyTrue(testCase.Renderer.beginManeuverDrag(handle,[100 100]));
            testCase.verifyFalse(testCase.Renderer.acceptForecast(old));
            testCase.Renderer.endManeuverDrag();
        end

        function draftPublishesLaggingGeometryButNeverRewindsThePointer(testCase)
            plan=msp.ManeuverPlanner.create(testCase.Snapshot,100,[10;0;0]);
            plan.QueueIndex=2;
            testCase.Renderer.setManeuverQueue({plan,plan},2,{plan});
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.Renderer.acceptForecast(testCase.computeRequest(1));
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            draft=plan; draft.Components=[15;10;0]; draft.DeltaVelocity=draft.Basis*draft.Components;
            testCase.Renderer.updateManeuverDraft(draft);
            testCase.assertNumElements(testCase.Requests,2);
            testCase.verifyTrue(testCase.Requests{2}.Nodes{1}.UseLocalComponents);
            testCase.verifyEqual(testCase.Requests{2}.Nodes{1}.QueueIndex,2);
            older=testCase.computeRequest(2);
            latest=draft; latest.Components=[20;15;0]; latest.DeltaVelocity=latest.Basis*latest.Components;
            latest.Position=latest.Position+[0;100;0];
            testCase.Renderer.updateManeuverDraft(latest);
            testCase.verifyTrue(testCase.Renderer.acceptForecast(older));
            path=findall(testCase.Figure,'Tag','msp-maneuver-path');
            node=findall(testCase.Figure,'Tag','msp-maneuver-node');
            testCase.verifyEqual([path.XData;path.YData;path.ZData], ...
                older.PlannedPrediction.Positions/testCase.Snapshot.World.Radius);
            testCase.verifyEqual([node.XData;node.YData;node.ZData],latest.Position/testCase.Snapshot.World.Radius);
            testCase.verifyEqual(string(path.HitTest),"off");
            status=testCase.Renderer.forecastStatus(); testCase.verifyFalse(status.Ready);
            % Committing ends this gesture and invalidates every old draft
            % completion before a fresh, selectable forecast is published.
            testCase.Renderer.setManeuverQueue({plan,latest},2,{latest});
            testCase.verifyFalse(testCase.Renderer.acceptForecast(older));
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.assertNumElements(testCase.Requests,3);
            committed=testCase.computeRequest(3);
            testCase.verifyTrue(testCase.Renderer.acceptForecast(committed));
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            status=testCase.Renderer.forecastStatus(); testCase.verifyTrue(status.Ready);
            testCase.verifyEqual(string(path.HitTest),"on");
        end

        function changedPhysicalStateDisablesOldOrbitPicks(testCase)
            testCase.enableScheduler();
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.Renderer.acceptForecast(testCase.computeRequest(1));
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            line=findall(testCase.Figure,'Tag','msp-current-orbit');
            index=ceil(numel(line.XData)/3);
            camera=struct('Position',testCase.Axes.CameraPosition,'Target',testCase.Axes.CameraTarget, ...
                'UpVector',testCase.Axes.CameraUpVector,'ViewAngle',testCase.Axes.CameraViewAngle);
            point=[line.XData(index);line.YData(index);line.ZData(index)];
            mouse=msp.OrbitPicking.project(point,camera,getpixelposition(testCase.Axes,true));
            [~,hit]=testCase.Renderer.pickRoute(mouse,line); testCase.verifyTrue(hit);
            changed=testCase.Snapshot; changed.State.v=changed.State.v+[100;0;0];
            testCase.Renderer.update(changed,'orbit','chase');
            [~,hit]=testCase.Renderer.pickRoute(mouse,line); testCase.verifyFalse(hit);
        end

        function dragFeedbackLeavesForecastUntouchedAndReadOnlyHidesHandles(testCase)
            plan=msp.ManeuverPlanner.create(testCase.Snapshot,100,[10;0;0]);
            testCase.Renderer.setManeuverQueue({plan},1,{plan});
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            path=findall(testCase.Figure,'Tag','msp-maneuver-path');
            old=[path.XData;path.YData;path.ZData];
            draft=plan; draft.Components=[10;20;0]; draft.DeltaVelocity=draft.Basis*draft.Components;
            draft.Position=plan.Position+[0;100;0];
            testCase.Renderer.updateManeuverDraft(draft);
            node=findall(testCase.Figure,'Tag','msp-maneuver-node');
            testCase.verifyEqual([node.XData;node.YData;node.ZData],draft.Position/testCase.Snapshot.World.Radius);
            testCase.verifyEqual([path.XData;path.YData;path.ZData],old);
            testCase.verifyEqual(string(path.HitTest),"off");
            testCase.Renderer.setManeuverEditable(false);
            for k=1:6
                handle=findall(testCase.Figure,'Tag',sprintf('msp-maneuver-handle-%d',k));
                testCase.verifyEqual(string(handle.Visible),"off");
            end
            testCase.verifyFalse(testCase.Renderer.beginOrbitNodeDrag());
            markerPlan=plan; markerPlan.Position=plan.Position+[0;100;0];
            testCase.Renderer.setManeuverQueue({markerPlan},1,{plan});
            testCase.Renderer.update(testCase.Snapshot,'orbit','chase');
            testCase.verifyEqual([node.XData;node.YData;node.ZData], ...
                markerPlan.Position/testCase.Snapshot.World.Radius);
        end
    end
    methods (Access=private)
        function enableScheduler(testCase)
            testCase.Renderer.setForecastScheduler(@(snapshot,nodes,token)testCase.record(snapshot,nodes,token));
        end
        function record(testCase,snapshot,nodes,token)
            testCase.Requests{end+1}=struct('Snapshot',snapshot,'Nodes',{nodes},'Token',token);
        end
        function result=computeRequest(testCase,index)
            request=testCase.Requests{index};
            result=msp.MapForecast.compute(request.Snapshot,request.Nodes,request.Token);
        end
    end
end
