classdef TestLiveEncounterPreview < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function bothChannelsAppearAutomaticallyWithTheirOwnColors(testCase)
            [snapshot,actual,maneuver]=testCase.flyby(); before=snapshot;
            [preview,fig]=testCase.renderer();
            points=preview.update(snapshot,actual,maneuver,0);
            testCase.verifyNotEmpty(points);
            testCase.verifyEmpty(char(preview.LastError));
            testCase.verifyTrue(any(string({preview.Results.Channel})=="actual"));
            testCase.verifyTrue(any(string({preview.Results.Channel})=="maneuver"));
            cyan=findall(fig,'Tag','msp-live-actual-lith-local-path');
            orange=findall(fig,'Tag','msp-live-maneuver-lith-local-path');
            testCase.verifyEqual(cyan.Color,[.30 .86 .95]);
            testCase.verifyEqual(orange.Color,[1 .66 .20]);
            testCase.verifyEqual(string(cyan.LineStyle),"--");
            testCase.verifyEqual(string(orange.LineStyle),"--");
            testCase.verifyNotEqual(cyan.XData,orange.XData);
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-actual-lith-label').String);
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-maneuver-lith-local-label').String);
            testCase.verifyEqual(snapshot,before);
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-actual-home-local-path'));
        end

        function previewDiscoversASecondConfiguredTargetWithoutSelection(testCase)
            [snapshot,actual,~]=testCase.flyby(); [preview,fig]=testCase.renderer();
            region=msp.ReferenceFrame.describe(snapshot.World,200,snapshot.State.r,snapshot.State.v,'vela');
            maneuver=msp.TrajectoryPredictor.propagate(snapshot.World,200, ...
                region.Center+[50000;0;0],region.CenterVelocity+[0;100;0],1100,struct('DenseOutput',true));
            preview.update(snapshot,actual,maneuver,0);
            testCase.verifyNotEmpty(findall(fig,'Tag','msp-live-actual-lith-local-path'));
            testCase.verifyNotEmpty(findall(fig,'Tag','msp-live-maneuver-vela-local-path'));
            selected=string({preview.Results.Channel})=="maneuver" & string({preview.Results.TargetId})=="vela";
            result=preview.Results(selected).Encounter;
            testCase.verifyTrue(result.StartsInsideSOI);
            testCase.verifyEqual(result.SourceEpoch,200);
            testCase.verifyEqual(result.NodeEpoch,200);
            testCase.verifyTrue(result.PlanApplied);
        end

        function changedForecastWaitsWithoutErasingTheLastCompleteArc(testCase)
            [snapshot,actual,maneuver]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preview.update(snapshot,actual,[],0); revision=preview.Revision;
            testCase.verifyFalse(preview.Pending);
            line=findall(fig,'Tag','msp-live-actual-lith-local-path');
            previous=[line.XData;line.YData;line.ZData];
            preview.update(snapshot,maneuver,[],.1);
            testCase.verifyEqual(preview.Revision,revision);
            testCase.verifyTrue(preview.Pending);
            testCase.verifyEqual([line.XData;line.YData;line.ZData],previous);
            preview.update(snapshot,maneuver,[],.6);
            testCase.verifyGreaterThan(preview.Revision,revision);
            testCase.verifyFalse(preview.Pending);
            testCase.verifyNotEqual([line.XData;line.YData;line.ZData],previous);
            current=preview.Revision; preview.update(snapshot,maneuver,[],1.2);
            testCase.verifyEqual(preview.Revision,current);
        end

        function cachedLocalArcFollowsCurrentBodyButFutureMarkerDoesNot(testCase)
            [snapshot,actual,~]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preview.update(snapshot,actual,[],0);
            line=findall(fig,'Tag','msp-live-actual-lith-local-path');
            marker=findall(fig,'Tag','msp-live-actual-lith-target');
            oldPath=[line.XData;line.YData;line.ZData]; oldTarget=[marker.XData;marker.YData;marker.ZData];
            index=find(string({snapshot.Celestial.Id})=="lith",1); shift=[12000;-3000;7000];
            snapshot.Celestial(index).Position=snapshot.Celestial(index).Position+shift;
            preview.update(snapshot,actual,[],.1);
            testCase.verifyEqual(snapshot.World.Radius*([line.XData;line.YData;line.ZData]-oldPath), ...
                repmat(shift,1,size(oldPath,2)),'AbsTol',1e-7);
            testCase.verifyEqual([marker.XData;marker.YData;marker.ZData],oldTarget);
        end

        function workerGeometryIsPublishedWithoutResamplingTheEncounter(testCase)
            [snapshot,actual,maneuver]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preparedActual=msp.LiveEncounterPreview.computeEncounters(snapshot.World,actual,"actual");
            preparedManeuver=msp.LiveEncounterPreview.computeEncounters(snapshot.World,maneuver,"maneuver");
            testCase.assertNotEmpty(preparedActual); testCase.assertNotEmpty(preparedManeuver);
            payloads={preparedActual,preparedManeuver};
            for channel=1:2
                results=payloads{channel};
                for k=1:numel(results)
                    testCase.verifyEqual(results(k).DisplayGeometry, ...
                        msp.EncounterGeometry.build(snapshot.World,results(k)));
                    % A compact display result need not retain an evaluable
                    % dense trace. Rebuilding on the UI thread would fail.
                    results(k).Trace=rmfield(results(k).Trace,'Segments');
                end
                payloads{channel}=results;
            end
            preview.acceptForecast(snapshot,actual,maneuver,payloads{1},payloads{2});
            preview.updateCached(snapshot,true);
            channels=["actual","maneuver"];
            regions=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t,snapshot.Celestial);
            for channel=1:2
                for result=payloads{channel}
                    path=findall(fig,'Tag',"msp-live-"+channels(channel)+"-"+result.TargetId+"-local-path");
                    geometry=result.DisplayGeometry;
                    center=regions(string({regions.Id})==result.TargetId).Center;
                    testCase.assertNotEmpty(path);
                    testCase.verifyEqual(path.UserData.Times,geometry.Times);
                    testCase.verifyEqual(path.UserData.PhysicalPositions,geometry.Positions);
                    testCase.verifyEqual(snapshot.World.Radius*[path.XData;path.YData;path.ZData], ...
                        center+geometry.RelativePositions,'AbsTol',1e-7);
                    testCase.verifyEqual(path.UserData.RouteIndex,result.RouteIndex);
                end
            end
        end

        function removingANodeClearsOnlyItsChannelImmediately(testCase)
            [snapshot,actual,maneuver]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preview.update(snapshot,actual,maneuver,0);
            preview.update(snapshot,actual,[],.1);
            testCase.verifyNotEmpty(findall(fig,'Tag','msp-live-actual-lith-local-path'));
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-maneuver-lith-local-path'));
            testCase.verifyFalse(any(string({preview.Results.Channel})=="maneuver"));
            testCase.verifyFalse(preview.Pending);
        end

        function lifecycleResetAndNonExecutableFixturesLeaveNoOldArcs(testCase)
            [snapshot,actual,~]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preview.update(snapshot,actual,[],0);
            old=findall(fig,'Tag','msp-live-actual-lith-local-path');
            snapshot.State.stage=3;
            preview.update(snapshot,[],[],.1);
            testCase.verifyFalse(isgraphics(old));
            testCase.verifyEmpty(preview.Results);
            snapshot.State.stage=2; preview.update(snapshot,actual,[],.2);
            testCase.verifyNotEmpty(preview.Results);
            preview.reset(); testCase.verifyEmpty(preview.Results);
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-actual-lith-local-path'));
            snapshot.World.System=rmfield(snapshot.World.System,'Dynamics');
            testCase.verifyEmpty(preview.update(snapshot,actual,[],.3));
            testCase.verifyEmpty(char(preview.LastError));
        end

        function displayEndpointPreventsAHiddenLaterEncounter(testCase)
            [snapshot,actual,~]=testCase.flyby(); [preview,fig]=testCase.renderer();
            actual.DisplayEndTime=100;
            preview.update(snapshot,actual,[],0);
            testCase.verifyEmpty(preview.Results);
            testCase.verifyEmpty(findall(fig,'Tag','msp-live-actual-lith-local-path'));
        end

        function multipleRouteSegmentsKeepSeparatePickTimesAndPhysicalPositions(testCase)
            [snapshot,actual,~]=testCase.flyby(); [preview,fig]=testCase.renderer();
            nodes={struct('Epoch',100,'DeltaVelocity',[0;15;5],'QueueIndex',1), ...
                struct('Epoch',400,'DeltaVelocity',[0;-10;0],'QueueIndex',2)};
            route=msp.ManeuverRoute.build(snapshot,nodes,actual,struct('Horizon',700,'MaxSamples',257));
            preview.update(snapshot,route.ActualTrace,route.Segments,0);
            first=findall(fig,'Tag','msp-live-maneuver-r1-lith-local-path');
            second=findall(fig,'Tag','msp-live-maneuver-r2-lith-local-path');
            testCase.verifyNotEmpty(first); testCase.verifyNotEmpty(second);
            testCase.verifyEqual(first.UserData.Kind,"encounter-route");
            testCase.verifyEqual(first.UserData.RouteIndex,1);
            testCase.verifyEqual(second.UserData.RouteIndex,2);
            testCase.verifyLessThanOrEqual(max(first.UserData.Times),400);
            testCase.verifyEqual(first.UserData.MaxEpoch,400);
            testCase.verifyGreaterThanOrEqual(min(second.UserData.Times),400);
            testCase.verifyEqual(string(first.HitTest),"on");
            testCase.verifyEqual(string(second.PickableParts),"all");
            testCase.verifySize(second.UserData.PhysicalPositions,[3 numel(second.UserData.Times)]);
            displayed=snapshot.World.Radius*[second.XData;second.YData;second.ZData];
            testCase.verifyGreaterThan(max(vecnorm(displayed-second.UserData.PhysicalPositions,2,1)),10000);
            cyan=findall(fig,'Tag','msp-live-actual-lith-local-path');
            testCase.verifyEqual(cyan.UserData.MaxEpoch,100);
            testCase.verifyEqual(string(cyan.HitTest),"off");
        end

        function pendingChangedRouteCannotBePickedWithAnOldQueueIndex(testCase)
            [snapshot,actual,maneuver]=testCase.flyby(); [preview,fig]=testCase.renderer();
            preview.update(snapshot,actual,maneuver,0);
            path=findall(fig,'Tag','msp-live-maneuver-lith-local-path');
            testCase.verifyEqual(string(path.HitTest),"on");
            changed=maneuver; changed.PickMaxEpoch=500;
            preview.update(snapshot,actual,changed,.1);
            testCase.verifyTrue(preview.Pending);
            testCase.verifyEqual(string(path.HitTest),"off");
            testCase.verifyEqual(path.UserData.MaxEpoch,-Inf);
            testCase.verifyTrue(any(isfinite(path.XData)));
            preview.update(snapshot,actual,changed,.6);
            testCase.verifyFalse(preview.Pending);
            testCase.verifyEqual(string(path.HitTest),"on");
            testCase.verifyEqual(path.UserData.MaxEpoch,500);
        end
    end
    methods (Access=private)
        function [preview,fig]=renderer(testCase)
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); group=hgtransform('Parent',ax);
            preview=msp.LiveEncounterPreview(group); testCase.addTeardown(@()delete(preview));
        end
    end
    methods (Static,Access=private)
        function [snapshot,actual,maneuver]=flyby()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            model=msp.Simulation(world); model.loadScenario('orbit'); snapshot=model.snapshot();
            frame=msp.ReferenceFrame.describe(world,0,snapshot.State.r,snapshot.State.v,'lith');
            snapshot.State.r=frame.Center+[-150000;70000;30000];
            snapshot.State.v=frame.CenterVelocity+[300;0;0];
            actual=msp.TrajectoryPredictor.propagate(world,0,snapshot.State.r,snapshot.State.v,1100, ...
                struct('DenseOutput',true));
            maneuver=msp.TrajectoryPredictor.propagate(world,0,snapshot.State.r, ...
                snapshot.State.v+[0;30;10],1100,struct('DenseOutput',true));
        end
    end
end
