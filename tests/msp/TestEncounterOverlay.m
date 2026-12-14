classdef TestEncounterOverlay < matlab.unittest.TestCase
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function dashedArcUsesCurrentTargetWhileFutureMarkersKeepTheirEpoch(testCase)
            [snapshot,result]=testCase.flyby();
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); group=hgtransform('Parent',ax);
            overlay=msp.EncounterOverlay(group); overlay.setEncounter(result);
            original=snapshot; overlay.update(snapshot);
            local=findall(fig,'Tag','msp-encounter-local-path');
            future=findall(fig,'Tag','msp-encounter-target');
            closest=findall(fig,'Tag','msp-encounter-closest');
            geometry=msp.EncounterGeometry.build(snapshot.World,result);
            regions=msp.ReferenceFrame.regions(snapshot.World,snapshot.State.t,snapshot.Celestial);
            center=regions(string({regions.Id})==result.TargetId).Center;
            radius=snapshot.World.Radius;
            testCase.verifyEqual(radius*[local.XData;local.YData;local.ZData], ...
                center+geometry.RelativePositions,'AbsTol',1e-8);
            testCase.verifyEqual(string(local.LineStyle),"--");
            testCase.verifyEqual(string(local.HitTest),"off");
            testCase.verifyEqual(radius*[future.XData;future.YData;future.ZData], ...
                result.Closest.TargetPosition,'AbsTol',1e-8);
            testCase.verifyEqual(radius*[closest.XData;closest.YData;closest.ZData], ...
                result.Closest.Position,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot,original);
            before=[local.XData;local.YData;local.ZData];
            shift=[10000;-20000;3000];
            index=find(string({snapshot.Celestial.Id})==result.TargetId,1);
            snapshot.Celestial(index).Position=snapshot.Celestial(index).Position+shift;
            overlay.update(snapshot);
            testCase.verifyEqual(radius*([local.XData;local.YData;local.ZData]-before), ...
                repmat(shift,1,size(before,2)),'AbsTol',1e-7);
            testCase.verifyEqual(radius*[future.XData;future.YData;future.ZData], ...
                result.Closest.TargetPosition,'AbsTol',1e-8);
            overlay.setEncounter([]);
            testCase.verifyEqual(string(findall(fig,'Tag','msp-encounter-preview').Visible),"off");
            testCase.verifyTrue(all(isnan(local.XData)));
        end
        function dashedArcCanBePickedByPixelsWithoutItsNativeHitHandle(testCase)
            [snapshot,result]=testCase.flyby();
            result.RouteIndex=2; result.PickChannel="maneuver";
            result.PickMinEpoch=result.SourceEpoch; result.PickMaxEpoch=result.EndTime;
            fig=uifigure('Visible','off'); testCase.addTeardown(@()delete(fig));
            ax=uiaxes(fig); group=hgtransform('Parent',ax);
            overlay=msp.EncounterOverlay(group,struct('Clickable',true)); overlay.setEncounter(result);
            overlay.update(snapshot);
            local=findall(fig,'Tag','msp-encounter-local-path'); data=local.UserData;
            points=[local.XData;local.YData;local.ZData];
            center=mean(points,2); camera=struct('Position',(center+[0;0;6])', ...
                'Target',center','UpVector',[0 1 0],'ViewAngle',60); viewport=[0 0 800 600];
            index=round(numel(data.Times)/2);
            pixel=msp.OrbitPicking.project(points(:,index),camera,viewport);
            [epoch,hit,route,distance]=overlay.pickRoute(pixel,camera,viewport,snapshot.State.t,1);
            testCase.verifyTrue(hit); testCase.verifyEqual(route,2);
            testCase.verifyEqual(epoch,data.Times(index),'AbsTol',1e-6);
            testCase.verifyLessThan(distance,1e-8);
            testCase.verifyGreaterThan(norm(points(:,index)*snapshot.World.Radius-data.PhysicalPositions(:,index)),10000);
            overlay.setPickEnabled(false);
            testCase.verifyEqual(string(local.HitTest),"off");
            testCase.verifyEqual(string(local.PickableParts),"none");
            [~,hit]=overlay.pickRoute(pixel,camera,viewport,snapshot.State.t,1);
            testCase.verifyFalse(hit,'A cached but stale local arc remained selectable.');
            overlay.setPickEnabled(true); overlay.setEncounter(result);
            [~,hit]=overlay.pickRoute(pixel,camera,viewport,snapshot.State.t,1);
            testCase.verifyFalse(hit,'New result metadata was paired with old display coordinates.');
            overlay.update(snapshot);
            [~,hit]=overlay.pickRoute(pixel,camera,viewport,data.Times(end)+1,1);
            testCase.verifyFalse(hit,'Elapsed local arcs remained selectable.');
        end

    end
    methods (Static,Access=private)
        function [snapshot,result]=flyby()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            model=msp.Simulation(world); model.loadScenario('orbit'); snapshot=model.snapshot();
            frame=msp.ReferenceFrame.describe(world,0,snapshot.State.r,snapshot.State.v,'lith');
            snapshot.State.r=frame.Center+[-150000;70000;30000];
            snapshot.State.v=frame.CenterVelocity+[300;0;0];
            result=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
        end
    end
end
