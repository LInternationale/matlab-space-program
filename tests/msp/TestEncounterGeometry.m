classdef TestEncounterGeometry < matlab.unittest.TestCase
    %TESTENCOUNTERGEOMETRY Dense SOI arc and moving-target display coordinates.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function denseArcSurvivesAnEncounterBetweenDisplaySamples(testCase)
            [world,result]=testCase.flyby(); before=result;
            testCase.verifyFalse(any(result.Times>=result.Entry.Time & result.Times<=result.Exit.Time));
            geometry=msp.EncounterGeometry.build(world,result);
            testCase.verifyGreaterThan(numel(geometry.Times),10);
            testCase.verifyLessThanOrEqual(numel(geometry.Times),401);
            testCase.verifyEqual(geometry.Times(1),result.Entry.Time);
            testCase.verifyEqual(geometry.Times(end),result.Exit.Time);
            for event=[result.Entry result.Closest result.Exit]
                index=find(geometry.Times==event.Time,1);
                testCase.verifyNotEmpty(index);
                testCase.verifyEqual(geometry.Positions(:,index),event.Position,'AbsTol',1e-8);
                testCase.verifyEqual(geometry.TargetPositions(:,index),event.TargetPosition,'AbsTol',1e-8);
            end
            testCase.verifyLessThanOrEqual(max(vecnorm(geometry.RelativePositions,2,1)),result.SOIRadius+.5);
            testCase.verifyEqual(result,before);
        end

        function bodyRelativeArcUsesTheTargetAtEachFutureEpoch(testCase)
            [world,result]=testCase.flyby(); geometry=msp.EncounterGeometry.build(world,result);
            testCase.verifyEqual(geometry.RelativePositions,geometry.Positions-geometry.TargetPositions,'AbsTol',1e-8);
            current=msp.ReferenceFrame.describe(world,result.SourceEpoch,result.Positions(:,1), ...
                result.Velocities(:,1),result.TargetId);
            attached=current.Center+geometry.RelativePositions;
            testCase.verifyEqual(vecnorm(attached-current.Center,2,1), ...
                vecnorm(geometry.RelativePositions,2,1),'AbsTol',1e-8);
            testCase.verifyGreaterThan(norm(attached(:,end)-geometry.Positions(:,end)),10000);
            sample=round(numel(geometry.Times)/2);
            future=msp.ReferenceFrame.describe(world,geometry.Times(sample),geometry.Positions(:,sample), ...
                zeros(3,1),result.TargetId);
            testCase.verifyEqual(geometry.TargetPositions(:,sample),future.Center,'AbsTol',1e-8);
        end

        function subsequentVisitsAreNotJoinedToTheFirstArc(testCase)
            [world,result]=testCase.flyby(); baseline=msp.EncounterGeometry.build(world,result);
            later=result.Trace.Segments;
            for k=1:numel(later), later(k).Time=later(k).Time+2000; end
            result.Trace.Segments=[result.Trace.Segments later];
            result.EndTime=result.EndTime+2000;
            extra=result.Exit; extra.Time=extra.Time+2000;
            result.Exits=[result.Exits extra];
            geometry=msp.EncounterGeometry.build(world,result);
            testCase.verifyEqual(geometry,baseline);
            testCase.verifyLessThanOrEqual(max(geometry.Times),result.Exit.Time);
        end

        function outsideSOIPointsCannotLeakIntoTheLocalArc(testCase)
            [world,result]=testCase.flyby();
            result.Closest.Position=result.Closest.TargetPosition+[2*result.SOIRadius;0;0];
            geometry=msp.EncounterGeometry.build(world,result);
            testCase.verifyFalse(any(geometry.Times==result.Closest.Time));
            testCase.verifyLessThanOrEqual(max(vecnorm(geometry.RelativePositions,2,1)),result.SOIRadius+.5);
        end

        function boundArcKeepsExactPeriapsisWithinThePointBudget(testCase)
            model=msp.Simulation(); model.loadScenario('orbit'); snapshot=model.snapshot();
            world=snapshot.World; apo=world.Radius+180000; peri=world.Radius+65000;
            snapshot.State.r=[apo;0;0];
            snapshot.State.v=[0;sqrt(world.Mu*(2/apo-2/(apo+peri)));0];
            result=msp.EncounterPredictor.analyze(snapshot,'home',[],21600,struct('Samples',2));
            geometry=msp.EncounterGeometry.build(world,result);
            testCase.verifyTrue(result.StartsInsideSOI);
            testCase.verifyFalse(result.Exit.Valid);
            testCase.verifyLessThanOrEqual(numel(geometry.Times),401);
            testCase.verifyEqual(geometry.Times(1),result.SourceEpoch);
            testCase.verifyEqual(geometry.Times(end),result.EndTime);
            testCase.verifyTrue(any(geometry.Times==result.Closest.Time));
            testCase.verifyEqual(geometry.RelativePositions,geometry.Positions);
            testCase.verifyEqual(geometry.TargetPositions,zeros(size(geometry.Positions)));
        end

        function missesReturnNoLocalOrbit(testCase)
            world=msp.defaultWorld();
            geometry=msp.EncounterGeometry.build(world,struct('HasEncounter',false));
            testCase.verifySize(geometry.Positions,[3 0]);
            testCase.verifySize(geometry.TargetPositions,[3 0]);
            testCase.verifySize(geometry.RelativePositions,[3 0]);
            testCase.verifyEmpty(geometry.Times);
            testCase.verifyEqual(msp.EncounterGeometry.build(world,[]),geometry);
        end
    end
    methods (Static,Access=private)
        function [world,result]=flyby()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            model=msp.Simulation(world); model.loadScenario('orbit'); snapshot=model.snapshot();
            frame=msp.ReferenceFrame.describe(world,0,snapshot.State.r,snapshot.State.v,'lith');
            snapshot.State.r=frame.Center+[-150000;70000;30000];
            snapshot.State.v=frame.CenterVelocity+[300;0;0];
            snapshot.State.throttle=0; snapshot.State.sas="manual";
            result=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100,struct('Samples',2));
        end
    end
end
