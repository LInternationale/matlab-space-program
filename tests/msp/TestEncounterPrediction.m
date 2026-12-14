classdef TestEncounterPrediction < matlab.unittest.TestCase
    %TESTENCOUNTERPREDICTION Moving targets, dense events and insertion costs.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function denseOutputIsOptInAndDoesNotChangePropagation(testCase)
            world=msp.defaultWorld(); r=[world.Radius+65000;0;0];
            v=[0;sqrt(world.Mu/norm(r));0];
            plain=msp.TrajectoryPredictor.propagate(world,0,r,v,300);
            dense=msp.TrajectoryPredictor.propagate(world,0,r,v,300,struct('DenseOutput',true));
            testCase.verifyEmpty(plain.Segments);
            testCase.verifyNotEmpty(dense.Segments);
            testCase.verifyEqual(plain.Positions,dense.Positions);
            testCase.verifyEqual(plain.Velocities,dense.Velocities);
            testCase.verifyEqual(plain.AcceptedSteps,dense.AcceptedSteps);
            testCase.verifyEqual(dense.Segments(1).Coefficients(:,1),[r;v]);
        end

        function eccentricTwoBodyPeriapsisAndCircularizationMatchAnalytic(testCase)
            snapshot=testCase.ellipse(); before=snapshot;
            world=snapshot.World; apo=norm(snapshot.State.r); peri=world.Radius+65000;
            axis=(apo+peri)/2; period=2*pi*sqrt(axis^3/world.Mu);
            result=msp.EncounterPredictor.analyze(snapshot,'home',[],.75*period,struct('Samples',2));
            testCase.verifyTrue(result.HasEncounter);
            testCase.verifyTrue(result.Closest.IsPeriapsis);
            testCase.verifyEqual(result.Closest.Time,period/2,'AbsTol',.02);
            testCase.verifyEqual(result.Closest.Altitude,65000,'AbsTol',1);
            expectedSpeed=sqrt(world.Mu*(2/peri-1/axis));
            expectedDV=expectedSpeed-sqrt(world.Mu/peri);
            testCase.verifyEqual(result.Capture.CircularDeltaV,expectedDV,'AbsTol',.01);
            testCase.verifyEqual(result.Status,"bound");
            testCase.verifyTrue(result.Capture.Usable);
            testCase.verifyEqual(snapshot,before);
        end

        function firstMovingMoonFlybyIsIndependentOfOutputSampling(testCase)
            snapshot=testCase.flyby(); before=snapshot;
            sparse=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100,struct('Samples',2));
            dense=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100,struct('Samples',401));
            testCase.verifyTrue(sparse.HasEncounter);
            testCase.verifyFalse(sparse.StartsInsideSOI);
            testCase.verifyEqual(sparse.Status,"flyby");
            testCase.verifyTrue(sparse.Closest.IsPeriapsis);
            testCase.verifyGreaterThan(sparse.Entry.Time,0);
            testCase.verifyGreaterThan(sparse.Closest.Time,sparse.Entry.Time);
            testCase.verifyGreaterThan(sparse.Exit.Time,sparse.Closest.Time);
            testCase.verifyEqual(sparse.Entry.Distance,sparse.SOIRadius,'AbsTol',2);
            testCase.verifyEqual(sparse.Exit.Distance,sparse.SOIRadius,'AbsTol',2);
            testCase.verifyEqual(sparse.Closest.Time,dense.Closest.Time,'AbsTol',1e-8);
            testCase.verifyEqual(sparse.Closest.Altitude,dense.Closest.Altitude,'AbsTol',1e-8);
            testCase.verifyEqual(sparse.Entry.Time,dense.Entry.Time,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot,before);
        end

        function targetPositionAndEnergyUseTheEncounterEpoch(testCase)
            snapshot=testCase.flyby(); result=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
            region=msp.ReferenceFrame.describe(snapshot.World,result.Closest.Time, ...
                result.Closest.Position,result.Closest.Velocity,'lith');
            testCase.verifyEqual(result.Closest.TargetPosition,region.Center,'AbsTol',1e-8);
            testCase.verifyEqual(result.Closest.RelativeVelocity,region.Velocity,'AbsTol',1e-8);
            testCase.verifyEqual(result.Closest.Energy,dot(region.Velocity,region.Velocity)/2- ...
                region.World.Mu/norm(region.Position),'AbsTol',1e-8);
            testCase.verifyGreaterThan(norm(result.Closest.TargetPosition- ...
                result.TargetPositions(:,1)),10000);
            testCase.verifyEqual(size(result.TargetPositions),size(result.Positions));
        end

        function insertionVectorProducesCircularOsculatingOrbit(testCase)
            snapshot=testCase.flyby(); result=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
            testCase.verifyTrue(result.Capture.Usable);
            r=result.Closest.RelativePosition;
            v=result.Closest.RelativeVelocity+result.Capture.DeltaVelocity;
            body=snapshot.World.System.Bodies(string({snapshot.World.System.Bodies.Id})=="lith"); radius=norm(r);
            testCase.verifyEqual(norm(v),sqrt(body.Mu/radius),'AbsTol',1e-8);
            testCase.verifyEqual(dot(r/radius,v),0,'AbsTol',1e-8);
            testCase.verifyEqual(dot(v,v)/2-body.Mu/radius,-body.Mu/(2*radius),'AbsTol',1e-8);
            testCase.verifyLessThan(result.Capture.ThresholdDeltaV,result.Capture.BoundDeltaV);
            testCase.verifyLessThanOrEqual(result.Capture.BoundDeltaV,result.Capture.CircularDeltaV);
        end

        function approachEndpointCannotOfferCapture(testCase)
            snapshot=testCase.flyby(); result=msp.EncounterPredictor.analyze(snapshot,'lith',[],250);
            testCase.verifyTrue(result.HasEncounter);
            testCase.verifyFalse(result.Closest.IsPeriapsis);
            testCase.verifyEqual(result.Status,"approach");
            testCase.verifyFalse(result.Capture.Usable);
            testCase.verifyNotEmpty(char(result.Capture.Reason));
        end

        function movingTargetImpactIsNotCalledCapture(testCase)
            snapshot=testCase.flyby(); frame=msp.ReferenceFrame.describe(snapshot.World,0, ...
                snapshot.State.r,snapshot.State.v,'lith');
            snapshot.State.r=frame.Center+[frame.World.Radius+10000;0;0];
            snapshot.State.v=frame.CenterVelocity+[-500;0;0];
            result=msp.EncounterPredictor.analyze(snapshot,'lith',[],100);
            testCase.verifyEqual(result.Status,"impact");
            testCase.verifyEqual(result.TerminalEvent.BodyId,"lith");
            testCase.verifyFalse(result.Capture.Usable);
            testCase.verifyEqual(result.Closest.Altitude,0,'AbsTol',2);
        end

        function hypotheticalBurnChangesOnlyThePrediction(testCase)
            snapshot=testCase.flyby(); before=snapshot;
            plan=struct('Epoch',100,'DeltaVelocity',[0;30;10]);
            result=msp.EncounterPredictor.analyze(snapshot,'lith',plan,1100);
            coast=msp.TrajectoryPredictor.propagate(snapshot.World,0,snapshot.State.r,snapshot.State.v,100);
            index=find(abs(result.Times-100)<1e-9,1);
            testCase.verifyTrue(result.PlanApplied);
            testCase.verifyEqual(result.Velocities(:,index),coast.EndVelocity+plan.DeltaVelocity,'AbsTol',1e-8);
            testCase.verifyEqual(snapshot,before);
            plain=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
            testCase.verifyGreaterThan(abs(result.Closest.Altitude-plain.Closest.Altitude),1000);
        end

        function invalidRequestsLeaveTheSnapshotUntouched(testCase)
            snapshot=testCase.flyby(); before=snapshot;
            testCase.verifyError(@()msp.EncounterPredictor.analyze(snapshot,'unknown'), 'msp:InvalidEncounter');
            testCase.verifyError(@()msp.EncounterPredictor.analyze(snapshot,'lith',[],NaN), 'msp:InvalidEncounter');
            plan=struct('Epoch',-1,'DeltaVelocity',[0;0;0]);
            testCase.verifyError(@()msp.EncounterPredictor.analyze(snapshot,'lith',plan,1000), 'msp:InvalidEncounter');
            testCase.verifyEqual(snapshot,before);
        end

        function reusableTraceMatchesTheStandalonePrediction(testCase)
            snapshot=testCase.flyby(); expected=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
            result=msp.EncounterPredictor.analyzeTrace(snapshot.World,0,expected.Trace,'lith');
            testCase.verifyEqual(result,expected);
            missing=rmfield(expected.Trace,'Segments');
            testCase.verifyError(@()msp.EncounterPredictor.analyzeTrace(snapshot.World,0,missing,'lith'), ...
                'msp:InvalidEncounter');
        end

        function displayPeriodCapsDenseEventsAndIgnoresLaterBoundaries(testCase)
            snapshot=testCase.flyby(); full=msp.EncounterPredictor.analyze(snapshot,'lith',[],1100);
            trace=full.Trace; trace.DisplayEndTime=250;
            trace.Event=struct('BodyId',"lith",'BodyName',"LITH",'Kind',"surface",'Time',1000, ...
                'Position',zeros(3,1),'Velocity',zeros(3,1));
            before=trace;
            result=msp.EncounterPredictor.analyzeTrace(snapshot.World,0,trace,'lith');
            testCase.verifyEqual(result.EndTime,250);
            testCase.verifyEqual(result.Times(end),250);
            testCase.verifyEqual(result.TerminalEvent.Kind,"none");
            testCase.verifyTrue(result.HasEncounter);
            testCase.verifyFalse(result.Closest.IsPeriapsis);
            testCase.verifyFalse(result.Exit.Valid);
            testCase.verifyEqual(result.Status,"approach");
            testCase.verifyLessThanOrEqual(max([result.Trace.Segments.Time]+ ...
                [result.Trace.Segments.Step].*[result.Trace.Segments.Fraction]),250+1e-10);
            testCase.verifyEqual(trace,before);
        end

        function periapsisImpulseUsesThePostBurnVelocityLimit(testCase)
            % Two short, continuous-position dense segments meet exactly at
            % periapsis. A tangential impulse changes a flyby into a bound
            % ellipse there; the shared-epoch sample uses the right limit.
            world=msp.defaultWorld(); radius=world.Radius+65000;
            acceleration=world.Mu/radius^2; circular=sqrt(world.Mu/radius);
            incoming=1.6*circular; outgoing=1.1*circular;
            left=zeros(6,5); right=left;
            left(:,1)=[radius-acceleration/2;-incoming;0;acceleration;incoming;0];
            left(:,2)=[acceleration;incoming;0;-acceleration;0;0];
            left(1,3)=-acceleration/2;
            right(:,1)=[radius;0;0;0;outgoing;0];
            right(:,2)=[0;outgoing;0;-acceleration;0;0];
            right(1,3)=-acceleration/2;
            segments=[struct('Time',0,'Step',1,'Fraction',1,'Coefficients',left), ...
                struct('Time',1,'Step',1,'Fraction',1,'Coefficients',right)];
            final=sum(right,2);
            trace=struct('Times',[0 1 2],'Positions',[left(1:3,1),right(1:3,1),final(1:3)], ...
                'Velocities',[left(4:6,1),right(4:6,1),final(4:6)], ...
                'Segments',segments,'EndTime',2,'EndPosition',final(1:3),'EndVelocity',final(4:6), ...
                'Event',struct('Kind',"none",'BodyId',"",'BodyName',"",'Time',NaN));
            result=msp.EncounterPredictor.analyzeTrace(world,0,trace,'home');
            testCase.verifyTrue(result.Closest.IsPeriapsis);
            testCase.verifyEqual(result.Closest.Time,1,'AbsTol',1e-5);
            testCase.verifyEqual(result.Closest.Speed,outgoing,'AbsTol',1e-5);
            testCase.verifyLessThan(result.Closest.Energy,0);
            testCase.verifyEqual(result.Status,"bound");
        end
    end
    methods (Static,Access=private)
        function snapshot=ellipse()
            model=msp.Simulation(); model.loadScenario('orbit'); snapshot=model.snapshot();
            apo=snapshot.World.Radius+180000; peri=snapshot.World.Radius+65000;
            snapshot.State.r=[apo;0;0];
            snapshot.State.v=[0;sqrt(snapshot.World.Mu*(2/apo-2/(apo+peri)));0];
        end

        function snapshot=flyby()
            world=msp.WorldDefinition.flightWorld(loadTestSystem());
            model=msp.Simulation(world); model.loadScenario('orbit'); snapshot=model.snapshot();
            frame=msp.ReferenceFrame.describe(world,0,snapshot.State.r,snapshot.State.v,'lith');
            snapshot.State.r=frame.Center+[-150000;70000;30000];
            snapshot.State.v=frame.CenterVelocity+[300;0;0];
            snapshot.State.throttle=0; snapshot.State.sas="manual";
        end
    end
end
