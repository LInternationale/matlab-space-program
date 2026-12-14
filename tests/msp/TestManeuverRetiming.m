classdef TestManeuverRetiming < matlab.unittest.TestCase
    %TESTMANEUVERRETIMING Node epochs and frames are independent of the flight.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function movingAnUnburnedNodeKeepsLocalComponents(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            guide=msp.ManeuverGuidance(); components=[80;20;-15];
            snapshot=sim.snapshot(); original=sim.exportState();
            guide.build(snapshot,30,components); old=guide.Plan;
            guide.retime(snapshot,snapshot.State.t+180);
            plan=guide.Plan;
            [position,velocity]=msp.ManeuverPlanner.propagate(snapshot.State.r, ...
                snapshot.State.v,snapshot.World.Mu,180);
            testCase.verifyEqual(plan.Epoch,snapshot.State.t+180);
            testCase.verifyEqual(plan.Position,position,'AbsTol',1e-6);
            testCase.verifyEqual(plan.PreVelocity,velocity,'AbsTol',1e-8);
            testCase.verifyEqual(plan.Components,components);
            testCase.verifyEqual(plan.DeltaVelocity,plan.Basis*components,'AbsTol',1e-10);
            testCase.verifyGreaterThan(norm(plan.DeltaVelocity-old.DeltaVelocity),1);
            testCase.verifyEqual(sim.exportState(),original);
        end

        function retimingUsesAbsoluteEpochFromCurrentFlightState(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            guide=msp.ManeuverGuidance(); guide.build(sim.snapshot(),30,[25;0;5]);
            sim.step(10,struct('throttle',0,'sas','manual'));
            snapshot=sim.snapshot(); before=sim.exportState();
            guide.retime(snapshot,180);
            position=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v, ...
                snapshot.World.Mu,180-snapshot.State.t);
            testCase.verifyEqual(guide.Plan.Epoch,180);
            testCase.verifyEqual(guide.Plan.SourceEpoch,snapshot.State.t);
            testCase.verifyEqual(guide.Plan.Position,position,'AbsTol',1e-6);
            testCase.verifyEqual(sim.exportState(),before);
        end

        function invalidRetimingPreservesPlanAndGuidanceAtomically(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            guide=msp.ManeuverGuidance(); guide.build(snapshot,30,[25;0;5]);
            guide.markDraft(); plan=guide.Plan; baseline=guide.Baseline;
            testCase.verifyError(@()guide.retime(snapshot,NaN),'msp:InvalidManeuver');
            testCase.verifyError(@()guide.retime(snapshot,snapshot.State.t-1),'msp:PlanUnavailable');
            testCase.verifyError(@()guide.retime(snapshot,snapshot.State.t+msp.ManeuverPlanner.MaximumDelay+1),'msp:InvalidManeuver');
            changed=snapshot; changed.State.stage=3;
            testCase.verifyError(@()guide.retime(changed,90),'msp:PlanUnavailable');
            changed=snapshot; changed.State.engineDeltaV=[NaN;0;0];
            testCase.verifyError(@()guide.retime(changed,90),'msp:InvalidManeuverState');
            testCase.verifyEqual(guide.Plan,plan);
            testCase.verifyEqual(guide.Baseline,baseline);
            testCase.verifyTrue(guide.Dirty);
        end

        function repeatedRetimingAfterPartialBurnKeepsRemainingInertialImpulse(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            guide=msp.ManeuverGuidance(); guide.build(sim.snapshot(),60,[100;15;20]);
            snapshot=sim.snapshot();
            snapshot.State.engineDeltaV=guide.Baseline+.25*guide.Plan.DeltaVelocity;
            expected=.75*guide.Plan.DeltaVelocity; physical=snapshot;
            for epoch=[90 180]
                guide.retime(snapshot,epoch);
                vm=guide.describe(snapshot);
                testCase.verifyEqual(guide.Plan.DeltaVelocity,expected,'AbsTol',1e-9);
                testCase.verifyEqual(guide.Plan.Components,guide.Plan.Basis'*expected,'AbsTol',1e-9);
                testCase.verifyEqual(vm.RemainingVector,expected,'AbsTol',1e-9);
                testCase.verifyEqual(vm.DeliveredDV,0,'AbsTol',1e-9);
                testCase.verifyEqual(guide.Baseline,snapshot.State.engineDeltaV);
            end
            testCase.verifyEqual(snapshot,physical);
        end

        function completedBurnDoesNotReappearWhenNodeMoves(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            guide=msp.ManeuverGuidance(); guide.build(sim.snapshot(),60,[100;15;20]);
            snapshot=sim.snapshot(); snapshot.State.engineDeltaV=guide.Baseline+guide.Plan.DeltaVelocity;
            guide.retime(snapshot,120);
            vm=guide.describe(snapshot);
            testCase.verifyEqual(vm.Phase,"complete");
            testCase.verifyEqual(vm.RemainingDV,0,'AbsTol',1e-9);
            testCase.verifyEqual(guide.Plan.DeltaVelocity,zeros(3,1),'AbsTol',1e-9);
        end

        function aTwoHourNodeRemainsOnTheChronologicalCoast(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            guide=msp.ManeuverGuidance(); guide.build(snapshot,30,[20;0;0]);
            guide.retime(snapshot,snapshot.State.t+7200);
            plan=guide.Plan;
            expected=msp.ManeuverPlanner.propagate(snapshot.State.r,snapshot.State.v,snapshot.World.Mu,7200);
            testCase.verifyEqual(plan.Epoch,snapshot.State.t+7200);
            testCase.verifyEqual(plan.CoastTimes(end),plan.Epoch);
            testCase.verifyEqual(plan.Position,expected,'AbsTol',1e-6);
            testCase.verifyEqual(plan.CoastPath(:,end),expected,'AbsTol',1e-6);
            testCase.verifyEqual(plan.Components,[20;0;0]);
        end

        function analyticBoundaryTimeHandlesRadialEscapeEnergy(testCase)
            mu=6e11; radius=300000; boundary=250000;
            r=[radius;0;0]; inward=[-sqrt(2*mu/radius);0;0];
            expected=sqrt(2)/(3*sqrt(mu))*(radius^1.5-boundary^1.5);
            testCase.verifyEqual(msp.ManeuverPlanner.boundaryTime(r,inward,mu,boundary),expected,'AbsTol',1e-10);
            testCase.verifyEqual(msp.ManeuverPlanner.boundaryTime(r,-inward,mu,boundary),Inf);
        end

        function legacyPathTimesMatchTheActuallyPropagatedOrbit(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            for impulse={[80;20;30],[-400;0;0],[1000;0;0]}
                plan=msp.ManeuverPlanner.create(snapshot,90,impulse{1});
                testCase.verifyEqual(size(plan.CoastTimes,2),size(plan.CoastPath,2));
                testCase.verifyEqual(size(plan.PlannedTimes,2),size(plan.PlannedPath,2));
                testCase.verifyEqual(plan.CoastTimes([1 end]),[snapshot.State.t plan.Epoch]);
                testCase.verifyGreaterThanOrEqual(min(diff(plan.PlannedTimes)),0);
                for k=[1 81 161 241 321]
                    position=msp.ManeuverPlanner.propagate(plan.Position, ...
                        plan.PreVelocity+plan.DeltaVelocity,snapshot.World.Mu,plan.PlannedTimes(k)-plan.Epoch);
                    testCase.verifyEqual(plan.PlannedPath(:,k),position,'AbsTol',.01);
                end
            end
        end

        function moonNodeUsesMoonRelativeVelocityAndApsides(testCase)
            [snapshot,moon]=testCase.moonSnapshot(); physical=snapshot;
            components=[10;3;6]; plan=msp.ManeuverPlanner.create(snapshot,20,components);
            reference=msp.ReferenceFrame.describe(snapshot.World,plan.Epoch,plan.Position, ...
                plan.PreVelocity,moon.Id);
            [basis,valid]=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
            expected=msp.ManeuverPlanner.elements(reference.Position,reference.Velocity,moon.Mu,moon.Radius);
            expectedAfter=msp.ManeuverPlanner.elements(reference.Position, ...
                reference.Velocity+basis*components,moon.Mu,moon.Radius);
            testCase.verifyTrue(all(valid));
            testCase.verifyEqual(plan.ReferenceBodyId,moon.Id);
            testCase.verifyEqual(plan.ReferenceBodyName,moon.Name);
            testCase.verifyEqual(plan.Basis,basis,'AbsTol',1e-12);
            testCase.verifyEqual(plan.Before,expected);
            testCase.verifyEqual(plan.After,expectedAfter);
            testCase.verifyEqual(snapshot,physical);
        end

        function nodeReferenceFollowsAnEncounterAheadOfTheCurrentReference(testCase)
            [snapshot,moon]=testCase.moonSnapshot();
            snapshot.State.r=moon.InitialPosition+[330000;0;0];
            snapshot.State.v=moon.InitialVelocity+[-2000;150;0];
            snapshot.State.referenceBodyId=string(snapshot.World.BodyId);
            initial=msp.ReferenceFrame.select(snapshot.World,0,snapshot.State.r,snapshot.State.referenceBodyId);
            testCase.verifyEqual(initial,string(snapshot.World.BodyId));
            plan=msp.ManeuverPlanner.create(snapshot,100,[0;0;0]);
            testCase.verifyEqual(plan.ReferenceBodyId,moon.Id);
            reference=msp.ReferenceFrame.describe(snapshot.World,plan.Epoch,plan.Position,plan.PreVelocity,moon.Id);
            expected=msp.NavigationFrame.basis(reference.Position,reference.Velocity);
            testCase.verifyEqual(plan.Basis,expected,'AbsTol',1e-12);
        end

        function referenceSwitchDoesNotRotateAnExistingBurnTarget(testCase)
            [snapshot,moon]=testCase.moonSnapshot();
            guide=msp.ManeuverGuidance(); guide.build(snapshot,20,[10;3;6]);
            delta=guide.Plan.DeltaVelocity; snapshot.State.referenceBodyId=string(snapshot.World.BodyId);
            vm=guide.describe(snapshot);
            testCase.verifyEqual(vm.ReferenceName,moon.Name);
            testCase.verifyEqual(vm.RemainingVector,delta,'AbsTol',1e-12);
            testCase.verifyEqual(vm.TargetDirection,delta/norm(delta),'AbsTol',1e-12);
            testCase.verifyNotEqual(vm.Phase,"invalid");
        end
    end

    methods (Static,Access=private)
        function [snapshot,moon]=moonSnapshot()
            system=loadTestSystem(); system.Bodies=system.Bodies(1);
            system.Id="retiming-test";
            system.Dynamics.Ephemeris="nbody"; system.Dynamics.SpacecraftGravity="nbody";
            system.Bodies(1).InitialPosition=zeros(3,1);
            system.Bodies(1).InitialVelocity=zeros(3,1); system.Bodies(1).ParentId="";
            moon=system.Bodies(1); moon.Id="node-moon"; moon.Name="机动试验卫星";
            moon.ParentId=system.Bodies(1).Id; moon.Kind="moon"; moon.Radius=10000; moon.Mu=5e10;
            moon.InitialPosition=[700000;0;0];
            moon.InitialVelocity=[0;sqrt((system.Bodies(1).Mu+moon.Mu)/700000);0];
            moon.Atmosphere.Height=0; moon.Atmosphere.SeaLevelDensity=0;
            moon.Gravity.ReferenceRadius=moon.Radius;
            moon.Surface.AlbedoTexture=""; moon.Surface.SurfaceMask=""; moon.Surface.Fallback="solid";
            system.Bodies(2)=moon; world=msp.WorldDefinition.flightWorld(system);
            sim=msp.Simulation(world); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            snapshot.State.r=moon.InitialPosition+[0;0;30000];
            snapshot.State.v=moon.InitialVelocity+[sqrt(moon.Mu/30000);0;0];
            snapshot.State.referenceBodyId=moon.Id;
        end
    end
end
