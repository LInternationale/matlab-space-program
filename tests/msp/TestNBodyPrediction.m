classdef TestNBodyPrediction < matlab.unittest.TestCase
    %TESTNBODYPREDICTION Shared forces, encounter timing and read-only plans.
    methods (TestClassSetup)
        function projectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end

    methods (Test)
        function oneBodyLimitMatchesUniversalPropagation(testCase)
            world=testCase.world(false);
            r=[world.Radius+65000;0;0]; v=[80;sqrt(world.Mu/norm(r));120];
            trace=msp.TrajectoryPredictor.propagate(world,17,r,v,700);
            [expectedR,expectedV]=msp.ManeuverPlanner.propagate(r,v,world.Mu,700);
            testCase.verifyEqual(trace.EndPosition,expectedR,'AbsTol',1);
            testCase.verifyEqual(trace.EndVelocity,expectedV,'AbsTol',.01);
            testCase.verifyEqual(trace.Event.Kind,"none");
            testCase.verifyEqual(trace.Times([1 end]),[17 717]);
        end

        function plotSampleCountDoesNotChangeIntegratedEndpoint(testCase)
            world=testCase.world(true); r=[315000;0;0]; v=[0;sqrt(world.Mu/norm(r));0];
            dense=msp.TrajectoryPredictor.propagate(world,0,r,v,180,struct('Samples',321));
            sparse=msp.TrajectoryPredictor.propagate(world,0,r,v,180,struct('Samples',2));
            testCase.verifyEqual(dense.EndPosition,sparse.EndPosition);
            testCase.verifyEqual(dense.EndVelocity,sparse.EndVelocity);
            testCase.verifyEqual(dense.AcceptedSteps,sparse.AcceptedSteps);
            testCase.verifySize(sparse.Positions,[3 2]);
        end

        function movingThirdBodyBendsTheCoast(testCase)
            world=testCase.world(true); before=world;
            r=[315000;0;0]; v=[0;sqrt(world.Mu/norm(r));0];
            numerical=msp.TrajectoryPredictor.propagate(world,0,r,v,180);
            central=msp.ManeuverPlanner.propagate(r,v,world.Mu,180);
            testCase.verifyGreaterThan(norm(numerical.EndPosition-central),100);
            testCase.verifyEqual(world,before);
            testCase.verifyEqual(numerical.Event.Kind,"none");
        end

        function numericalCoastAgreesWithActualFlight(testCase)
            world=testCase.world(true); sim=msp.Simulation(world); sim.loadScenario('orbit');
            initial=sim.exportState();
            trace=msp.TrajectoryPredictor.propagate(world,sim.State.t,sim.State.r,sim.State.v,60);
            testCase.verifyEqual(sim.exportState(),initial);
            sim.step(60,struct('throttle',0,'sas','manual'));
            testCase.verifyEqual(sim.State.r,trace.EndPosition,'AbsTol',2);
            testCase.verifyEqual(sim.State.v,trace.EndVelocity,'AbsTol',.05);
        end

        function atmospherePassCannotHideBetweenTwoOutputSamples(testCase)
            world=testCase.world(false); apo=world.Radius+120000; peri=world.Radius+20000;
            axis=(apo+peri)/2; period=2*pi*sqrt(axis^3/world.Mu);
            r=[apo;0;0]; v=[0;sqrt(world.Mu*(2/apo-1/axis));0];
            trace=msp.TrajectoryPredictor.propagate(world,0,r,v,period,struct('Samples',2));
            testCase.verifyEqual(trace.Event.Kind,"atmosphere");
            testCase.verifyLessThan(trace.EndTime,period/2);
            testCase.verifyEqual(norm(trace.EndPosition),world.Radius+world.AtmosphereHeight,'AbsTol',1);
            sim=msp.Simulation(world); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            snapshot.State.r=r; snapshot.State.v=v;
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,period,[0;0;0]),'msp:PlanUnavailable');
        end

        function collisionUsesMovingMoonRatherThanItsEpochPosition(testCase)
            world=testCase.world(true); states=msp.CelestialEphemeris.stateAt(world.System,0);
            center=states(2).Position-states(1).Position;
            speed=states(2).Velocity-states(1).Velocity;
            r=center+[20000;0;0]; v=speed+[-1000;0;0];
            trace=msp.TrajectoryPredictor.propagate(world,0,r,v,30,struct('Samples',2));
            testCase.verifyEqual(trace.Event.BodyId,"perturber");
            testCase.verifyEqual(trace.Event.Kind,"surface");
            testCase.verifyGreaterThan(trace.EndTime,0);
            testCase.verifyLessThan(trace.EndTime,20);
            contact=msp.CelestialEphemeris.stateAt(world.System,trace.EndTime);
            centerAtContact=contact(2).Position-contact(1).Position;
            testCase.verifyGreaterThan(norm(centerAtContact-center),1000);
            testCase.verifyEqual(norm(trace.EndPosition-centerAtContact),world.System.Bodies(2).Radius,'AbsTol',2);
        end

        function initialForeignAtmosphereDisablesPlanning(testCase)
            world=testCase.world(true); system=world.System;
            system.Bodies(2).Atmosphere.Height=8000;
            system.Bodies(2).Atmosphere.SeaLevelDensity=.1;
            world=msp.WorldDefinition.flightWorld(system);
            sim=msp.Simulation(world); sim.loadScenario('orbit'); snapshot=sim.snapshot();
            snapshot.State.r=system.Bodies(2).InitialPosition+[15000;0;0];
            snapshot.State.v=system.Bodies(2).InitialVelocity;
            event=msp.TrajectoryPredictor.boundaryAt(world,0,snapshot.State.r);
            testCase.verifyEqual(event.Kind,"atmosphere");
            testCase.verifyEqual(event.BodyId,"perturber");
            testCase.verifyError(@()msp.ManeuverPlanner.create(snapshot,10,[10;0;0]),'msp:PlanUnavailable');
        end

        function maneuverCoastAndPostImpulseUseTheSameNumericalModel(testCase)
            world=testCase.world(true); sim=msp.Simulation(world); sim.loadScenario('orbit');
            saved=sim.exportState(); snapshot=sim.snapshot();
            plan=msp.ManeuverPlanner.create(snapshot,90,[30;10;12]);
            expected=msp.TrajectoryPredictor.propagate(world,0,snapshot.State.r,snapshot.State.v,90);
            testCase.verifyEqual(plan.Position,expected.EndPosition);
            testCase.verifyEqual(plan.PreVelocity,expected.EndVelocity);
            testCase.verifyEqual(plan.PredictionModel,"nbody");
            testCase.verifyEqual(plan.DeltaVelocity,plan.Basis*[30;10;12],'AbsTol',1e-10);
            testCase.verifyEqual(plan.CoastTimes([1 end]),[0 90]);
            testCase.verifyEqual(plan.PlannedTimes(1),90);
            testCase.verifyEqual(plan.PlannedPath(:,1),plan.Position);
            testCase.verifyEqual(sim.exportState(),saved);
            duration=plan.PlannedTimes(end)-90;
            future=msp.TrajectoryPredictor.propagate(world,90,plan.Position,plan.PreVelocity+plan.DeltaVelocity,duration);
            testCase.verifyEqual(plan.PlannedPath(:,end),future.EndPosition,'AbsTol',2);
        end

        function tighterToleranceConvergesAndInvalidInputsFail(testCase)
            world=testCase.world(false); r=[315000;0;0]; v=[0;1450;50];
            [expected,~]=msp.ManeuverPlanner.propagate(r,v,world.Mu,900);
            loose=msp.TrajectoryPredictor.propagate(world,0,r,v,900, ...
                struct('RelTol',1e-5,'AbsTol',1,'MaxStep',120));
            tight=msp.TrajectoryPredictor.propagate(world,0,r,v,900, ...
                struct('RelTol',1e-10,'AbsTol',1e-7,'MaxStep',120));
            testCase.verifyLessThan(norm(tight.EndPosition-expected),norm(loose.EndPosition-expected));
            testCase.verifyError(@()msp.TrajectoryPredictor.propagate(world,0,r,v,-1),'msp:InvalidPrediction');
            testCase.verifyError(@()msp.TrajectoryPredictor.propagate(world,0,r,v,1,struct('Samples',1)),'msp:InvalidPrediction');
            testCase.verifyError(@()msp.TrajectoryPredictor.propagate(world,0,r,v,1,struct('Boundary',"bad")),'msp:InvalidPrediction');
        end
    end

    methods (Static,Access=private)
        function world=world(includeMoon)
            system=loadTestSystem(); system.Bodies=system.Bodies(1);
            system.Id="prediction-test"; system.Dynamics.Ephemeris="nbody";
            system.Dynamics.SpacecraftGravity="nbody";
            system.Bodies(1).InitialPosition=zeros(3,1);
            system.Bodies(1).InitialVelocity=zeros(3,1); system.Bodies(1).ParentId="";
            if includeMoon
                moon=system.Bodies(1); moon.Id="perturber"; moon.Name="预测试验卫星";
                moon.ParentId=system.Bodies(1).Id; moon.Kind="moon";
                moon.Radius=10000; moon.Mu=5e10;
                moon.InitialPosition=[700000;0;0];
                moon.InitialVelocity=[0;sqrt((system.Bodies(1).Mu+moon.Mu)/700000);0];
                moon.Atmosphere.Height=0; moon.Atmosphere.SeaLevelDensity=0;
                moon.Gravity.ReferenceRadius=moon.Radius;
                moon.Surface.AlbedoTexture=""; moon.Surface.SurfaceMask="";
                moon.Surface.Fallback="solid"; system.Bodies(2)=moon;
            end
            world=msp.WorldDefinition.flightWorld(system);
        end
    end
end
