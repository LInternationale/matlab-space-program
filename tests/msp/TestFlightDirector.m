classdef TestFlightDirector < matlab.unittest.TestCase
    %TESTFLIGHTDIRECTOR User decisions reflect physics and mission history.
    methods (TestClassSetup)
        function addProjectPath(testCase)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
        end
    end
    methods (Test)
        function preflightReportsRiskButAllowsIgnition(testCase)
            sim=msp.Simulation(); snapshot=sim.snapshot();
            brief=msp.FlightDirector.describe(snapshot);
            testCase.verifyEqual(snapshot.Telemetry.twr,0);
            testCase.verifyGreaterThan(brief.Preflight.TWR,1);
            testCase.verifyEqual(size(brief.Preflight.Checks,2),1);
            testCase.verifyTrue(brief.Allowed.Launch);
            testCase.verifyFalse(brief.Allowed.Stage);
            heavy=msp.Simulation(snapshot.World,struct('PayloadMass',20000));
            heavyBrief=msp.FlightDirector.describe(heavy.snapshot());
            testCase.verifyFalse(heavyBrief.Preflight.Ready);
            testCase.verifyTrue(heavyBrief.Allowed.Launch);
            testCase.verifyTrue(contains(heavyBrief.Hint,"起飞风险"));
            empty=msp.Simulation(snapshot.World,struct('Fuel1',0));
            blocked=msp.FlightDirector.describe(empty.snapshot());
            testCase.verifyFalse(blocked.Preflight.Ready);
            testCase.verifyTrue(blocked.Allowed.Launch);
            testCase.verifyTrue(contains(blocked.Hint,"一级没有燃料"));
            heavy.launch(); heavy.step(.1,struct('throttle',1));
            ignition=msp.FlightDirector.describe(heavy.snapshot());
            testCase.verifyEqual(heavy.State.phase,"pad");
            testCase.verifyFalse(ignition.Allowed.Launch);
            testCase.verifyTrue(ignition.Allowed.Pause);
            testCase.verifyTrue(ignition.Allowed.Throttle);
            testCase.verifyFalse(ignition.Allowed.Configure);
        end

        function ascentAndOrbitRecommendDifferentPlayerDecisions(testCase)
            sim=msp.Simulation(); sim.launch(); sim.step(1,struct('throttle',1));
            data=sim.exportState(); data.State.fuel(1)=1; sim.restore(data);
            ascent=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(ascent.Phase,"ascent");
            testCase.verifyEqual(ascent.PrimaryAction,"stage");
            testCase.verifyTrue(ascent.Allowed.Stage);
            sim.loadScenario('orbit'); orbit=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(orbit.Phase,"orbit");
            testCase.verifyEqual(orbit.PrimaryAction,"none");
            testCase.verifyTrue(contains(orbit.Hint,"保留二级"));
            testCase.verifyTrue(orbit.IsPractice);
            testCase.verifyEqual(orbit.ProgressStates(1),"skipped");
            testCase.verifyFalse(orbit.Allowed.Configure);
        end

        function chuteAvailabilityMatchesSimulationEnvelope(testCase)
            world=msp.defaultWorld(); world.SeaLevelDensity=.1;
            sim=msp.Simulation(world); sim.loadScenario('return');
            initial=sim.exportState();
            cases=[8000 450 1;8000.1 450 0;8000 450.1 0];
            for k=1:size(cases,1)
                data=initial; r=sim.World.Radius+cases(k,1);
                data.State.r=[r;0;0];
                data.State.v=[-cases(k,2);sim.World.RotationRate*r;0];
                sim.restore(data);
                brief=msp.FlightDirector.describe(sim.snapshot());
                testCase.verifyEqual(brief.Allowed.Chute,logical(cases(k,3)));
                sim.deployChute();
                testCase.verifyEqual(sim.State.chute,brief.Allowed.Chute);
            end
            data=initial; data.World.SeaLevelDensity=10;
            data.State.r=[data.World.Radius+1000;0;0];
            data.State.v=[-400;data.World.RotationRate*data.State.r(1);0];
            sim.restore(data);
            pressureLimited=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyFalse(pressureLimited.Allowed.Chute);
            sim.deployChute(); testCase.verifyFalse(sim.State.chute);
            data=initial; data.World.AtmosphereHeight=0;
            data.State.r=[data.World.Radius+1000;0;0];
            data.State.v=[-10;data.World.RotationRate*data.State.r(1);0];
            sim.restore(data);
            brief=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyFalse(brief.Allowed.Chute);
        end

        function historicalOrbitDoesNotMisclassifyCurrentEscape(testCase)
            sim=msp.Simulation(); sim.loadScenario('orbit');
            sim.step(.1,struct('throttle',0));
            testCase.verifyTrue(sim.State.orbitAchieved);
            state=sim.exportState();
            radius=norm(state.State.r);
            escapeSpeed=sqrt(2*state.World.Mu/radius);
            state.State.v=[.2*escapeSpeed;1.1*escapeSpeed;0];
            sim.restore(state);
            escape=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(escape.Phase,"escape");
            testCase.verifyEqual(escape.ProgressStates(2),"done");
            testCase.verifyNotEqual(escape.ProgressStates(3),"current");
            testCase.verifyTrue(escape.Allowed.Stage);
            testCase.verifyTrue(escape.Allowed.Throttle);
            testCase.verifyLessThanOrEqual(sum(escape.ProgressStates=="current"),1);
        end

        function earlySeparationKeepsUpwardCapsuleInCoast(testCase)
            sim=msp.Simulation(); sim.launch();
            sim.step(5,struct('throttle',1,'sas','hold'));
            testCase.verifyEqual(sim.State.phase,"flight");
            sim.separateStage(); sim.separateStage();
            snapshot=sim.snapshot();
            testCase.verifyGreaterThan(snapshot.Telemetry.verticalSpeed,1);
            coast=msp.FlightDirector.describe(snapshot);
            testCase.verifyEqual(coast.Phase,"coast");
            testCase.verifyTrue(contains(coast.Title,"上行"));
            testCase.verifyNotEqual(coast.ProgressStates(3),"current");
            testCase.verifyLessThanOrEqual(sum(coast.ProgressStates=="current"),1);
            % Once the same capsule actually descends, the observed phase
            % changes without requiring an orbit achievement or task unlock.
            state=sim.exportState(); up=state.State.r/norm(state.State.r);
            air=state.World.RotationRate*[-state.State.r(2);state.State.r(1);0];
            state.State.v=air-20*up;
            sim.restore(state);
            descent=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(descent.Phase,"return");
            testCase.verifyEqual(descent.ProgressStates(3),"current");
            testCase.verifyTrue(descent.Allowed.Chute);
        end

        function terminalOutcomeRequiresActualMissionHistory(testCase)
            sim=msp.Simulation();
            data=sim.exportState();
            data.State.launched=true; data.State.stage=3;
            data.State.fuel=[0;0]; data.State.phase="landed";
            data.State.t=100; data.State.impactSpeed=5; data.State.maxAltitude=70000;
            sim.restore(data);
            partial=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(partial.Result.Outcome,"partial");
            data.State.orbitAchieved=true; sim.restore(data);
            complete=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(complete.Result.Outcome,"success");
            testCase.verifyTrue(complete.IsTerminal);
            testCase.verifyFalse(any(structfun(@(x)x,complete.Allowed)));
            testCase.verifyFalse(contains(complete.Reasons.Launch,"可暂停"));
            data.State.scenario="return"; sim.restore(data);
            practice=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyEqual(practice.Result.Outcome,"practice_complete");
        end

        function crashExplainsSpeedOrAttitudeWithoutInventingCause(testCase)
            sim=msp.Simulation(); data=sim.exportState();
            data.State.launched=true; data.State.phase="crashed";
            data.State.impactSpeed=40; sim.restore(data);
            fast=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyTrue(contains(fast.Result.Details(1),"速度"));
            testCase.verifyEqual(fast.PrimaryAction,"reset");
            data.State.impactSpeed=3; sim.restore(data);
            tilted=msp.FlightDirector.describe(sim.snapshot());
            testCase.verifyTrue(contains(tilted.Result.Details(1),"姿态"));
        end

        function recoverySurfaceUsesRotatingPlanetCoordinates(testCase)
            sim=msp.Simulation(); sim.loadScenario('return');
            data=sim.exportState(); data.State.t=1700;
            directions=[cos(linspace(-pi,pi,181));sin(linspace(-pi,pi,181));zeros(1,181)];
            kinds=msp.WorldSurface.sampleFixed(directions);
            rotation=msp.WorldSurface.rotation(data.World,data.State.t);
            for kind=["ocean","land"]
                direction=rotation*directions(:,find(kinds==kind,1));
                data.State.r=(data.World.Radius+500)*direction;
                data.State.v=cross([0;0;data.World.RotationRate],data.State.r)-8*direction;
                data.State.phase="flight"; data.State.chute=true; data.State.chuteFraction=1;
                sim.restore(data);
                brief=msp.FlightDirector.describe(sim.snapshot());
                label="陆地";
                if kind=="ocean", label="海面"; end
                testCase.verifyTrue(contains(brief.Objective,"当前下方为"+label));
                data.State.r=(data.World.Radius+.5)*direction;
                data.State.v=cross([0;0;data.World.RotationRate],data.State.r)-3*direction;
                sim.restore(data);
                sim.step(1,struct('sas','manual','throttle',0));
                testCase.verifyEqual(sim.State.phase,"landed");
                contact="着陆";
                if kind=="ocean", contact="溅落"; end
                testCase.verifyTrue(contains(sim.State.message,contact));
                brief=msp.FlightDirector.describe(sim.snapshot());
                testCase.verifyTrue(any(contains(brief.Result.Details,label)));
            end
        end
    end
end
